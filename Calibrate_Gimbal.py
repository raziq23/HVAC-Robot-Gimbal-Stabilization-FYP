"""
Robot Server (Joystick & BNO055 Gimbal Balancing) - Raspberry Pi
================================================================
Pin reference:
  Channel 0 → SPT5535LV  drive motor  (continuous_servo, throttle -1.0 to 1.0)
  Channel 1 → PTK7465WMG weight servo (standard servo,   angle 0–180°)
  Channel 2 → 6221MG     gimbal Z-axis (standard servo,  angle 0–180°) -> Responds to Heading (Yaw)
  Channel 3 → MG945      gimbal X-axis (standard servo,  angle 0–180°) -> Responds to Roll

Gimbal Balancing:
  Runs automatically on a background thread (~50Hz).
  Features adjustable independent 'kp' multipliers to scale specific servo axes.
"""

import json
import time
import os
import csv
import threading
from datetime import datetime
from http.server import BaseHTTPRequestHandler, HTTPServer
import board
import busio
from adafruit_servokit import ServoKit

# ── PCA9685 reset ─────────────────────────────────────────────────────────────
def reset_pca9685():
    i2c = busio.I2C(board.SCL, board.SDA)
    while not i2c.try_lock():
        pass
    try:
        i2c.writeto(0x00, bytes([0x06]))
        print("PCA9685 reset OK")
    except Exception as e:
        print(f"Reset warning: {e}")
    finally:
        i2c.unlock()
        i2c.deinit()
    time.sleep(0.1)

reset_pca9685()

# ── ServoKit init ─────────────────────────────────────────────────────────────
kit = ServoKit(channels=16)

drive_servo    = kit.continuous_servo[0]  # SPT5535LV
weight_servo   = kit.servo[1]             # PTK7465WMG
gimbal_z_servo = kit.servo[2]             # 6221MG (Z-Axis balancing - Heading)
gimbal_x_servo = kit.servo[3]             # MG945  (X-Axis balancing - Roll)

drive_servo.set_pulse_width_range(500, 2500)
weight_servo.set_pulse_width_range(500, 2500)
gimbal_z_servo.set_pulse_width_range(500, 2500)
gimbal_x_servo.set_pulse_width_range(500, 2500)

# ── Live-adjustable settings & Initial Position Targets ────────────────────────
settings = {
    "forward_speed":    0.40,   # throttle 0.0 – 1.0
    "backward_speed":   0.40,   # throttle 0.0 – 1.0
    "spin_speed":       0.25,   # minimum throttle applied when steering without Y input
    "servo_center":     90,     # degrees
    "servo_left":       135,    # degrees
    "servo_right":      45,     # degrees
    "gimbal_center_z":  90,     # Default resting angle for Z gimbal servo
    "gimbal_center_x":  90,     # Default resting angle for X gimbal servo
    
    # ── DECOUPLED ADJUSTABLE SERVO SENSITIVITY CONSTANTS ──────────────────────
    # 1.0 = Default tracking (1 degree tilt = 1 degree servo correction)
    # 1.5 = More aggressive/faster response
    # 0.6 = Softer/smoother response (helps reduce physical gear vibration)
    "gimbal_kp_x":      50,     # Proportional gain for X-axis (Roll)
    "gimbal_kp_z":      1.5,     # Proportional gain for Z-axis (Heading/Yaw)
    
    # Target position anchors
    "initial_heading":  0.0,
    "initial_roll":     0.0,
    "has_boot_tare":    False
}

# Thread control safety flag
running = True

# ── Sensor init (BNO055 IMU) ──────────────────────────────────────────────────
_i2c = busio.I2C(board.SCL, board.SDA)

try:
    import adafruit_bno055
    _bno = adafruit_bno055.BNO055_I2C(_i2c)
    BNO_OK = True
    print("BNO055 absolute orientation sensor ready.")
except Exception as e:
    BNO_OK = False
    print(f"BNO055 not available: {e}")

# ── Local sensor log ─────────────────────────────────────────────────────────
LOG_DIR     = os.path.join(os.path.dirname(__file__), "sensor_log")
os.makedirs(LOG_DIR, exist_ok=True)
LOG_FILE    = os.path.join(LOG_DIR, "sensor_log.csv")
LOG_HEADERS = ["timestamp", "pitch", "roll", "heading", "gimbal_x", "gimbal_z"]

def _init_log():
    if not os.path.exists(LOG_FILE):
        with open(LOG_FILE, "w", newline="") as f:
            csv.writer(f).writerow(LOG_HEADERS)

_init_log()

# Shared global telemetry cache for web API responses
latest_sensor_data = {
    "pitch": 0, "roll": 0, "heading": 0, 
    "gimbal_x": 90, "gimbal_z": 90
}

def gimbal_balancing_loop():
    """Background loop that executes asynchronously to ensure persistent tracking."""
    global latest_sensor_data, running
    while running:
        if BNO_OK:
            try:
                sys_status, gyro, accel, mag = _bno.calibration_status
                euler = _bno.euler
                
                if euler and euler[0] is not None:
                    current_heading = round(euler[0], 1)
                    current_roll    = round(euler[1] or 0, 1)
                    current_pitch   = round(euler[2] or 0, 1)
                    
                    latest_sensor_data["heading"] = current_heading
                    latest_sensor_data["roll"]    = current_roll
                    latest_sensor_data["pitch"]   = current_pitch
                    
                    # Capture Target Initial Position when sensor telemetry stabilizes
                    if not settings["has_boot_tare"] and gyro >= 1:
                        settings["initial_heading"] = current_heading
                        settings["initial_roll"]    = current_roll
                        settings["has_boot_tare"]   = True
                        print(f"🎯 Target Initial Position Captured -> Heading: {current_heading}°, Roll: {current_roll}°")

                    # Active Balancing Calculations
                    if settings["has_boot_tare"]:
                        # 1. Roll correction scaled by separate X Proportional Gain (gimbal_kp_x)
                        roll_error = current_roll - settings["initial_roll"]
                        target_x = settings["gimbal_center_x"] - (roll_error * settings["gimbal_kp_x"])
                        target_x = max(0, min(180, target_x))
                        gimbal_x_servo.angle = target_x
                        latest_sensor_data["gimbal_x"] = round(target_x, 1)

                        # 2. Heading/Yaw correction scaled by separate Z Proportional Gain (gimbal_kp_z)
                        heading_error = current_heading - settings["initial_heading"]
                        if heading_error > 180:   heading_error -= 360
                        elif heading_error < -180: heading_error += 360
                        
                        target_z = settings["gimbal_center_z"] + (heading_error * settings["gimbal_kp_z"])
                        target_z = max(0, min(180, target_z))
                        gimbal_z_servo.angle = target_z
                        latest_sensor_data["gimbal_z"] = round(target_z, 1)
                    else:
                        # Hold structural centers during orientation lock process
                        gimbal_x_servo.angle = settings["gimbal_center_x"]
                        gimbal_z_servo.angle = settings["gimbal_center_z"]
            except Exception as e:
                print(f"Gimbal loop execution failure: {e}")
                pass

        # Write current state matrix to CSV logs
        try:
            with open(LOG_FILE, "a", newline="") as f:
                csv.writer(f).writerow([
                    datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    latest_sensor_data["pitch"], latest_sensor_data["roll"], 
                    latest_sensor_data["heading"], latest_sensor_data["gimbal_x"], 
                    latest_sensor_data["gimbal_z"]
                ])
        except:
            pass

        time.sleep(0.02) # Enforces ~50Hz stabilization polling refresh frequency

# ── Joystick → drive mapping ─────────────────────────────────────────────────
DEADZONE = 0.12  

def joystick_to_drive(x, y):
    half_range  = settings["servo_center"] - settings["servo_right"]
    servo_angle = round(settings["servo_center"] - x * half_range)
    servo_angle = max(0, min(180, servo_angle))

    if y >= 0:
        throttle = y * settings["forward_speed"]
    else:
        throttle = y * settings["backward_speed"]

    if abs(x) > DEADZONE and abs(y) < DEADZONE:
        throttle = settings["spin_speed"]

    return servo_angle, throttle

# ── Action handler ────────────────────────────────────────────────────────────
def handle_action(data):
    action = data.get("action", "stop").lower()

    if action == "forward":
        weight_servo.angle   = settings["servo_center"]
        drive_servo.throttle = settings["forward_speed"]
    elif action == "backward":
        weight_servo.angle   = settings["servo_center"]
        drive_servo.throttle = -settings["backward_speed"]
    elif action == "left":
        weight_servo.angle   = settings["servo_left"]
        drive_servo.throttle = settings["forward_speed"]
    elif action == "right":
        weight_servo.angle   = settings["servo_right"]
        drive_servo.throttle = settings["forward_speed"]
    elif action == "set_speed":
        if "forward" in data: settings["forward_speed"]  = max(0.0, min(1.0, float(data["forward"])))
        if "backward" in data: settings["backward_speed"] = max(0.0, min(1.0, float(data["backward"])))
        if "spin" in data: settings["spin_speed"]     = max(0.0, min(1.0, float(data["spin"])))
    elif action == "set_servo":
        if "center" in data: settings["servo_center"] = max(0, min(180, int(data["center"])))
        if "left" in data: settings["servo_left"]   = max(0, min(180, int(data["left"])))
        if "right" in data: settings["servo_right"]  = max(0, min(180, int(data["right"])))
        weight_servo.angle = settings["servo_center"]
    elif action == "set_gimbal_gains":
        if "kp_x" in data: settings["gimbal_kp_x"] = max(0.0, min(5.0, float(data["kp_x"])))
        if "kp_z" in data: settings["gimbal_kp_z"] = max(0.0, min(5.0, float(data["kp_z"])))
    elif action == "tare":
        settings["has_boot_tare"] = False

    return settings   

# ── HTTP server ───────────────────────────────────────────────────────────────
CONTROLLER_HTML = os.path.join(os.path.dirname(__file__), "Web.html")

class RobotHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args): pass

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "POST, GET, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        if self.path == "/settings":
            resp = json.dumps(settings).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self._cors()
            self.end_headers()
            self.wfile.write(resp)
            return

        if self.path == "/sensors":
            resp = json.dumps(latest_sensor_data).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self._cors()
            self.end_headers()
            self.wfile.write(resp)
            return

        try:
            with open(CONTROLLER_HTML, "rb") as f:
                content = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self._cors()
            self.end_headers()
            self.wfile.write(content)
        except FileNotFoundError:
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"robot_controller.html not found.")

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body   = self.rfile.read(length)

        if self.path == "/joystick":
            try:
                data  = json.loads(body)
                x     = max(-1.0, min(1.0, float(data.get("x", 0))))
                y     = max(-1.0, min(1.0, float(data.get("y", 0))))
                angle, throttle = joystick_to_drive(x, y)
                weight_servo.angle   = angle
                drive_servo.throttle = throttle
                
                resp = json.dumps({"status": "ok", "settings": settings}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self._cors()
                self.end_headers()
                self.wfile.write(resp)
            except Exception as e:
                err = json.dumps({"status": "error", "message": str(e)}).encode()
                self.send_response(400)
                self.send_header("Content-Type", "application/json")
                self._cors()
                self.end_headers()
                self.wfile.write(err)
            return

        if self.path == "/command":
            try:
                data             = json.loads(body)
                current_settings = handle_action(data)
                resp = json.dumps({"status": "ok", "settings": current_settings}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self._cors()
                self.end_headers()
                self.wfile.write(resp)
            except Exception as e:
                err = json.dumps({"status": "error", "message": str(e)}).encode()
                self.send_response(400)
                self.send_header("Content-Type", "application/json")
                self._cors()
                self.end_headers()
                self.wfile.write(err)
            return

# ── Main Execution Context ───────────────────────────────────────────────────
if __name__ == "__main__":
    PORT = 5000

    print("Initialising — centering weight, gimbal X, and gimbal Z servos...")
    weight_servo.angle   = settings["servo_center"]
    gimbal_z_servo.angle = settings["gimbal_center_z"]
    gimbal_x_servo.angle = settings["gimbal_center_x"]
    drive_servo.throttle = 0.0
    time.sleep(0.5)

    # Initialize and release async balancing loop thread
    balance_thread = threading.Thread(target=gimbal_balancing_loop, daemon=True)
    balance_thread.start()

    server = HTTPServer(("0.0.0.0", PORT), RobotHandler)
    print(f"Robot server running → http://<your-pi-ip>:{PORT}\n")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down — emergency stop...")
        running = False
        drive_servo.throttle = 0.0
        weight_servo.angle   = settings["servo_center"]
        gimbal_z_servo.angle = settings["gimbal_center_z"]
        gimbal_x_servo.angle = settings["gimbal_center_x"]
        server.server_close()