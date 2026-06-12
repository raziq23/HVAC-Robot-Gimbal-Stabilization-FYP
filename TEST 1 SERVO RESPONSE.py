from adafruit_servokit import ServoKit
import time
import csv
import board
import busio
import adafruit_bno055
from datetime import datetime

i2c = busio.I2C(board.SCL, board.SDA)

kit = ServoKit(channels=16)
bno = adafruit_bno055.BNO055_I2C(i2c, address=0x28)

# Working channels
YAW_CH = 2       # 6221MG
PITCH_CH = 3     # MG945

CENTER = 90
ANGLES = [45, 90, 135]
CYCLES = 10
SETTLE_TIME = 2.0

csv_filename = "final_servo_bno_data_collection.csv"

def read_bno():
    euler = bno.euler
    if euler is None:
        return None, None, None
    heading, roll, pitch = euler
    return heading, roll, pitch

def log_row(writer, test_type, cycle, command_angle, yaw_cmd, pitch_cmd):
    heading, roll, pitch = read_bno()

    writer.writerow([
        datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f"),
        time.time(),
        test_type,
        cycle,
        command_angle,
        yaw_cmd,
        pitch_cmd,
        heading,
        roll,
        pitch
    ])

    print(
        f"{test_type} | Cycle={cycle} | Cmd={command_angle} | "
        f"YawCmd={yaw_cmd} | PitchCmd={pitch_cmd} | "
        f"H={heading} | R={roll} | P={pitch}"
    )

with open(csv_filename, mode="w", newline="") as file:
    writer = csv.writer(file)

    writer.writerow([
        "datetime",
        "timestamp",
        "test_type",
        "cycle",
        "command_angle_deg",
        "yaw_command_deg",
        "pitch_command_deg",
        "bno_heading_deg",
        "bno_roll_deg",
        "bno_pitch_deg"
    ])

    print("Starting final data collection")
    print(f"CSV file: {csv_filename}")

    # Initial center
    kit.servo[YAW_CH].angle = CENTER
    kit.servo[PITCH_CH].angle = CENTER
    time.sleep(3)
    log_row(writer, "initial_center", 0, CENTER, CENTER, CENTER)
    file.flush()

    for cycle in range(1, CYCLES + 1):
        print(f"\n===== Cycle {cycle} =====")

        # YAW ONLY TEST
        for angle in ANGLES:
            kit.servo[YAW_CH].angle = angle
            kit.servo[PITCH_CH].angle = CENTER

            time.sleep(SETTLE_TIME)

            log_row(
                writer,
                "yaw_only",
                cycle,
                angle,
                angle,
                CENTER
            )
            file.flush()

        # Return center before pitch
        kit.servo[YAW_CH].angle = CENTER
        kit.servo[PITCH_CH].angle = CENTER
        time.sleep(SETTLE_TIME)
        log_row(writer, "center_between_tests", cycle, CENTER, CENTER, CENTER)
        file.flush()

        # PITCH ONLY TEST
        for angle in ANGLES:
            kit.servo[YAW_CH].angle = CENTER
            kit.servo[PITCH_CH].angle = angle

            time.sleep(SETTLE_TIME)

            log_row(
                writer,
                "pitch_only",
                cycle,
                angle,
                CENTER,
                angle
            )
            file.flush()

        # Final center each cycle
        kit.servo[YAW_CH].angle = CENTER
        kit.servo[PITCH_CH].angle = CENTER
        time.sleep(SETTLE_TIME)
        log_row(writer, "cycle_center_end", cycle, CENTER, CENTER, CENTER)
        file.flush()

# Stop at center
kit.servo[YAW_CH].angle = CENTER
kit.servo[PITCH_CH].angle = CENTER

print("\nData collection complete.")
print(f"Saved as: {csv_filename}")