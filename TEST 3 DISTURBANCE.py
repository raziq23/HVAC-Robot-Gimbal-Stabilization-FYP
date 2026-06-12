import time
import csv
import board
import busio
import adafruit_bno055
from adafruit_servokit import ServoKit
from datetime import datetime

# I2C setup
i2c = busio.I2C(board.SCL, board.SDA)

# Devices
bno = adafruit_bno055.BNO055_I2C(i2c, address=0x28)
kit = ServoKit(channels=16)

# Your working gimbal channels
YAW_CH = 2       # 6221MG
PITCH_CH = 3     # MG945

CENTER = 90
LIMIT_MIN = 45
LIMIT_MAX = 135

# Start soft. Increase only if response is too small.
KP_PITCH = 1.0
KP_YAW = 0.5

TARGET_TILTS = [0, 15, 30, 45]
SAMPLES = 10
SAMPLE_DELAY = 0.3
SETTLE_TIME = 3

csv_filename = "test3_disturbance_stabilization.csv"

def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))

def read_bno():
    euler = bno.euler
    if euler is None:
        return None, None, None
    heading, roll, pitch = euler
    return heading, roll, pitch

def collect_samples(writer, mode, target_tilt, yaw_cmd, pitch_cmd):
    for sample in range(1, SAMPLES + 1):
        heading, roll, pitch = read_bno()

        writer.writerow([
            datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f"),
            time.time(),
            mode,
            target_tilt,
            sample,
            yaw_cmd,
            pitch_cmd,
            heading,
            roll,
            pitch
        ])

        print(
            f"{mode} | Target={target_tilt}° | Sample={sample} | "
            f"YawCmd={yaw_cmd:.2f} | PitchCmd={pitch_cmd:.2f} | "
            f"H={heading} | R={roll} | P={pitch}"
        )

        time.sleep(SAMPLE_DELAY)

def run_without_stabilization(writer):
    print("\n==============================")
    print("MODE 1: WITHOUT STABILIZATION")
    print("==============================")
    print("Servos will stay fixed at 90°.")
    print("Manually tilt the BASE/lower frame.")
    print("Do not touch the BNO/camera platform directly.")

    kit.servo[YAW_CH].angle = CENTER
    kit.servo[PITCH_CH].angle = CENTER
    time.sleep(2)

    for target in TARGET_TILTS:
        input(f"\nTilt BASE to approximately {target}° and press ENTER...")
        print(f"Stabilizing for {SETTLE_TIME} seconds...")
        time.sleep(SETTLE_TIME)

        collect_samples(
            writer,
            "without_stabilization",
            target,
            CENTER,
            CENTER
        )

def run_with_stabilization(writer):
    print("\n==============================")
    print("MODE 2: WITH STABILIZATION")
    print("==============================")
    print("Servos will respond to BNO pitch/roll.")
    print("Manually tilt the BASE/lower frame.")
    print("Do not touch the BNO/camera platform directly.")

    kit.servo[YAW_CH].angle = CENTER
    kit.servo[PITCH_CH].angle = CENTER
    time.sleep(3)

    print("\nKeep the frame level. Capturing neutral reference...")
    time.sleep(2)

    neutral_heading, neutral_roll, neutral_pitch = read_bno()

    if neutral_roll is None or neutral_pitch is None:
        print("BNO reading invalid. Stop and check sensor.")
        return

    print(
        f"Neutral captured: "
        f"Heading={neutral_heading:.2f}, "
        f"Roll={neutral_roll:.2f}, "
        f"Pitch={neutral_pitch:.2f}"
    )

    for target in TARGET_TILTS:
        input(f"\nTilt BASE to approximately {target}° and press ENTER...")
        print(f"Active stabilization for {SETTLE_TIME} seconds...")

        start_time = time.time()
        while time.time() - start_time < SETTLE_TIME:
            heading, roll, pitch = read_bno()

            if roll is not None and pitch is not None:
                roll_error = roll - neutral_roll
                pitch_error = pitch - neutral_pitch

                # Change + / - if direction is opposite
                yaw_cmd = CENTER - (roll_error * KP_YAW)
                pitch_cmd = CENTER - (pitch_error * KP_PITCH)

                yaw_cmd = clamp(yaw_cmd, LIMIT_MIN, LIMIT_MAX)
                pitch_cmd = clamp(pitch_cmd, LIMIT_MIN, LIMIT_MAX)

                kit.servo[YAW_CH].angle = yaw_cmd
                kit.servo[PITCH_CH].angle = pitch_cmd

            time.sleep(0.05)

        # After stabilization, collect final data
        heading, roll, pitch = read_bno()

        if roll is not None and pitch is not None:
            roll_error = roll - neutral_roll
            pitch_error = pitch - neutral_pitch

            yaw_cmd = clamp(CENTER - (roll_error * KP_YAW), LIMIT_MIN, LIMIT_MAX)
            pitch_cmd = clamp(CENTER - (pitch_error * KP_PITCH), LIMIT_MIN, LIMIT_MAX)
        else:
            yaw_cmd = CENTER
            pitch_cmd = CENTER

        collect_samples(
            writer,
            "with_stabilization",
            target,
            yaw_cmd,
            pitch_cmd
        )

print("\n===================================")
print(" TEST 3: DISTURBANCE/STABILIZATION")
print("===================================")

with open(csv_filename, "w", newline="") as file:
    writer = csv.writer(file)

    writer.writerow([
        "datetime",
        "timestamp",
        "mode",
        "target_base_tilt_deg",
        "sample",
        "yaw_command_deg",
        "pitch_command_deg",
        "bno_heading_deg",
        "bno_roll_deg",
        "bno_pitch_deg"
    ])

    run_without_stabilization(writer)
    file.flush()

    run_with_stabilization(writer)
    file.flush()

kit.servo[YAW_CH].angle = CENTER
kit.servo[PITCH_CH].angle = CENTER

print("\nTest 3 complete.")
print(f"CSV saved as: {csv_filename}")