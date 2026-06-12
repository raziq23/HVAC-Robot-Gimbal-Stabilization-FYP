import board
import busio
import adafruit_bno055
import csv
import time

# BNO055 setup
i2c = busio.I2C(board.SCL, board.SDA)
bno = adafruit_bno055.BNO055_I2C(i2c, address=0x28)

csv_filename = "bno_validation_test_adjustable.csv"

target_angles = [0, 15, 30, 45, 60]

SAMPLES = 10
SAMPLE_DELAY = 0.5
SETTLE_TIME = 2

def read_bno():
    euler = bno.euler
    if euler is None:
        return None, None, None
    heading, roll, pitch = euler
    return heading, roll, pitch

def preview_angle():
    heading, roll, pitch = read_bno()

    if heading is None or roll is None or pitch is None:
        print("BNO reading invalid. Try again.")
        return None, None, None

    print("\nCurrent BNO Reading")
    print("-------------------")
    print(f"Heading : {heading:.2f}°")
    print(f"Roll    : {roll:.2f}°")
    print(f"Pitch   : {pitch:.2f}°")

    return heading, roll, pitch

print("\n========================================")
print(" BNO055 VALIDATION TEST WITH ADJUSTMENT")
print("========================================")
print("Use PITCH as your main reference angle.")
print("Adjust the frame until Pitch is close to target.")
print("Then press 'c' to collect data.")
print()

with open(csv_filename, "w", newline="") as file:
    writer = csv.writer(file)

    writer.writerow([
        "target_physical_angle_deg",
        "sample",
        "heading_deg",
        "roll_deg",
        "pitch_deg"
    ])

    for target in target_angles:

        print("\n========================================")
        print(f"TARGET ANGLE: {target}°")
        print("========================================")

        while True:
            input("\nAdjust the frame, then press ENTER to check current angle...")

            heading, roll, pitch = preview_angle()

            if pitch is not None:
                error = pitch - target
                print(f"Target Pitch : {target:.2f}°")
                print(f"Pitch Error  : {error:.2f}°")

            choice = input("\nType r=check again, c=collect, s=skip, q=quit: ").lower().strip()

            if choice == "r":
                continue

            elif choice == "s":
                print(f"Skipped {target}°")
                break

            elif choice == "q":
                print("Test stopped by user.")
                print(f"CSV saved as: {csv_filename}")
                exit()

            elif choice == "c":
                print(f"\nCollecting data for target {target}°...")
                print(f"Stabilizing for {SETTLE_TIME} seconds...")
                time.sleep(SETTLE_TIME)

                heading_sum = 0
                roll_sum = 0
                pitch_sum = 0
                valid_samples = 0

                for sample in range(1, SAMPLES + 1):

                    heading, roll, pitch = read_bno()

                    if heading is not None and roll is not None and pitch is not None:

                        writer.writerow([
                            target,
                            sample,
                            heading,
                            roll,
                            pitch
                        ])

                        file.flush()

                        heading_sum += heading
                        roll_sum += roll
                        pitch_sum += pitch
                        valid_samples += 1

                        print(
                            f"Sample {sample}: "
                            f"H={heading:.2f} | "
                            f"R={roll:.2f} | "
                            f"P={pitch:.2f}"
                        )

                    time.sleep(SAMPLE_DELAY)

                if valid_samples > 0:
                    avg_heading = heading_sum / valid_samples
                    avg_roll = roll_sum / valid_samples
                    avg_pitch = pitch_sum / valid_samples

                    print("\nAverage Reading")
                    print("----------------")
                    print(f"Target  : {target:.2f}°")
                    print(f"Heading : {avg_heading:.2f}°")
                    print(f"Roll    : {avg_roll:.2f}°")
                    print(f"Pitch   : {avg_pitch:.2f}°")
                    print(f"Error   : {avg_pitch - target:.2f}°")

                break

            else:
                print("Invalid input. Please type r, c, s, or q.")

print("\n========================================")
print("TEST COMPLETE")
print("========================================")
print(f"CSV saved as: {csv_filename}")
