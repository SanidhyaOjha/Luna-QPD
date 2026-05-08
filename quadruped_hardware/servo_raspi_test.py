import time
import busio
from board import SCL, SDA
from adafruit_pca9685 import PCA9685
from adafruit_motor import servo

# ---------------- SETUP ----------------
i2c = busio.I2C(SCL, SDA)
pca = PCA9685(i2c)
pca.frequency = 50
# ---------------- MOTOR DEFINITIONS ----------------
motor_channels = {
    "FRONT_RIGHT_HIP": 0, # decreasing is clockwise 
    "FRONT_RIGHT_KNEE": 1, # decreasing is clockwise 
    "REAR_RIGHT_HIP": 2, # decreasing is clockwise 
    "REAR_RIGHT_KNEE": 3, # decreasing is clockwise 
    "FRONT_RIGHT_ROLL": 4, # decreasing is clockwise 
    "FRONT_LEFT_HIP": 10, # decreasing is clockwise 
    "FRONT_LEFT_KNEE": 11, # decreasing is clockwise 
    "REAR_LEFT_HIP": 12, # decreasing is clockwise 
    "REAR_LEFT_KNEE": 13, # decreasing is clockwise 
    "FRONT_LEFT_ROLL": 14 # decreasing is clockwise 
}

# Create servo objects
motors = {}
for name, ch in motor_channels.items():
    motors[name] = servo.Servo(pca.channels[ch])

# ---------------- INITIAL POSITIONS ----------------
initial_angles = {
    "FRONT_RIGHT_HIP": 75,
    "FRONT_RIGHT_KNEE": 75,
    "REAR_RIGHT_HIP": 80,
    "REAR_RIGHT_KNEE": 75,
    "FRONT_RIGHT_ROLL": 70,
    "FRONT_LEFT_HIP": 110,
    "FRONT_LEFT_KNEE": 115,
    "REAR_LEFT_HIP": 110,
    "REAR_LEFT_KNEE": 115,
    "FRONT_LEFT_ROLL": 65
}

# Apply initial angles
for name, angle in initial_angles.items():
    motors[name].angle = angle

motor_names = list(motor_channels.keys())  # for batch order

print("✅ Servo Control Started")
print("Type motor name or channel number")
print("Example: FRONT_RIGHT_HIP 90")
print("Example: 0 120")
print("Batch add: add 1 2 3 4 5 6 7 8 9 10")
print("Type 'exit' to quit\n")

# ---------------- INPUT LOOP ----------------
while True:
    user_input = input("Enter command: ")

    if user_input.lower() == "exit":
        break

    parts = user_input.split()

    # -------- BATCH ADD MODE --------
    if parts[0].lower() == "add":
        if len(parts) != 11:
            print("❌ Need exactly 10 values")
            continue

        try:
            deltas = list(map(int, parts[1:]))

            for i, name in enumerate(motor_names):
                current = motors[name].angle
                new_angle = current + deltas[i]

                # Clamp angle
                new_angle = max(0, min(180, new_angle))

                motors[name].angle = new_angle

            print("✅ Batch update applied")

        except:
            print("❌ Invalid numbers in batch")

    # -------- SINGLE MOTOR MODE --------
    else:
        try:
            motor_id, angle = parts
            angle = int(angle)

            # Clamp angle
            angle = max(0, min(180, angle))

            # If user entered number → convert to name
            if motor_id.isdigit():
                motor_id = int(motor_id)
                name = None
                for key, val in motor_channels.items():
                    if val == motor_id:
                        name = key
                        break
                if name is None:
                    print("❌ Invalid channel")
                    continue
            else:
                name = motor_id.upper()
                if name not in motors:
                    print("❌ Invalid motor name")
                    continue

            motors[name].angle = angle
            print(f"✅ {name} → {angle}°")

        except Exception as e:
            print("❌ Invalid input format. Use: NAME angle")
            print("Example: FRONT_LEFT_KNEE 120")
            print("Or: add 1 2 3 4 5 6 7 8 9 10")

# Cleanup
pca.deinit()
print("👋 Exiting control")