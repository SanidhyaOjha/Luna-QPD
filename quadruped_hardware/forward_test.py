import time
import math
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
    "FRONT_RIGHT_HIP": 0,
    "FRONT_RIGHT_KNEE": 1,
    "REAR_RIGHT_HIP": 2,
    "REAR_RIGHT_KNEE": 3,
    "FRONT_RIGHT_ROLL": 4,
    "FRONT_LEFT_HIP": 10,
    "FRONT_LEFT_KNEE": 11,
    "REAR_LEFT_HIP": 12,
    "REAR_LEFT_KNEE": 13,
    "FRONT_LEFT_ROLL": 14
}

motors = {name: servo.Servo(pca.channels[ch]) for name, ch in motor_channels.items()}

# ---------------- INITIAL (STANDING) ANGLES ----------------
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

# Stand up first
print("🦿 Standing up...")
for name, angle in initial_angles.items():
    motors[name].angle = angle
time.sleep(1.5)

# ---------------- GAIT PARAMETERS ----------------
# Same as Gazebo control script
FREQ      = 1.0      # Hz - step frequency (lower = slower, more stable)
HIP_AMP   = -0.6      # radians - hip swing amplitude
KNEE_AMP  = 0.8      # radians - knee swing amplitude
HIP_BASE  = 0.0      # radians - hip neutral
KNEE_BASE = 0.0      # radians - knee delta from standing

# Trot gait phase offsets (diagonal pairs move together)
# FL + RR  in phase  (phase = 0)
# FR + RL  opposite  (phase = pi)
phase_offsets = {
    "FL": 0.0,
    "FR": math.pi,
    "RL": math.pi,
    "RR": 0.0,
}

RAD2DEG = 180.0 / math.pi

# ---------------- CONVERSION ----------------
# For each leg, given hip_rad and knee_rad (from gait function):
#   - Right side: "decreasing = clockwise = leg swings forward"
#     so we SUBTRACT the radian offset from the standing angle
#   - Left side: mirrored, so we ADD
#
# Knee direction: positive knee_rad in sim = knee bends (foot lifts).
# On hardware, lifting the foot for right side = decrease, left side = increase
# (matches hip convention since servos are mounted mirrored).

def leg_gait(phase, t):
    """Returns (hip_rad, knee_rad) for the given leg phase at time t."""
    hip  = HIP_BASE  + HIP_AMP  * math.sin(2 * math.pi * FREQ * t + phase)
    knee = KNEE_BASE + KNEE_AMP * math.sin(2 * math.pi * FREQ * t + phase)
    # Only lift the foot during swing (positive half of sine), keep planted otherwise.
    # This makes a proper walk instead of bouncing both directions.
    knee = max(0.0, knee)
    return hip, knee

def clamp(v, lo=0, hi=180):
    return max(lo, min(hi, v))

def apply_leg(side, position, hip_rad, knee_rad):
    """
    side: 'R' or 'L'
    position: 'FRONT' or 'REAR'
    """
    hip_name  = f"{position}_{'RIGHT' if side == 'R' else 'LEFT'}_HIP"
    knee_name = f"{position}_{'RIGHT' if side == 'R' else 'LEFT'}_KNEE"

    hip_deg  = hip_rad  * RAD2DEG
    knee_deg = knee_rad * RAD2DEG

    if side == 'R':
        # decreasing = clockwise = forward swing
        hip_target  = initial_angles[hip_name]  - hip_deg
        knee_target = initial_angles[knee_name] - knee_deg
    else:
        # mirrored
        hip_target  = initial_angles[hip_name]  + hip_deg
        knee_target = initial_angles[knee_name] + knee_deg

    motors[hip_name].angle  = clamp(hip_target)
    motors[knee_name].angle = clamp(knee_target)

# ---------------- WALK LOOP ----------------
print("🚶 Walking forward... (Ctrl+C to stop)")
start = time.time()

# Map gait labels -> (side, position)
leg_map = {
    "FL": ("L", "FRONT"),
    "FR": ("R", "FRONT"),
    "RL": ("L", "REAR"),
    "RR": ("R", "REAR"),
}

try:
    while True:
        t = time.time() - start
        for leg, phase in phase_offsets.items():
            hip_rad, knee_rad = leg_gait(phase, t)
            side, position = leg_map[leg]
            apply_leg(side, position, hip_rad, knee_rad)
        time.sleep(0.02)  # 50 Hz update rate

except KeyboardInterrupt:
    print("\n🛑 Stopping. Returning to stand...")
    for name, angle in initial_angles.items():
        motors[name].angle = angle
    time.sleep(1)
    pca.deinit()
    print("👋 Done")