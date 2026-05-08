import numpy as np
import time

# ─── Configuration ────────────────────────────────────────────────────────────

# Leg indices: 0=FL, 1=FR, 2=RL, 3=RR
LEG_NAMES = ["FL", "FR", "RL", "RR"]

# Coordinate system:
# x → right, y → forward, z → up

DEFAULT_STANCE = np.array([
    [ 0.10,  0.15, -0.20],   # FL
    [-0.10,  0.15, -0.20],   # FR
    [ 0.10, -0.15, -0.20],   # RL
    [-0.10, -0.15, -0.20],   # RR
])

STEP_HEIGHT     = 0.06
STEP_LENGTH     = 0.06
CYCLE_TIME      = 0.5
STANCE_FRACTION = 0.5

# Trot pattern
PHASE_OFFSETS = np.array([0.0, 0.5, 0.5, 0.0])


# ─── Trajectory functions ─────────────────────────────────────────────────────

def stance_trajectory(phase, step_length):
    """
    Foot on ground: moves backward relative to body (along y).
    Smooth cosine motion.
    """
    frac = phase / STANCE_FRACTION  # 0 → 1

    a = step_length / 2
    y_offset = a * np.cos(np.pi * frac)

    return np.array([0.0, y_offset, 0.0])


def swing_trajectory(phase, step_length):
    """
    Elliptical swing in y–z plane.
    """
    frac = (phase - STANCE_FRACTION) / (1.0 - STANCE_FRACTION)

    a = step_length / 2
    b = STEP_HEIGHT

    theta = np.pi * (1 - frac)   # π → 0

    y_offset = a * np.cos(theta)
    z_offset = b * np.sin(theta)

    return np.array([0.0, y_offset, z_offset])


def foot_target(leg_idx, phase_normalized, step_length):
    base = DEFAULT_STANCE[leg_idx].copy()
    leg_phase = (phase_normalized + PHASE_OFFSETS[leg_idx]) % 1.0

    if leg_phase < STANCE_FRACTION:
        delta = stance_trajectory(leg_phase, step_length)
    else:
        delta = swing_trajectory(leg_phase, step_length)

    return base + delta


# ─── Robot interface (YOU implement these) ────────────────────────────────────

def inverse_kinematics(leg_idx, foot_pos_body_frame):
    """
    Input:  [x, y, z] in body frame
    Output: joint angles [hip, thigh, knee]
    """
    raise NotImplementedError


def set_joint_angles(leg_idx, angles):
    """
    Send angles to robot/simulator
    """
    raise NotImplementedError


# ─── Controller ───────────────────────────────────────────────────────────────

class TrotGaitController:
    def __init__(self, step_length=STEP_LENGTH, cycle_time=CYCLE_TIME):
        self.step_length = step_length
        self.cycle_time  = cycle_time
        self.start_time  = None

    def get_phase(self):
        elapsed = time.time() - self.start_time
        return (elapsed % self.cycle_time) / self.cycle_time

    def step(self):
        phase = self.get_phase()

        for leg_idx in range(4):
            target = foot_target(leg_idx, phase, self.step_length)
            angles = inverse_kinematics(leg_idx, target)
            set_joint_angles(leg_idx, angles)

    def run(self, duration=None):
        self.start_time = time.time()
        dt = 0.01  # 100 Hz

        print("Trot gait started. Ctrl+C to stop.")

        try:
            while True:
                loop_start = time.time()

                self.step()

                if duration and (time.time() - self.start_time) >= duration:
                    break

                sleep_time = dt - (time.time() - loop_start)
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            print("Gait stopped.")


# ─── Debug / Visualization (optional) ─────────────────────────────────────────

if __name__ == "__main__":
    controller = TrotGaitController(
        step_length=0.05,
        cycle_time=0.6
    )

    controller.run(duration=10)