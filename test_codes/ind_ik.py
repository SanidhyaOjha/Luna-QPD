import numpy as np

# ─────────────────────────────────────────────
#  2D Inverse Kinematics  (rear legs)
#  Leg plane = y-z plane (y: forward, z: up)
#  Hip pivot at origin
#  Convention: elbow-down (knee bends backward)
# ─────────────────────────────────────────────

def ik_2d(y: float, z: float, l1: float, l2: float) -> tuple[float, float]:
    """
    y, z : foot target in mm (z negative = below hip)
    l1   : upper leg length (hip → knee)
    l2   : lower leg length (knee → foot)
    Returns (theta1, theta2) in radians.
    theta1 = hip pitch,  theta2 = knee
    """
    y = -y
    D = (y**2 + z**2 - l1**2 - l2**2) / (2 * l1 * l2)
    if abs(D) > 1:
        raise ValueError(f"Target ({y:.1f}, {z:.1f}) is out of reach. |D|={abs(D):.4f}")

    theta2 = np.arctan2(-np.sqrt(1 - D**2), D)          # elbow-down
    theta1 = np.arctan2(z, y) - np.arctan2(
        l2 * np.sin(theta2),
        l1 + l2 * np.cos(theta2)
    )
    return theta1, theta2


def fk_2d(theta1: float, theta2: float, l1: float, l2: float) -> tuple[float, float]:
    """Verify: compute (y, z) foot position from joint angles."""
    y = -l1 * np.cos(theta1) - l2 * np.cos(theta1 + theta2)
    z = -l1 * np.sin(theta1) - l2 * np.sin(theta1 + theta2)
    return y, z

def ik_3d(px, py, pz, l1, l2):
    """
    px, py, pz : foot target relative to hip joint (mm)
                 x = right, y = forward, z = up
    l1 : upper leg length
    l2 : lower leg length

    θ0 — hip abduction  (about y-axis)
    θ1 — hip pitch      (about x-axis)
    θ2 — knee           (about x-axis)
    """

    # 1. Abduction angle — how much the leg plane is tilted laterally
    theta0 = np.arctan2(px, -pz)

    # 2. Effective reach in the leg plane
    r_xz = np.sqrt(px**2 + pz**2)   # collapses x-z into one "down" axis

    # 3. 2D IK in (py, r_xz) — identical to the rear leg solver
    ny = -py
    nz = -r_xz

    D = (ny**2 + nz**2 - l1**2 - l2**2) / (2 * l1 * l2)
    if abs(D) > 1.0:
        raise ValueError(
            f"Target ({px:.1f}, {py:.1f}, {pz:.1f}) out of reach. "
            f"Distance = {np.sqrt(ny**2+nz**2):.1f} mm, max = {l1+l2:.1f} mm"
        )

    theta2 = np.arctan2(-np.sqrt(1 - D**2), D)
    theta1 = np.arctan2(nz, ny) - np.arctan2(
        l2 * np.sin(theta2),
        l1 + l2 * np.cos(theta2)
    )

    return theta0, theta1, theta2

def fk_3d(
    theta0: float, theta1: float, theta2: float,
    l0: float, l1: float, l2: float,
    leg: str = "front_left"
) -> tuple[float, float, float]:
    """Forward kinematics to verify the 3D solution."""
    hip_x_sign = -1 if "left" in leg else +1
    hip_x = hip_x_sign * (-l0)

    # In the leg plane (after θ0 roll):
    # y unchanged, r = l1*sin(θ1) + l2*sin(θ1+θ2)  (forward component from hip)
    # down = l1*cos(θ1) + l2*cos(θ1+θ2)
    y_leg  =  l1 * np.cos(theta1) + l2 * np.cos(theta1 + theta2)
    r_down =  l1 * np.sin(-theta1) + l2 * np.sin(-(theta1 + theta2))

    # Unroll θ0 back to world frame
    # (rx, z) = r_down * (sin θ0, -cos θ0)
    rx = r_down * np.sin(theta0)   # no wait — let's derive properly
    z  = -np.sqrt(max(0, r_down**2 - rx**2))

    # Proper unroll:
    rx = np.sqrt(rx**2 + z**2) * np.sin(theta0) if r_down != 0 else 0
    z  = -np.sqrt(max(0, r_down**2 - rx**2))
    x  = hip_x + rx
    return x, y_leg, z


# ─────────────────────────────────────────────
#  Quick test
# ─────────────────────────────────────────────
if __name__ == "__main__":
    L1, L2 = 150, 150

    print("── 2D IK ──")
    t1, t2 = ik_2d(y=10, z=-250, l1=L1, l2=L2)
    print(f"  θ1 = {np.degrees(t1):.2f}°,  θ2 = {np.degrees(t2):.2f}°")
    # y_fk, z_fk = fk_2d(t1, t2, L1, L2)
    # print(f"  FK verify: y={y_fk:.2f}, z={z_fk:.2f}  (expected 0, -250)")

    L1, L2 = 150, 150
    target = (-40, 20, -250)
    t0, t1, t2 = ik_3d(*target, l1=L1, l2=L2)
    print(f"θ0 = {np.degrees(t0):.2f}°  (abduction)")
    print(f"θ1 = {np.degrees(t1):.2f}°  (hip pitch)")
    print(f"θ2 = {np.degrees(t2):.2f}°  (knee)")

    # px, py, pz = fk_3d(t0, t1, t2, l1=L1, l2=L2)
    # print(f"\nFK verify: ({px:.2f}, {py:.2f}, {pz:.2f})")
    # print(f"Error:     ({px-target[0]:.4f}, {py-target[1]:.4f}, {pz-target[2]:.4f})")
    