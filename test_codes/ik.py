import numpy as np

# ─── Calibration offsets (tune these) ────────────────────────────────────────
# For each leg, provide ONE measured data point:
#   actual joint angles (degrees) when foot is at a known position (mm)
# The offset = actual_angle - ik_computed_angle

CALIBRATION = {
    "front_left":  {"coords": (-40,  20, -250), "actual_deg": (0, 0, 0)},
    "front_right": {"coords": ( 40,  20, -250), "actual_deg": (0, 0, 0)},
    "rear_left":   {"coords": (  0,  10, -250), "actual_deg": (0, 0)},
    "rear_right":  {"coords": (  0, -10, -250), "actual_deg": (0, 0)},
}
# ─────────────────────────────────────────────────────────────────────────────

def compute_offsets(l1: float, l2: float) -> dict:
    """
    Computes per-joint offsets for each leg from CALIBRATION entries.
    offset = actual_angle - ik_computed_angle
    """
    offsets = {}
    for leg, cal in CALIBRATION.items():
        computed = ik(leg, *cal["coords"], l1, l2, offsets=None)
        actual   = np.radians(cal["actual_deg"])
        offsets[leg] = tuple(np.array(actual) - np.array(computed))
    return offsets


def ik(leg: str, px: float, py: float, pz: float,
       l1: float, l2: float, offsets: dict = None):
    """
    Inverse kinematics for quadruped legs.
    All coordinates relative to the hip joint.

    leg     : 'front_left' | 'front_right' | 'rear_left' | 'rear_right'
    px      : lateral (right = +)
    py      : forward
    pz      : up (negative = below hip)
    l1      : upper leg length
    l2      : lower leg length
    offsets : dict from compute_offsets(), or None for raw angles

    Returns:
      front legs -> (theta0, theta1, theta2)  [abduction, hip pitch, knee]
      rear legs  -> (theta1, theta2)           [hip pitch, knee]
    """
    def _2d_ik(y, z):
        D = (y**2 + z**2 - l1**2 - l2**2) / (2 * l1 * l2)
        if abs(D) > 1.0:
            raise ValueError(f"Target out of reach for {leg}. |D|={abs(D):.4f}")
        t2 = np.arctan2(-np.sqrt(1 - D**2), D)
        t1 = np.arctan2(z, y) - np.arctan2(l2 * np.sin(t2), l1 + l2 * np.cos(t2))
        return t1, t2

    if "front" in leg:
        theta0 = np.arctan2(px, -pz)
        r_xz   = np.sqrt(px**2 + pz**2)
        theta1, theta2 = _2d_ik(-py, -r_xz)
        angles = (theta0, theta1, theta2)
    else:
        theta1, theta2 = _2d_ik(-py, pz)
        angles = (theta1, theta2)

    if offsets and leg in offsets:
        angles = tuple(a + o for a, o in zip(angles, offsets[leg]))

    return angles


if __name__ == "__main__":
    L1, L2 = 150, 150

    # Step 1 — fill in CALIBRATION above, then run this to get offsets
    offsets = compute_offsets(L1, L2)
    print("── Computed offsets ──")
    for leg, off in offsets.items():
        print(f"  {leg:15s}  " + "  ".join(f"{np.degrees(o):+.2f}°" for o in off))

    # Step 2 — use offsets in all IK calls
    print("\n── IK with calibration ──")
    for leg, coords in [
        ("front_left",  (-40,  20, -250)),
        ("front_right", ( 40,  20, -250)),
        ("rear_left",   (  0,  10, -250)),
        ("rear_right",  (  0, -10, -250)),
    ]:
        angles = ik(leg, *coords, L1, L2, offsets=offsets)
        names  = ["θ0", "θ1", "θ2"] if "front" in leg else ["θ1", "θ2"]
        result = "  ".join(f"{n}={np.degrees(a):+.2f}°" for n, a in zip(names, angles))
        print(f"  {leg:15s}  {result}")