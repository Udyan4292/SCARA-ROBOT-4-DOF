import math

J1_PULSES_PER_DEG = 13.333333
J2_PULSES_PER_DEG = 81.777778
Z_PULSES_PER_MM = 177.777778

# Link dimensions (mm)
DEFAULT_L1 = 238.0
DEFAULT_L2 = 144.0

# Mechanical home: J1=0, J2=0 means the second link is folded
# straight underneath the first. In base-centred Cartesian coordinates,
# the end effector is therefore at (L1-L2, 0) = (94, 0) mm.

def forward_kinematics(j1, j2, L1=DEFAULT_L1, L2=DEFAULT_L2):
    a = math.radians(-j1)  # J1 motor direction is opposite the mathematical +angle convention.
    # GUI J2 zero is folded; physical relative link angle is J2 + 180 deg.
    b = math.radians(j2 + 180.0)
    x = L1 * math.cos(a) + L2 * math.cos(a + b)
    y = L1 * math.sin(a) + L2 * math.sin(a + b)
    return x, y

def inverse_kinematics(x, y, L1=DEFAULT_L1, L2=DEFAULT_L2, elbow_right=True):
    # X/Y are absolute, base-centred Cartesian coordinates (mm).
    r2 = x*x + y*y
    c2 = (r2 - L1*L1 - L2*L2) / (2.0*L1*L2)
    if c2 < -1.0 - 1e-9 or c2 > 1.0 + 1e-9:
        raise ValueError("XY target is outside the robot's geometric reach.")
    c2 = max(-1.0, min(1.0, c2))

    s2 = math.sqrt(max(0.0, 1.0 - c2*c2))
    if not elbow_right:
        s2 = -s2

    theta2 = math.atan2(s2, c2)
    theta1 = math.atan2(y, x) - math.atan2(
        L2*s2, L1 + L2*c2
    )

    j1 = -math.degrees(theta1)  # Compensate for the physical J1 direction.
    # Convert physical relative angle to GUI angle: folded = 0 degrees.
    j2 = math.degrees(theta2) - 180.0
    return j1, j2

def angles_to_pulses(j1, j2, z):
    # Preserve the established motor signs and calibration.
    return (
        round(j1 * J1_PULSES_PER_DEG),
        round(j2 * J2_PULSES_PER_DEG),
        -round(z * Z_PULSES_PER_MM),
    )

def maximum_reach_with_j2_limit(L1=DEFAULT_L1, L2=DEFAULT_L2, j2_limit=156.0):
    # Included physical link angle is 180 - |GUI J2| at the joint limit.
    included = math.radians(180.0 - abs(j2_limit))
    return math.sqrt(L1*L1 + L2*L2 + 2.0*L1*L2*math.cos(included))
