"""Shared parameters + 4-bar kinematics for the microchick robot (pure Python).

Frame (stand pose): origin = midpoint of the two hip motor axes, x forward,
y left, z up, millimetres. Ground at z = -GROUND_DROP. All URDF joints are 0
at the stand pose. The left leg lives at +y; the right leg is its mirror.
"""
import math

# ---------------------------------------------------------------- leg 4-bar
# Rear-facing knee. A is the thigh length, B the K-C span, C the link length
# and U the link pivot. E is the K-W span and gamma the angle from K-C to K-W.
LEG_A, LEG_B, LEG_C = 74.2, 37.4, 58.1
LEG_U = (-27.7, 36.1)            # (x, z), already mirrored (knee at the back)
LEG_E, LEG_GAM, LEG_BRANCH = 122.5, -3.4905, 1.0

R_WHEEL = 32.5
Z_CROUCH, Z_STAND, Z_EXT = -78.0, -100.0, -158.0   # axle z below the hip axis
GROUND_DROP = R_WHEEL - Z_STAND                     # 132.5

# lateral stack, y >= 0 side (mm from the centre plane)
Y_MOTOR = (3.0, 40.9)            # DM-J3507 body, output face at 40.9
Y_THIGH = (43.0, 49.0)           # thigh + thin link plane
Y_CALF = (49.3, 56.7)            # calf plane: 7.4 thick between the 8 mm shoulders (0.3 end play each side)
Y_UBOSS = (36.0, 42.5)           # chassis boss carrying the U pin
# DM-H3510 (vendor STEP): spigot 56.5..58, fixed housing 58..69.5 (connector window in its side),
# groove 69.5..70, rotor can 70..84 (D42), rotor face 87 (6x M3 depth 3.5 on D16), D7 stub to 88
Y_WMOTOR = (58.0, 87.0)
Y_WFIXED_END = 69.5
Y_HUB = (70.6, 92.5)             # hub cup on the rotor only + 5.5 mm face plate 87..92.5 (M3x8 csk)
Y_TYRE = (71.6, 89.3)             # ends at the hub's outer lip (89.3..90.5)

# egg shell
EGG_C = (-15.0, 0.0, 25.5)
EGG_R = (82.5, 82.5, 105.0)
SHELL_T = 1.8
Z_SPLIT = 89.0                    # cap / body parting plane: above the eye holders and wing mounts

# motors (spec)
J3507 = dict(mass=150.0, tpk=3.0, rpm0_24v=460.0, d=46.0, l=37.9, ratio=7.0, j_rotor=8.7e-6)
H3510 = dict(mass=116.0, tpk=0.45, trated=0.18, rpm0=1700.0, d=42.0, l=31.5)   # 1700 rpm @24 V (2026 guide)
V_BUS = 21.0

# purchased fasteners (mm)
SHOULDER = dict(d=4.0, l=8.0, thread=4.0, head_d=7.0, head_h=3.0)   # D4 x 8 shoulder screw, M3 x 4 thread
J3507_BACK = dict(relief=3.2, thread=4.0, drill=7.1)                 # back face: D3.2 relief 3.2 deep, then M3 x 4
J3507_OUT = dict(thread=5.0, drill=6.5)                              # output: 6x M3 depth 5 on D24
H3510_FIX = dict(start=1.6, thread=4.0)                              # fixed face: threads start 1.6 in, M3 x 4
H3510_ROT = dict(depth=3.5)                                          # rotor face: 6x M3 depth 3.5


def _fb(theta):
    """4-bar in the un-mirrored search frame (knee at +x). Returns K, C, W."""
    ux, uz = -LEG_U[0], LEG_U[1]
    kx, kz = LEG_A * math.cos(theta), LEG_A * math.sin(theta)
    dx, dz = ux - kx, uz - kz
    d = math.hypot(dx, dz)
    if d == 0 or d > LEG_B + LEG_C or d < abs(LEG_B - LEG_C):
        return None
    al = (LEG_B ** 2 - LEG_C ** 2 + d * d) / (2 * d)
    h = math.sqrt(max(0.0, LEG_B ** 2 - al * al))
    cx = kx + al * dx / d + LEG_BRANCH * h * dz / d
    cz = kz + al * dz / d - LEG_BRANCH * h * dx / d
    vx, vz = (cx - kx) / LEG_B, (cz - kz) / LEG_B
    cg, sg = math.cos(LEG_GAM), math.sin(LEG_GAM)
    wx = kx + LEG_E * (cg * vx - sg * vz)
    wz = kz + LEG_E * (sg * vx + cg * vz)
    return (kx, kz), (cx, cz), (wx, wz)


def leg_pose_theta(theta):
    r = _fb(theta)
    if r is None:
        return None
    (kx, kz), (cx, cz), (wx, wz) = r
    return dict(S=(0.0, 0.0), U=LEG_U, K=(-kx, kz), C=(-cx, cz), W=(-wx, wz), theta=theta)


def leg_pose(z_axle, lo=math.radians(-43.0), hi=math.radians(17.0)):
    """Pose with the wheel axle at z_axle (below the hip), by bisection on theta."""
    def f(t):
        return leg_pose_theta(t)["W"][1] - z_axle
    a, b = lo, hi
    fa = f(a)
    for _ in range(80):
        m = 0.5 * (a + b)
        fm = f(m)
        if (fm > 0) == (fa > 0):
            a, fa = m, fm
        else:
            b = m
    return leg_pose_theta(0.5 * (a + b))


def ang(v):
    """Planar angle in the x-z plane. A URDF rotation q about +y maps ang -> ang - q."""
    return math.atan2(v[1], v[0])


def sub(p, q):
    return (p[0] - q[0], p[1] - q[1])


STAND = leg_pose(Z_STAND)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def joint_angles(pose):
    """URDF joint angles (rad) for a pose, relative to the stand pose."""
    s = STAND
    q_hip = wrap(ang(sub(s["K"], s["S"])) - ang(sub(pose["K"], pose["S"])))
    calf_abs = wrap(ang(sub(s["W"], s["K"])) - ang(sub(pose["W"], pose["K"])))
    q_knee = wrap(calf_abs - q_hip)
    q_sh = wrap(ang(sub(s["C"], s["U"])) - ang(sub(pose["C"], pose["U"])))
    return dict(hip=q_hip, knee=q_knee, shoulder=q_sh, calf_abs=calf_abs)


def rot_xz(p, about, q):
    """Rotate point p (x, z) about 'about' by URDF angle q (about +y)."""
    x, z = p[0] - about[0], p[1] - about[1]
    c, s = math.cos(q), math.sin(q)
    return (about[0] + x * c + z * s, about[1] - x * s + z * c)


if __name__ == "__main__":
    for name, z in (("crouch", Z_CROUCH), ("stand", Z_STAND), ("extended", Z_EXT)):
        p = leg_pose(z)
        q = joint_angles(p)
        print(f"{name:9s} W ({p['W'][0]:+.1f},{p['W'][1]:+.1f}) K ({p['K'][0]:+.1f},{p['K'][1]:+.1f}) "
              f"C ({p['C'][0]:+.1f},{p['C'][1]:+.1f}) | hip {math.degrees(q['hip']):+6.1f} "
              f"knee {math.degrees(q['knee']):+6.1f} shoulder {math.degrees(q['shoulder']):+6.1f} deg")
    # consistency: rotate stand C about U by q_sh must equal pose C
    p = leg_pose(Z_CROUCH)
    q = joint_angles(p)
    c2 = rot_xz(STAND["C"], STAND["U"], q["shoulder"])
    k2 = rot_xz(STAND["K"], STAND["S"], q["hip"])
    print("check C err %.3f mm, K err %.3f mm" % (math.dist(c2, p["C"]), math.dist(k2, p["K"])))

# countersunk heads as sold: M3 DIN 7991 / ISO 10642 dk 5.54..6.0, M2 (DIN 965 / hex) dk 3.5..4.0;
# top = diameter of the 90 deg countersink at the surface (0.2 over the largest head)
CSK = dict(M3=dict(top=6.2, dk=(5.54, 6.0)), M2=dict(top=4.2, dk=(3.5, 4.0)))
