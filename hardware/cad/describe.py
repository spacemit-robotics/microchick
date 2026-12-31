"""Mass properties from the CAD meshes -> URDF (ROS) + MJCF (MuJoCo).

Run with a python that has trimesh, numpy, lxml.
"""
import json
import math
import os
import shutil

import numpy as np
import trimesh

ROOT = os.environ.get("CHICK_ROOT", os.getcwd())
import params as P  # noqa: E402

man = json.load(open(os.path.join(ROOT, "build/manifest.json")))
DESC = os.path.join(ROOT, "resources")
MESH = os.path.join(DESC, "meshes")
os.makedirs(MESH, exist_ok=True)

# ------------------------------------------------------------------ mass properties per part
props = {}
for p in man["parts"]:
    m = trimesh.load(os.path.join(ROOT, "build/stl", p["name"] + ".stl"))
    assert m.is_watertight, p["name"]
    vol = m.volume                      # mm^3
    rel = abs(vol - p["volume_mm3"]) / p["volume_mm3"]
    assert rel < 0.02, (p["name"], vol, p["volume_mm3"])
    rho = p["mass_g"] / vol             # g/mm^3, uniform over the solid
    inertia = m.moment_inertia * rho          # g mm^2 about the part COM (trimesh: density 1)
    props[p["name"]] = dict(mass=p["mass_g"] / 1000.0, com=np.array(m.center_mass) / 1000.0,
                            I=inertia * 1e-9, link=p["link"], color=p["color"], kind=p["kind"])
    shutil.copy(os.path.join(ROOT, "build/stl", p["name"] + ".stl"), os.path.join(MESH, p["name"] + ".stl"))

# ------------------------------------------------------------------ kinematic tree (stand pose = all joints 0)
S = P.STAND
J = man["joints"]
mm = 1e-3
frames = {"base_link": np.zeros(3)}
tree = []   # (joint, type, parent, child, axis)
for tag in ("l", "r"):
    j = J[tag]
    frames[f"thigh_{tag}"] = np.array(j["hip"]) * mm
    frames[f"calf_{tag}"] = np.array(j["knee"]) * mm
    frames[f"wheel_{tag}"] = np.array(j["wheel"]) * mm
    frames[f"link_{tag}"] = np.array(j["shoulder"]) * mm
    frames[f"loop_{tag}"] = np.array(j["loop_c"]) * mm
    tree += [(f"hip_{tag}", "revolute", "base_link", f"thigh_{tag}"),
             (f"knee_{tag}", "revolute", f"thigh_{tag}", f"calf_{tag}"),
             (f"wheel_{tag}", "continuous", f"calf_{tag}", f"wheel_{tag}"),
             (f"shoulder_{tag}", "revolute", "base_link", f"link_{tag}")]
parent = {c: p for _, _, p, c in tree}

lim = {k: man["poses"][k] for k in ("crouch", "extended")}
MARGIN = math.radians(1.0)


def rng(name):
    a, b = lim["crouch"][name], lim["extended"][name]
    return min(a, b), max(a, b)


hip_lo, hip_hi = rng("hip")
kn_lo, kn_hi = rng("knee")
sh_lo, sh_hi = rng("shoulder")
W_HIP = P.J3507["rpm0_24v"] * P.V_BUS / 24.0 * 2 * math.pi / 60
W_WHL = P.H3510["rpm0"] * P.V_BUS / 24.0 * 2 * math.pi / 60
JOINT = {
    "hip": dict(
        lo=hip_lo,
        hi=hip_hi,
        effort=P.J3507["tpk"],
        vel=W_HIP,
        damping=0.01,
        friction=0.02,
        armature=P.J3507["j_rotor"] * P.J3507["ratio"] ** 2,
    ),  # rotor 8.7e-6 through 1:7 (if output-side: 49x less)
    "knee": dict(
        lo=kn_lo - 2 * MARGIN, hi=kn_hi + 2 * MARGIN, effort=0.0, vel=100.0, damping=0.002, friction=0.005, armature=0.0
    ),
    "shoulder": dict(
        lo=sh_lo - 2 * MARGIN, hi=sh_hi + 2 * MARGIN, effort=0.0, vel=100.0, damping=0.002, friction=0.005, armature=0.0
    ),
    "wheel": dict(
        lo=None, hi=None, effort=P.H3510["tpk"], vel=W_WHL, damping=0.0005, friction=0.003, armature=0.0
    ),  # direct drive: rotor is in the wheel link
}

# ------------------------------------------------------------------ per link inertia (link frame = world axes at stand)
links = {}
for name in frames:
    if name.startswith("loop"):
        continue
    parts = [n for n, q in props.items() if q["link"] == name]
    M = sum(props[n]["mass"] for n in parts)
    c = sum(props[n]["mass"] * props[n]["com"] for n in parts) / M
    inertia = np.zeros((3, 3))
    for n in parts:
        d = props[n]["com"] - c
        inertia += props[n]["I"] + props[n]["mass"] * (d @ d * np.eye(3) - np.outer(d, d))
    ev = np.linalg.eigvalsh(inertia)
    assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * 0.999, (name, ev)
    links[name] = dict(mass=M, com=c, I=inertia, parts=parts, origin=frames[name])

total = sum(L["mass"] for L in links.values())
com_all = sum(L["mass"] * L["com"] for L in links.values()) / total
print("total mass %.4f kg, COM at stand (mm, hip frame) %s, height above ground %.1f mm"
      % (total, np.round(com_all * 1000, 1), com_all[2] * 1000 + P.GROUND_DROP))
for n, L in links.items():
    print("  %-9s %7.1f g  com %s mm  I diag %s g*cm^2" % (n, L["mass"] * 1000, np.round(L["com"] * 1000, 1),
                                                       np.round(np.diag(L["I"]) * 1e7, 1)))


def rel(child):
    return frames[child] - frames[parent[child]] if child in parent else frames[child]


def f(v):
    return " ".join("%.6g" % x for x in v)


IMU_P = np.array(man["imu"]["pos"]) * mm - links["base_link"]["origin"]      # IMU in the base_link frame, m

# ------------------------------------------------------------------ URDF
MAT = {}
U = [
    '<?xml version="1.0"?>',
    '<!-- Microchick robot, generated by hardware/cad/describe.py from the FreeCAD parts.',
    '     Units SI. All joints = 0 is the stand pose (axle 100 mm below the hip, hip 132.5 mm above ground).',
    '     Each leg is a 4-bar: hip (motor) -> thigh -> knee -> calf, plus a passive link shoulder -> loop point C.',
    '     URDF cannot express the loop. Closure condition: frame loop_<side>_link (child of link_<side>)',
    '     must coincide with loop_<side>_calf (child of calf_<side>). Valid joint states come from',
    '     hardware/cad/leg_states.py (or params.leg_pose); the MJCF closes the loop with an equality constraint. -->',
    '<robot name="microchick">',
    '  <!-- inertia-free root so KDL / robot_state_publisher accept the tree -->',
    '  <link name="base_root"/>',
    '  <joint name="base_root_fix" type="fixed"><parent link="base_root"/><child link="base_link"/>'
    '<origin xyz="0 0 0" rpy="0 0 0"/></joint>',
]
for p in man["parts"]:
    MAT[p["name"]] = p["color"]
    U.append('  <material name="m_%s"><color rgba="%s 1"/></material>' % (p["name"], f(p["color"])))
for name, L in links.items():
    o = L["origin"]
    U.append('  <link name="%s">' % name)
    inertia = L["I"]
    U.append(
        '    <inertial><origin xyz="%s" rpy="0 0 0"/><mass value="%.6g"/>'
        '<inertia ixx="%.6g" ixy="%.6g" ixz="%.6g" iyy="%.6g" iyz="%.6g" izz="%.6g"/></inertial>'
        % (
            f(L["com"] - o),
            L["mass"],
            inertia[0, 0],
            inertia[0, 1],
            inertia[0, 2],
            inertia[1, 1],
            inertia[1, 2],
            inertia[2, 2],
        )
    )
    for n in L["parts"]:
        U.append(
            '    <visual name="%s"><origin xyz="%s" rpy="0 0 0"/><geometry>'
            '<mesh filename="package://chick_description/meshes/%s.stl" scale="0.001 0.001 0.001"/></geometry>'
            '<material name="m_%s"/></visual>'
            % (n, f(-o), n, n)
        )
    if name.startswith("wheel"):
        U.append(
            '    <collision><origin xyz="0 0 0" rpy="%.6g 0 0"/><geometry><cylinder radius="%.6g" length="%.6g"/>'
            '</geometry></collision>'
            % (math.pi / 2, P.R_WHEEL * mm, (P.Y_TYRE[1] - P.Y_TYRE[0]) * mm)
        )
    elif name == "base_link":
        for n in ("shell_upper", "shell_lower", "wing_l", "wing_r"):
            U.append(
                '    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry>'
                '<mesh filename="package://chick_description/meshes/%s.stl" scale="0.001 0.001 0.001"/></geometry>'
                '</collision>'
                % n
            )
    else:
        for n in L["parts"]:
            if props[n]["kind"] == "printed":
                U.append(
                    '    <collision><origin xyz="%s" rpy="0 0 0"/><geometry>'
                    '<mesh filename="package://chick_description/meshes/%s.stl" scale="0.001 0.001 0.001"/>'
                    '</geometry></collision>'
                    % (f(-o), n)
                )
    U.append('  </link>')
for jn, jt, pa, ch in tree:
    kind = jn.split("_")[0]
    d = JOINT[kind]
    U.append(
        '  <joint name="%s" type="%s"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="0 0 0"/>'
        '<axis xyz="0 1 0"/>'
        % (jn, jt, pa, ch, f(rel(ch)))
    )
    if jt == "revolute":
        U.append(
            '    <limit lower="%.6g" upper="%.6g" effort="%.6g" velocity="%.6g"/>'
            % (d["lo"], d["hi"], d["effort"], d["vel"])
        )
    else:
        U.append('    <limit effort="%.6g" velocity="%.6g"/>' % (d["effort"], d["vel"]))
    U.append('    <dynamics damping="%.6g" friction="%.6g"/>' % (d["damping"], d["friction"]))
    U.append('  </joint>')
for tag in ("l", "r"):
    for par in (f"link_{tag}", f"calf_{tag}"):
        nm = f"loop_{tag}_{par.split('_')[0]}"
        U.append('  <link name="%s"/>' % nm)
        U.append(
            '  <joint name="%s_fix" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="0 0 0"/>'
            '</joint>'
            % (nm, par, nm, f(frames[f"loop_{tag}"] - frames[par]))
        )
U.append(
    '  <!-- IMU (DM-IMU-L1 housing centre), robot-aligned: set the mounting direction in the vendor tool so its '
    'output matches -->'
)
U.append('  <link name="imu_link"/>')
U.append(
    '  <joint name="imu_fix" type="fixed"><parent link="base_link"/><child link="imu_link"/>'
    '<origin xyz="%s" rpy="0 0 0"/></joint>'
    % f(IMU_P)
)
U.append('</robot>')
open(os.path.join(DESC, "urdf", "chick.urdf"), "w").write("\n".join(U) + "\n")
open(os.path.join(DESC, "package.xml"), "w").write(
    '<?xml version="1.0"?>\n<package format="3"><name>chick_description</name><version>0.1.0</version>'
    '<description>Microchick robot description</description><maintainer email="promuggle@mail.com">'
    'spacemit-muggle</maintainer>'
    '<license>Apache-2.0</license><buildtool_depend>ament_cmake</buildtool_depend></package>\n'
)

# ------------------------------------------------------------------ MJCF
X = [
    '<mujoco model="microchick">',
    '  <!-- generated by hardware/cad/describe.py; stand pose = qpos0 (base 132.5 mm hip height). -->',
    '  <compiler angle="radian" meshdir="../meshes" autolimits="true"/>',
    '  <option timestep="0.0005" integrator="implicitfast" gravity="0 0 -9.81"/>',
    '  <visual><global offwidth="1600" offheight="1200"/><quality shadowsize="4096"/>'
    '<headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>',
    '  <default>',
    '    <geom contype="0" conaffinity="0" group="1"/>',
    '    <default class="col"><geom contype="2" conaffinity="1" group="3" rgba="0.8 0.2 0.2 0.3"/></default>',
    '  </default>',
    '  <asset>',
]
for p in man["parts"]:
    X.append('    <mesh name="%s" file="%s.stl" scale="0.001 0.001 0.001"/>' % (p["name"], p["name"]))
X += [
    '    <texture name="grid" type="2d" builtin="checker" rgb1="0.86 0.85 0.82" rgb2="0.80 0.79 0.76" width="512" '
    'height="512"/>',
    '    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.96 0.95 0.93" rgb2="0.85 0.86 0.88" '
    'width="256" height="256"/>',
    '    <material name="grid" texture="grid" texrepeat="8 8" reflectance="0.05"/>',
    '  </asset>',
    '  <worldbody>',
    '    <light pos="0.5 -0.8 1.5" dir="-0.3 0.5 -1" diffuse="0.8 0.8 0.8"/>',
    '    <light pos="-0.6 0.6 1.2" dir="0.4 -0.4 -1" diffuse="0.4 0.4 0.4"/>',
    '    <geom name="floor" type="plane" size="3 3 0.05" material="grid" contype="1" conaffinity="3" friction="0.9 '
    '0.01 0.001" group="0"/>',
]


def body_xml(name, indent):
    L = links[name]
    pad = " " * indent
    o = L["origin"]
    pos = rel(name) if name != "base_link" else np.array([0, 0, P.GROUND_DROP * mm])
    out = [pad + '<body name="%s" pos="%s">' % (name, f(pos))]
    inertia = L["I"]
    out.append(
        pad
        + '  <inertial pos="%s" mass="%.6g" fullinertia="%.6g %.6g %.6g %.6g %.6g %.6g"/>'
        % (
            f(L["com"] - o),
            L["mass"],
            inertia[0, 0],
            inertia[1, 1],
            inertia[2, 2],
            inertia[0, 1],
            inertia[0, 2],
            inertia[1, 2],
        )
    )
    if name == "base_link":
        out.append(pad + '  <freejoint name="root"/>')
        out.append(
            pad + '  <site name="imu" pos="%s"/>' % f(IMU_P)
        )  # robot-aligned; the real one is set so in the vendor tool
    else:
        jn = [t for t in tree if t[3] == name][0][0]
        d = JOINT[jn.split("_")[0]]
        rng_ = '' if d["lo"] is None else ' range="%.6g %.6g"' % (d["lo"], d["hi"])
        out.append(
            pad
            + '  <joint name="%s" type="hinge" axis="0 1 0"%s damping="%.6g" frictionloss="%.6g" armature="%.6g"/>'
            % (jn, rng_, d["damping"], d["friction"], d["armature"])
        )
    for n in L["parts"]:
        out.append(
            pad + '  <geom name="v_%s" type="mesh" mesh="%s" pos="%s" rgba="%s 1" mass="0"/>' % (n, n, f(-o), f(MAT[n]))
        )
    if name == "base_link":
        cx, cy, cz = (np.array(P.EGG_C) * mm)
        out.append(pad + '  <geom name="c_body" class="col" type="ellipsoid" size="%s" pos="%s" mass="0"/>'
                   % (f(np.array(P.EGG_R) * mm), f([cx, cy, cz])))
    elif name.startswith("wheel"):
        out.append(
            pad
            + '  <geom name="c_%s" class="col" type="cylinder" size="%.6g %.6g" quat="0.7071068 0.7071068 0 0" '
             'mass="0" friction="0.9 0.01 0.001" solref="0.004 1"/>'
            % (name, P.R_WHEEL * mm, 0.5 * (P.Y_TYRE[1] - P.Y_TYRE[0]) * mm)
        )
    elif name.startswith("calf"):
        tag = name[-1]
        k = np.array(J[tag]["knee"]) * mm
        w = np.array(J[tag]["wheel"]) * mm
        w[1] = k[1]
        out.append(
            pad
            + '  <geom name="c_%s" class="col" type="capsule" size="0.008" fromto="%s %s" mass="0"/>'
            % (name, f(k - o), f(w - o))
        )
    for ch in [t[3] for t in tree if t[2] == name]:
        out += body_xml(ch, indent + 2)
    if name.startswith("link") or name.startswith("calf"):
        out.append(
            pad
            + '  <site name="loop_%s_%s" pos="%s" size="0.003"/>'
            % (name[-1], name.split("_")[0], f(frames["loop_" + name[-1]] - o))
        )
    out.append(pad + '</body>')
    return out


X += body_xml("base_link", 4)
X += ['  </worldbody>', '  <equality>']
for tag in ("l", "r"):
    X.append(
        '    <connect name="loop_%s" body1="link_%s" body2="calf_%s" anchor="%s" solref="0.002 1" solimp="0.95 0.99 '
        '0.001"/>'
        % (tag, tag, tag, f(frames[f"loop_{tag}"] - frames[f"link_{tag}"]))
    )
X += ['  </equality>', '  <contact>']
X += ['  </contact>', '  <actuator>']
for tag in ("l", "r"):
    X.append(
        '    <motor name="hip_%s" joint="hip_%s" ctrlrange="%.4g %.4g"/>' % (tag, tag, -P.J3507["tpk"], P.J3507["tpk"])
    )
for tag in ("l", "r"):
    X.append(
        '    <motor name="wheel_%s" joint="wheel_%s" ctrlrange="%.4g %.4g"/>'
        % (tag, tag, -P.H3510["tpk"], P.H3510["tpk"])
    )
X += ['  </actuator>', '  <sensor>', '    <framequat name="imu_quat" objtype="site" objname="imu"/>',
      '    <gyro name="imu_gyro" site="imu"/>', '  </sensor>', '</mujoco>']
open(os.path.join(DESC, "mjcf", "chick.xml"), "w").write("\n".join(X) + "\n")

json.dump(dict(total_mass=total, com_stand=list(com_all), joint=JOINT, w_hip=W_HIP, w_wheel=W_WHL,
               links={n: dict(mass=L["mass"], com=list(L["com"]), origin=list(L["origin"])) for n, L in links.items()}),
          open(os.path.join(ROOT, "build/mass_props.json"), "w"), indent=1)
print("hip range %.1f..%.1f deg, knee %.1f..%.1f, shoulder %.1f..%.1f; hip no-load %.1f rad/s, wheel %.1f rad/s"
      % tuple([math.degrees(v) for v in (hip_lo, hip_hi, kn_lo, kn_hi, sh_lo, sh_hi)] + [W_HIP, W_WHL]))
