"""Export the browser sim's inputs into web/assets/: the CAD model with the training physics (chick.xml + meshes),
the policy and the start states / build variants (scene.json). Run on the PC with a python that has mujoco:
    python web/export.py [--policy models/v5/policy.npz]
Checks the training dynamics before adding a massless contact for the shell tail."""
import argparse
import base64
import json
import os
import re
import shutil
import sys

import mujoco
import numpy as np

from microchick.paths import ROOT

from microchick.control import config as C
from microchick.policy import spec
from microchick.policy.teacher import hip_table
from microchick.simulation.env import ChickEnv, shell_visuals, training_xml

HERE = os.path.dirname(os.path.abspath(__file__))
MJCF = os.path.join(ROOT, "resources/mjcf/chick.xml")
MESHES = os.path.join(ROOT, "resources/meshes")
STRIP = (r"<mesh [^>]*/>\s*", r"<geom name=\"v_[^\"]*\" type=\"mesh\"[^>]*/>\s*")   # = training_xml's two strips


def web_xml(meshdir):
    """chick.xml with training_xml's physics edits (1 ms step, hip position servos) but the visual meshes kept."""
    x = open(MJCF).read()
    x, n = re.subn(r'meshdir="[^"]*"', 'meshdir="%s"' % meshdir if meshdir else "", x)
    assert n == 1
    x = x.replace('timestep="0.0005"', 'timestep="%g"' % spec.DT_PHYS)
    t = training_xml()
    for s in ("l", "r"):
        new = re.search(r'<position name="hip_%s"[^>]*/>' % s, t).group(0)
        x = x.replace('<motor name="hip_%s" joint="hip_%s" ctrlrange="-3 3"/>' % (s, s), new)
    # same model as training once the meshes are stripped (meshdir aside)
    stripped = x
    for p in STRIP:
        stripped = re.sub(p, "", stripped)
    ref = re.sub(r'meshdir="[^"]*"', "", t)
    assert re.sub(r'meshdir="[^"]*"', "", stripped) == ref, "web xml != training xml + meshes"
    return x


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a, dtype=np.float32).tobytes()).decode()


def export_policy(path, inputs):
    pol = spec.NpPolicy(path)
    if pol.obs_dim != inputs or pol.hz != 100:
        sys.exit(f"{path}: expected {inputs} inputs at 100 Hz, got {pol.obs_dim} at {pol.hz} Hz")
    assert all(np.asarray(w).dtype == np.float32 for w, _ in pol.layers)
    return dict(source=os.path.relpath(path, ROOT), obs_mean=b64(pol.mean), obs_var=b64(pol.var),
                layers=[dict(rows=int(w.shape[0]), cols=int(w.shape[1]), W=b64(w), b=b64(b)) for w, b in pol.layers])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=os.path.join(ROOT, "models/v5/policy.npz"))
    ap.add_argument("--out", default=os.path.join(HERE, "assets"))
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "meshes"), exist_ok=True)

    builds, table = {}, None
    for b in ("full", "skeleton"):
        env = ChickEnv(n_envs=1, n_threads=1, n_variants=1, randomize=False, push=False, xml=web_xml(MESHES), build=b)
        m = env.variants[0]
        i = env.base_id
        hide = shell_visuals(m) if b == "skeleton" else []
        if b == "skeleton" and len(hide) != 7:
            raise ValueError("Expected seven printable shell parts in the visual model")
        for g in hide:
            m.geom(g)                                     # raises if the name is missing
        builds[b] = dict(mass=float(m.body_mass[i]), ipos=m.body_ipos[i].tolist(), inertia=m.body_inertia[i].tolist(),
                         iquat=m.body_iquat[i].tolist(), hide=hide)
        if table is None:
            nq, nv = m.nq, m.nv
            table = []
            for hip, st in env.table:
                table.append(dict(hip=float(hip), qpos=st[env.i_qpos:env.i_qpos + nq].tolist(),
                                  qvel=st[env.i_qvel:env.i_qvel + nv].tolist()))
        env.close()

    # the web model compiles to the same physics as the training model (visual geoms never collide, carry no mass)
    mw = mujoco.MjModel.from_xml_string(web_xml(MESHES))
    mt = mujoco.MjModel.from_xml_string(training_xml())
    for f in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "jnt_range", "actuator_gainprm",
              "actuator_biasprm", "actuator_forcerange", "dof_damping", "dof_armature", "eq_data"):
        assert np.array_equal(getattr(mw, f), getattr(mt, f)), f
    assert mw.opt.timestep == mt.opt.timestep == spec.DT_PHYS
    vis = [g for g in range(mw.ngeom) if mw.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    assert all(mw.geom_contype[g] == 0 and mw.geom_conaffinity[g] == 0 for g in vis)

    # Contact at the lower roll of the printed rear shell (hardware/shell-front-rear/generate.py).
    # Its mass is already included in the full build. Disable contact for the bare frame in JS.
    tail = ('<geom name="c_tail" class="col" type="capsule" mass="0" size="0.010" '
            'fromto="-0.120 -0.009 -0.070 -0.120 0.009 -0.070" friction="0.3 0.01 0.001"/>')
    xml = web_xml("").replace('<geom name="c_body"', tail + '\n      <geom name="c_body"', 1)
    open(os.path.join(a.out, "chick.xml"), "w").write(xml)
    files = sorted(set(re.findall(r'file="([^"]+)"', xml)))
    for f in files:
        shutil.copyfile(os.path.join(MESHES, f), os.path.join(a.out, "meshes", f))

    policy = export_policy(a.policy, spec.OBS_DIM)
    normal = export_policy(os.path.join(ROOT, "models/v9a/policy.npz"), spec.OBS_DIM + spec.POS_DIM)
    fast = export_policy(os.path.join(ROOT, "models/v13p4/policy.npz"), spec.OBS_DIM + spec.POS_DIM)
    rise = {k[5:]: v for k, v in vars(C).items() if k.startswith("RISE_")}
    rise["HZ"] = C.IO_HZ
    # Use the real jump height/hip mapping and the v9a key-jump stiffness.
    _, hips = hip_table()
    jump = dict(hips=hips.tolist(), low=C.H_LO, high=C.H_HI, downRate=C.H_RATE,
                settle=C.JKEY_SETTLE, timeout=C.JKEY_MAX, pushKp=10.0, pushKd=C.JUMP_KD,
                pushMin=C.JUMP_PUSH_MIN, pushMax=C.JUMP_PUSH_MAX,
                speed=C.JKEY_V_MAX, speedMargin=C.JKEY_V_SLACK,
                torqueRate=C.JUMP_PUSH_TAU_V, torqueMax=C.JUMP_PUSH_TAU_MAX,
                tuck=C.JUMP_TUCK_H, land=C.JUMP_LAND_H, legRate=C.JUMP_LEG_V,
                airKp=C.JUMP_AIR_KP, airKd=C.JUMP_AIR_KD, landKp=C.JUMP_LAND_KP, landKd=C.JUMP_LAND_KD,
                pitchKp=C.AIR_PITCH_KP, pitchKd=C.AIR_PITCH_KD, pitchTau=C.AIR_PITCH_TAU, maxSpin=C.AIR_PITCH_W,
                sink=C.JUMP_SINK, squatMax=C.JUMP_SQUAT_MAX, riseRate=C.JUMP_RISE_V, hold=C.JUMP_HOLD)
    S = spec
    scene = dict(
        meshes=files,
        spec=dict(DT_PHYS=S.DT_PHYS, DECIM=S.DECIM, HIP_SCALE=S.HIP_SCALE, H_MIN=S.H_MIN, H_MAX=S.H_MAX,
                  H_STAND=S.H_STAND, VX_MAX=S.VX_MAX, WZ_MAX=S.WZ_MAX, TPK_W=S.TPK_W, W0_W=S.W0_W,
                  HIP_STAND=S.HIP_STAND, HIP_LO=S.HIP_LO, HIP_HI=S.HIP_HI),
        position=dict(radius=S.R_W, track=S.TRACK, xMax=S.POS_X_MAX, yawMax=S.POS_YAW_MAX),
        builds=builds, table=table, policy=policy, normal=normal, fast=fast, rise=rise, jump=jump)
    json.dump(scene, open(os.path.join(a.out, "scene.json"), "w"))
    print("exported %d meshes, %d start states, policy %s -> %s" % (len(files), len(table), policy["source"], a.out))
    print(
        "builds:",
        {b: round(v["mass"], 4) for b, v in builds.items()},
        "hidden in skeleton:",
        len(builds["skeleton"]["hide"]),
    )


if __name__ == "__main__":
    main()
