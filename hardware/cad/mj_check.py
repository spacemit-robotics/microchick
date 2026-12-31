import json
import numpy as np
import mujoco
import trimesh
import params as P
m = mujoco.MjModel.from_xml_path("resources/mjcf/chick.xml")
d = mujoco.MjData(m)
man = json.load(open("build/manifest.json"))
mujoco.mj_forward(m, d)
print(
    "nq %d nv %d nu %d neq %d, total mass %.4f kg (manifest %.4f)"
    % (m.nq, m.nv, m.nu, m.neq, m.body_subtreemass[1], man["total_mass_g"] / 1000)
)
# meshes land where the CAD put them
worst = 0
for p in man["parts"]:
    g = m.geom("v_" + p["name"]).id
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]: m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    w = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
    st = trimesh.load("build/stl/%s.stl" % p["name"]).bounds / 1000.0 + np.array([0, 0, P.GROUND_DROP / 1000])
    worst = max(worst, np.abs(np.array([w.min(0), w.max(0)]) - st).max())
print("mesh placement error max %.4f mm" % (worst * 1000))
# loop closure through the whole stroke, and axle height vs params
qadr = {j: m.jnt_qposadr[m.joint(j).id] for j in ("hip_l", "knee_l", "shoulder_l", "hip_r", "knee_r", "shoulder_r")}
err_loop = err_w = 0
for z in np.linspace(P.Z_CROUCH, P.Z_EXT, 41):
    q = P.joint_angles(P.leg_pose(z))
    for s in "lr":
        d.qpos[qadr["hip_" + s]] = q["hip"]
        d.qpos[qadr["knee_" + s]] = q["knee"]
        d.qpos[qadr["shoulder_" + s]] = q["shoulder"]
    mujoco.mj_kinematics(m, d)
    for s in "lr":
        err_loop = max(
            err_loop,
            np.linalg.norm(d.site_xpos[m.site("loop_%s_link" % s).id] - d.site_xpos[m.site("loop_%s_calf" % s).id]),
        )
        wz = d.xpos[m.body("wheel_" + s).id][2] - d.xpos[m.body("base_link").id][2]
        err_w = max(err_w, abs(wz * 1000 - z))
print("loop closure error over stroke %.4f mm, axle height error %.4f mm" % (err_loop * 1000, err_w * 1000))
