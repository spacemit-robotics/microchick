"""Mass properties of the base_link parts a partial build leaves out, for the RL env's build randomization.
Skeleton = chassis, legs, motors, electronics; no shell, wings, eyes, face, speaker.
Same method as hardware/cad/describe.py (uniform density per part STL, manifest mass). Writes
resources/drop_skeleton.json
with the full base_link mass it was computed against; microchick.simulation.env.ChickEnv refuses a model whose base
mass differs (stale file).
Run on the PC: python training/drop_props.py"""
import json
import os

import mujoco
import numpy as np
import trimesh

from microchick.paths import ROOT
DROP = ("shell_", "wing_", "tuft", "beak", "tail_hatch", "eye_", "pocket_", "camera", "speaker_mic",
        "magnet", "steel_disc", "power_button")

man = json.load(open(os.path.join(ROOT, "build/manifest.json")))
base = [p for p in man["parts"] if p["link"] == "base_link"]
drop = [p for p in base if p["name"].startswith(DROP)]
assert all(p["link"] == "base_link" for p in man["parts"] if p["name"].startswith(DROP)), (
    "a dropped part is not on base_link"
)
M, S, items = 0.0, np.zeros(3), []
for p in drop:
    m = trimesh.load(os.path.join(ROOT, "build/stl", p["name"] + ".stl"))
    assert m.is_watertight and abs(m.volume / p["volume_mm3"] - 1) < 0.02, p["name"]
    mass = p["mass_g"] / 1000.0
    com = np.array(m.center_mass) / 1000.0
    inertia = m.moment_inertia * (p["mass_g"] / m.volume) * 1e-9          # kg m^2 about the part COM
    items.append((mass, com, inertia))
    M += mass
    S += mass * com
c = S / M
inertia = np.zeros((3, 3))
for mass, com, Ip in items:
    d = com - c
    inertia += Ip + mass * (d @ d * np.eye(3) - np.outer(d, d))
model = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "resources/mjcf/chick.xml"))
b = model.body("base_link").id
full = float(model.body_mass[b])
assert abs(full - sum(p["mass_g"] for p in base) / 1000.0) < 1e-6, (full, sum(p["mass_g"] for p in base))
out = dict(parts=[p["name"] for p in drop], mass=M, com=c.tolist(), I=inertia.tolist(), base_mass_full=full,
           base_com_full=model.body_ipos[b].tolist())
json.dump(out, open(os.path.join(ROOT, "resources/drop_skeleton.json"), "w"), indent=1)
print("dropped %d parts %.1f g, COM %s mm; base_link %.1f -> %.1f g" % (len(drop), M * 1000, np.round(c * 1000, 1),
                                                                      full * 1000, (full - M) * 1000))
