"""Verify shell placement and the two viewer modes without opening a window."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from microchick.paths import ROOT
from microchick.simulation.backend import Sim
from microchick.simulation.env import shell_visuals

RES = Path(ROOT) / "resources"


def test_shell_visuals():
    xml = ET.parse(RES / "mjcf/chick.xml")
    urdf = ET.parse(RES / "urdf/chick.urdf")
    expected = {"front", "rear", "eye_l", "eye_r", "beak", "key_l", "key_r"}
    model = Sim(build="full", visual=True)
    m, d = model.m, model.d
    names = shell_visuals(m)
    assert set(names) == {"v_cover_" + part for part in expected}
    assert len(names) == 7
    for name in names:
        g = m.geom(name)
        assert g.contype[0] == g.conaffinity[0] == 0 and g.rgba[3] == 1
        geom = xml.find(f".//geom[@name='{name}']")
        assert geom.get("mass") == "0"
        visual = urdf.find(f"link[@name='base_link']/visual[@name='{name[2:]}']")
        assert visual.find("geometry/mesh").get("filename").endswith("/" + geom.get("mesh") + ".stl")
        origin = visual.find("origin")
        assert origin.get("xyz") == geom.get("pos")
        r = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        q = Rotation.from_quat(np.roll(np.fromstring(geom.get("quat"), sep=" "), -1))
        assert np.allclose(r.as_matrix(), q.as_matrix(), atol=1e-8)
    # Reconstruct in the hip frame after MuJoCo has centered and rotated its meshes.
    mujoco.mj_forward(m, d)
    base = m.body("base_link").id
    for half in ("front", "rear"):
        g = m.geom("v_cover_" + half).id
        mesh = m.geom_dataid[g]
        start, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
        vertices = m.mesh_vert[start:start + count] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        local = (vertices - d.xpos[base]) @ d.xmat[base].reshape(3, 3)
        seam = local[:, 0].min() if half == "front" else local[:, 0].max()
        assert abs(seam + 0.013) < 1e-6
    skeleton = Sim(build="skeleton", visual=True).m
    assert all(skeleton.geom(name).rgba[3] == 0 for name in names)
    assert m.body_mass[base] > skeleton.body_mass[base]


def test_diagram_meshes():
    """The assembly guide and wiring sections use the installed shell, in mm."""
    from hardware.wiring.wlib import assembly_meshes

    parts = {name: vertices for name, _, vertices in assembly_meshes()}
    reference = set(json.loads((RES / "drop_skeleton.json").read_text())["parts"])
    assert not reference.intersection(parts)
    assert {key for key in parts if key.startswith("cover_")} == {
        "cover_front", "cover_rear", "cover_eye_l", "cover_eye_r",
        "cover_key_l", "cover_key_r", "cover_beak",
    }
    left, right = parts["cover_key_l"], parts["cover_key_r"]
    np.testing.assert_allclose(np.ptp(left.reshape(-1, 3), axis=0), [12, 3, 10], atol=1e-5)
    for points, y in ((left, 92), (right, -92)):
        bounds = points.reshape(-1, 3)
        np.testing.assert_allclose((bounds.min(0) + bounds.max(0)) / 2, [-13, y, 8], atol=1e-5)
    assert abs(parts["cover_front"][:, :, 0].min() + 13) < 1e-5
    assert abs(parts["cover_rear"][:, :, 0].max() + 13) < 1e-5


def test_complete_assembly_guide():
    """Check the actual offline file. A cover-only drawing cannot replace the whole robot."""
    from collections import Counter

    from hardware.wiring.wlib import assembly_meshes

    hw = Path(ROOT) / "hardware"
    path = hw / "assembly" / "chick_explode.html"
    guide = path.read_text()
    data, _ = json.JSONDecoder().raw_decode(guide.split("const PARTS=", 1)[1])
    ids = {row[0] for row in data["meshes"]}
    assert "buck_switch_xt30" not in ids
    assert "buck_switch_xt30" not in (hw / "assembly" / "shell.html").read_text()
    for file in ("urdf/chick.urdf", "mjcf/chick.xml"):
        assert "buck_switch_xt30" not in (RES / file).read_text()
    assert "MOS" not in (hw / "bom" / "bom_purchased.csv").read_text()
    assert 'id="paths"' in guide and 'id="pathSummary"' in guide
    parts = {name: mesh.reshape(-1, 3) for name, _, mesh in assembly_meshes()}
    expected = {name for name in parts if not name.startswith("cover_")}
    expected |= {"front", "rear", "key_L", "key_R", "eye_L", "eye_R", "beak"}
    assert ids - {n for n in ids if n.startswith(("bolt_", "insert_"))} == expected
    assert len(data["axes"]) == 6
    assert {n for n in ids if n.startswith("bolt_")} == {"bolt_" + k for k in data["axes"]}
    assert {n for n in ids if n.startswith("insert_")} == {"insert_" + k for k in data["axes"]}
    assert Counter(f["kind"] for f in data["hardware"]) == {
        "csk": 24, "socket": 25, "pan": 8, "nut": 5, "insert": 10,
    }
    # Looking forward from the battery, the converter is to the left of the mast.
    tray = parts["head_tray"]
    x0, x1, y0, y1, z0, z1 = data["buck"]
    assert tray[:, 0].min() < x0 < x1 < 0 and 0 < y0 < y1 < tray[:, 1].max()
    assert z0 < z1 and 0 <= tray[:, 2].min() - z1 < 1
    assert parts["usb_can"][:, 1].max() < 0
    assert 'id="underside"' in guide
    assert len(data["boards"]) == 4 and len(data["wires"]) == 2
    for side, line in zip((1, -1), data["wires"]):
        stack = {b["layer"]: b["boxes"] for b in data["boards"] if b["sign"] == side}
        assert set(stack) == {0, 1}
        for pcb, xt, socket in stack.values():
            # Left XT30s face rearward, right XT30s face forward.
            center = np.mean(pcb[:2])
            assert side * (np.mean(xt[:2]) - center) < 0 < side * (np.mean(socket[:2]) - center)
        box = np.array(stack[0][2]).reshape(3, 2)
        assert np.all(box[:, 0] <= line[-1]) and np.all(line[-1] <= box[:, 1])
    entry = hw / "reference" / "assembly" / "chick_explode.html"
    assert str(path.relative_to(hw)) in entry.read_text()


def test_hip_harnesses():
    """Check both socket faces, the offline model and the published motion sweep."""
    from hardware.wiring.body_route import hip_route, measure
    from hardware.wiring.wlib import assembly_meshes

    hw = Path(ROOT) / "hardware"
    guide = (hw / "assembly/chick_explode.html").read_text()
    data, _ = json.JSONDecoder().raw_decode(guide.split("const PARTS=", 1)[1])
    assert 'id="hipViews"' in guide and 'id="hipPoster"' in guide
    parts = {n: pts.reshape(-1, 3) for n, _, pts in assembly_meshes() if n.startswith("j3507_plug_")}
    report = measure()
    assert report == json.loads((hw / "wiring/out/hip_route.json").read_text())
    assert report["poses_per_side"] == 81
    assert report["bundle_diameter_mm"] == 2 * data["cableRadius"]
    for side, sign in (("left", 1), ("right", -1)):
        wire = np.asarray(data["hips"][side])
        np.testing.assert_array_equal(wire, hip_route(side))
        assert np.isfinite(wire).all() and np.all(wire[:, 1] * sign > 0)
        assert np.linalg.norm(np.diff(wire, axis=0), axis=1).max() <= 0.501
        plug = parts["j3507_plug_" + side[0]]
        assert np.all(plug.min(0) <= wire[0]) and np.all(wire[0] <= plug.max(0))
        assert wire[0, 2] == plug[:, 2].min() and wire[1, 2] < wire[0, 2]
        adapter = next(b for b in data["boards"] if b["sign"] == sign and b["layer"] == 1)
        low, high = np.array(adapter["boxes"][2]).reshape(3, 2).T
        assert np.all(low <= wire[-1]) and np.all(wire[-1] <= high)
        assert sign * (wire[-2, 0] - wire[-1, 0]) > 0
        assert min(report["routes"][side]["gaps_below_6_mm"].values()) > 0
