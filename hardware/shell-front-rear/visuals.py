"""Install the printable shell as massless visuals in the URDF and MJCF.

Reuse each STL directly. Poses below map the print bed into the hip frame.
The calibrated reference inertias and the collision primitives are independent.
"""
import argparse
import json
from pathlib import Path

from lxml import etree as ET
import numpy as np
from scipy.spatial.transform import Rotation

from generate import FACE, KEY_Y, KEY_Z, SPLIT, face_datum, frame

HERE = Path(__file__).resolve().parent
RES = HERE.parents[1] / "resources"
YELLOW = "1 0.819608 0.27451 1"
BLACK = "0.082353 0.07451 0.086275 1"
ORANGE = "0.972549 0.529412 0.137255 1"


def placements():
    """Name, print file, color, position (mm) and rotation for all seven parts."""
    for name, pitch in (("front", 90), ("rear", -90)):
        rot = Rotation.from_euler("zy", [-90, pitch], degrees=True)
        yield name, name, YELLOW, [SPLIT, 0, 40], rot
    for side, sign in (("l", 1), ("r", -1)):
        rot = Rotation.from_euler("x", -90, degrees=True)
        pos = [SPLIT, sign * KEY_Y, KEY_Z] - rot.apply([0, 0, 1.5])
        yield "key_" + side, "key", YELLOW, pos, rot
    for side, sign in (("l", 1), ("r", -1), ("", 0)):
        p, n = face_datum(sign * FACE[0], FACE[1]) if sign else face_datum(0, 48)
        seat = p - n * ((4.35 if sign else 2.25) - 0.18)
        rot = Rotation.from_matrix(frame(seat, n)[:, :3])
        if sign:
            yield "eye_" + side, "eye_x2", BLACK, seat, rot
        else:
            yield "beak", "beak", ORANGE, seat, rot


def fmt(values):
    return " ".join(f"{x:.10g}" if abs(x) > 1e-12 else "0" for x in values)


def replace(parent, tag, prefix, names, replacements):
    old = [item for item in parent.findall(tag)
           if item.get("name") in names or item.get("name", "").startswith(prefix)]
    if not old:
        raise ValueError(f"Missing {tag} group in {parent.tag}")
    index = parent.index(old[0])
    for item in old:
        parent.remove(item)
    for offset, new in enumerate(replacements):
        new.tail = old[-1 if offset == len(replacements) - 1 else 0].tail
        parent.insert(index + offset, new)


def generate(check=False):
    def publish(path, data):
        if check:
            if path.read_bytes() != data:
                raise ValueError(f"Outdated shell visual: {path.name}")
        else:
            path.write_bytes(data)

    mjcf, urdf = RES / "mjcf/chick.xml", RES / "urdf/chick.urdf"
    mj, ur = ET.parse(mjcf), ET.parse(urdf)
    reference = json.loads((RES / "drop_skeleton.json").read_text())["parts"]
    # The reference CAD combines the switch, converter and wiring in one
    # envelope. It has no counterpart at this location in the front/rear build.
    # Remove the visual only. Keep the calibrated base inertia unchanged.
    reference.append("buck_switch_xt30")
    assets, colors, geoms, visuals = {}, {}, [], []
    scale = "0.001 0.001 0.001"
    for name, source, rgba, pos, rot in placements():
        mesh = "cover_" + source
        part = "cover_" + name
        filename = mesh + ".stl"
        xyz = fmt(np.asarray(pos) / 1000)
        if mesh not in assets:
            publish(RES / "meshes" / filename, (HERE / "stl" / (source + ".stl")).read_bytes())
            assets[mesh] = ET.Element("mesh", name=mesh, file=filename, scale=scale)
            colors[mesh] = ET.Element("material", name="m_" + mesh)
            ET.SubElement(colors[mesh], "color", rgba=rgba)
        quat = fmt(np.roll(rot.as_quat(), 1))
        geoms.append(ET.Element("geom", name="v_" + part, type="mesh", mesh=mesh, pos=xyz,
                                quat=quat, rgba=rgba, mass="0"))
        visual = ET.Element("visual", name=part)
        ET.SubElement(visual, "origin", xyz=xyz, rpy=fmt(rot.as_euler("xyz")))
        ET.SubElement(ET.SubElement(visual, "geometry"), "mesh",
                      filename="package://chick_description/meshes/" + filename, scale=scale)
        ET.SubElement(visual, "material", name="m_" + mesh)
        visuals.append(visual)
    replace(mj.find("asset"), "mesh", "cover_", reference, list(assets.values()))
    replace(mj.find(".//body[@name='base_link']"), "geom", "v_cover_",
            {"v_" + name for name in reference}, geoms)
    replace(ur.getroot(), "material", "m_cover_", {"m_" + name for name in reference}, list(colors.values()))
    replace(ur.find("link[@name='base_link']"), "visual", "cover_", reference, visuals)
    publish(mjcf, ET.tostring(mj, encoding="utf-8") + b"\n")
    publish(urdf, b'<?xml version="1.0"?>\n' + ET.tostring(ur, encoding="utf-8") + b"\n")
    print("Verified" if check else "Installed", len(visuals), "shell parts in URDF and MJCF")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    generate(parser.parse_args().check)
