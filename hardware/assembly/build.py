"""Build the offline assembly guide with python -m hardware.assembly.build."""

import argparse
import base64
import json
import subprocess
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh as tm

from hardware.assembly.machine import machine
from hardware.wiring.wlib import assembly_meshes
from microchick import geometry as P

HERE = Path(__file__).resolve().parent
THREE = HERE / "node_modules/three"
GUIDE = HERE / "chick_explode.html"
SHELL = HERE / "shell.html"
M = md.Manifold
COLORS = {
    "front": "FFD146",
    "rear": "FFD146",
    "key": "038985",
    "beak": "F88723",
    "eye": "151316",
    "battery": "606062",
    "chassis": "ABB4C2",
    "hub": "ABB4C2",
    "head": "ABB4C2",
    "imu": "39393C",
    "k1": "414A5A",
    "pin": "A9A9AE",
    "usb": "43434C",
    "tyre": "323032",
    "A": "038985",
    "B": "D45824",
    "C": "3260BD",
}


def triangles(solid):
    raw = solid.to_mesh64()
    return tm.Trimesh(raw.vert_properties[:, :3], raw.tri_verts, process=False)


def unit(v):
    return v / np.linalg.norm(v)


def frame(p, axis):
    ref = [0, 0, 1] if abs(axis[2]) < 0.85 else [0, 1, 0]
    x = unit(np.cross(ref, axis))
    return np.column_stack((x, np.cross(axis, x), axis, p))


def box(low, high):
    return M.cube(np.subtract(high, low)).translate(low)


def fasteners(split):
    """M3 button head seats, inward axes and distance to the brass inserts (mm)."""
    center = np.array(P.EGG_C)
    radii = np.array(P.EGG_R)
    for group, x in (("A", -28), ("B", 18)):
        for side in (-1, 1):
            y = 7 * side
            z = center[2] - radii[2] * np.sqrt(1 - ((x - center[0]) / radii[0]) ** 2 - (y / radii[1]) ** 2)
            p = np.array([x, y, z])
            n = unit((center - p) / radii**2)
            p -= 0.75 * n
            # First intersection of the screw axis with the inner keel surface.
            inner = radii - P.SHELL_T
            u, v = (p - center) / inner, n / inner
            stack = min(np.roots([v @ v, 2 * u @ v, u @ u - 1]))
            yield group, side, p, n, stack
    for side in (-1, 1):
        yield "C", side, np.array([split - 2.9, 16 * side, 141]), np.array([1.0, 0.0, 0.0]), 2.9


def screw():
    head = M.sphere(1, 48).scale((2.85, 2.85, 1.27)).translate((0, 0, -0.38))
    head ^= box([-3, -3, -2], [3, 3, -0.38])
    head += M.cylinder(0.38, 2.85, 2.85, 64).translate((0, 0, -0.38))
    head -= M.cylinder(1.4, 2 / np.sqrt(3), 2 / np.sqrt(3), 6).translate((0, 0, -2))
    return head + M.cylinder(8, 1.5, 1.5, 48)


def paths(solid, origin, up):
    """Project each closed outline onto the SVG section plane."""
    x = np.array([1.0, 0.0, 0.0])
    section = triangles(solid).section(plane_origin=origin, plane_normal=np.cross(x, up))
    if section is None:
        raise ValueError("Section misses the part")
    result = []
    for contour in section.discrete:
        local = contour - origin
        points = zip(local @ x, local @ -np.asarray(up))
        result.append("M" + "L".join(f"{x:.3f} {y:.3f}" for x, y in points) + "Z")
    return "".join(result)


def encode(data):
    return base64.b64encode(data).decode("ascii")


def pack(name, part, color):
    """Quantize the viewer copy only. Each part has its own local bounding box."""
    t = tm.graph.smooth_shade(part, angle=np.radians(34), facet_minarea=None)
    low, high = t.bounds
    size = high - low
    if len(t.vertices) >= 65536 or np.any(size <= 0):
        raise ValueError(f"Cannot encode {name} as a 16-bit mesh")
    pos = np.rint((t.vertices - low) / size * 65535).astype("<u2")
    normals = np.rint(t.vertex_normals * 127).astype("i1")
    error = np.max(np.abs(t.vertices - (low + pos / 65535 * size)))
    if error >= 0.003:
        raise ValueError(f"{name} quantization error {error} mm")
    # Equal-key groups in smooth_shade may arrive in a different order across
    # CPU implementations. Sort whole faces without changing their winding.
    faces = t.faces.astype("<u2")
    faces = faces[np.lexsort(faces.T[::-1])]
    return [
        name,
        color,
        low.tolist(),
        size.tolist(),
        encode(pos),
        encode(normals),
        encode(faces),
    ]


def assets():
    parts, axes, sections, solids = [], {}, {}, {}
    for name, _, points in assembly_meshes():
        # Suffixes in the viewer refer to the robot's left and right.
        if name.startswith("cover_"):
            name = name.removeprefix("cover_").replace("_l", "_L").replace("_r", "_R")
        faces = np.arange(points.size // 3).reshape(-1, 3)
        t = tm.Trimesh(points.reshape(-1, 3), faces)
        parts.append(pack(name, t, COLORS.get(name.split("_")[0], "27272B")))
        if name in ("rear", "front", "key_L", "key_R", "chassis_r"):
            solid = M(md.Mesh64(np.array(t.vertices), np.array(t.faces, dtype=np.uint64)))
            if solid.is_empty() or solid.status() != md.Error.NoError:
                raise ValueError(f"Invalid section mesh {name}")
            solids[name] = solid

    split = solids["front"].bounding_box()[0]
    # Section the left wing and show a 3D cutaway of the opposite wing.
    origin = np.array([split, 92.0, 8.001])
    crop = box([split - 17, 78, -8], [split + 17, 103, 19])
    sections["W"] = {k: paths(solids[k] ^ crop, origin, [0.0, 1.0, 0.0]) for k in ("rear", "front", "key_L")}
    crop = box([split - 17, -102, -4], [split + 17, -78, 8.001])
    for name, color in (("rear", "F6AC2D"), ("front", "FFCF45"), ("key_R", "00A798")):
        parts.append(pack("detail_" + name, triangles(solids[name] ^ crop), color))

    bolt = screw()
    insert = M.cylinder(4, 2.02, 2.02, 64) - M.cylinder(6, 1.5, 1.5, 64).translate((0, 0, -1))
    for group, side, p, n, stack in fasteners(split):
        key = group + str(side)
        axes[key] = [p.tolist(), n.tolist()]
        b = bolt.transform(frame(p, n))
        nut = insert.transform(frame(p + stack * n, n))
        parts.append(pack("bolt_" + key, triangles(b), COLORS[group]))
        parts.append(pack("insert_" + key, triangles(nut), "DA9945"))
        if side == 1:
            continue
        up = np.array([0.0, 0.0, 1.0]) if group == "C" else unit(np.array([0.0, n[1], n[2]]))
        crop = box(p - 23, p + 23)
        pieces = {"rear": solids["rear"], "front": solids["front"], "nut": nut, "screw": b}
        if group != "C":
            pieces["base"] = solids["chassis_r"]
        section = {"axis": [float(n[0]), float(-up @ n)]}
        for label, obj in pieces.items():
            piece = obj ^ crop
            if not piece.is_empty():
                section[label] = paths(piece, p, up)
        sections[group] = section
    return parts, axes, sections


def document(payload, template_name, script_name):
    script = subprocess.check_output(
        [
            HERE / "node_modules/.bin/esbuild",
            "--bundle",
            "--minify",
            "--format=iife",
            "--loader=js",
            "--log-level=warning",
            "--target=es2020",
        ],
        input=(HERE / script_name).read_bytes(),
        cwd=HERE,
    ).decode()
    # Trim padding inside the bundled shader sources, preserving line breaks.
    script = "\n".join(line.rstrip() for line in script.split("\n"))
    template = (HERE / template_name).read_text()
    template = template.replace("/*MARK*/", (HERE / "mark.svg").read_text().strip())
    if "/*STYLE*/" in template:
        template = template.replace("/*STYLE*/", (HERE / "machine.css").read_text().strip())
    if "/*HIP-POSTER*/" in template:
        image = (HERE.parent / "wiring/out/hip_route.png").read_bytes()
        template = template.replace("/*HIP-POSTER*/", encode(image))
    for label, value in {
        "POSTER": encode((HERE.parents[1] / "docs/assets/assembly.png").read_bytes()),
        "THREE-LICENSE": "/* " + (THREE / "LICENSE").read_text() + " */",
        "ASSETS": json.dumps(payload, separators=(",", ":"), allow_nan=False),
        "VIEWER": script.replace("</script", r"<\/script"),
    }.items():
        marker = "/*" + label + "*/"
        if template.count(marker) != 1:
            raise ValueError(f"Invalid template marker {label}")
        template = template.replace(marker, value)
    return template


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify the published file without writing")
    args = parser.parse_args()
    payload = assets()

    for target, content, template, script in (
        (SHELL, payload, "page.html", "viewer.js"),
        (GUIDE, machine(*payload[:2]), "machine.html", "machine.js"),
    ):
        html = document(content, template, script).encode()
        if args.check:
            if target.read_bytes() != html:
                raise SystemExit(f"{target.name} is out of date. Run python -m hardware.assembly.build")
        else:
            target.write_bytes(html)
        print(f"{target.name}  {len(html)} bytes")


if __name__ == "__main__":
    main()
