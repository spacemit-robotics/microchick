"""Fixed J3507 harnesses in the hip frame, in mm. Run as a script to check both sides."""

import argparse
import json

import numpy as np
from scipy.spatial import cKDTree

if __package__:
    from .adapters import BUCK, board
    from .geom import Mesh
    from .leg_route import OUT, R, polyline_len, sample, side_route
    from .wlib import apply, assembly_meshes, poses, xform
else:
    from adapters import BUCK, board
    from geom import Mesh
    from leg_route import OUT, R, polyline_len, sample, side_route
    from wlib import apply, assembly_meshes, poses, xform


# Each 8P + 3P pair is shown as one nominal bundle. Start on the lower face
# of the motor plug and end inside the cable socket of the outer adapter.
GUIDES = {
    "left": [
        (0, 5.25, -25), (0, 5.5, -30.5), (8, 9, -32), (16, 10, -33),
        (18, 28, -33), (30, 30.5, -14), (31, 30.5, 8), (27, 30, 24),
        (24, 21, 38), (18, 14, 42.5), (9, 14, 42.5),
    ],
    "right": [
        (0, -5.25, -25), (0, -5.5, -30.5), (-12, -9, -31), (-21, -12, -31),
        (-20, -30, -31), (-40, -32, -24), (-40, -29, 8), (-40, -30, 24),
        (-40, -23, 39), (-40, -19, 42.5), (-25, -19, 42.5),
    ],
}


def hip_route(side):
    """Round each corner with a tangent quadratic and keep the two endpoints exact."""
    p = np.asarray(GUIDES[side], float)
    path = [p[0]]
    t = np.linspace(0, 1, 16)[:, None]
    for u, v, w in zip(p, p[1:], p[2:]):
        a, b = v + 0.38 * (u - v), v + 0.38 * (w - v)
        path.extend((1 - t)**2 * a + 2 * (1 - t) * t * v + t**2 * b)
    path.append(p[-1])
    return sample(np.asarray(path)).round(4)


def obstacles(side):
    yield "buck", BUCK
    for name, sign in (("left", 1), ("right", -1)):
        for layer in (0, 1):
            for part, box in zip(("pcb", "xt30", "socket"), board(sign, layer)):
                if name == side and layer == 1 and part == "socket":
                    continue
                yield f"{name}_{layer}_{part}", box


def measure():
    """Sample solid and cable gaps. Only the two intended mating contacts are excluded."""
    meshes = [(name, link, Mesh(tr)) for name, link, tr in assembly_meshes()]
    samples = {round(float(p["W"][1]), 6): p for p in poses(1.0)}
    routes = {side: hip_route(side) for side in GUIDES}
    reports = {}
    for side, points in routes.items():
        tree = cKDTree(points)
        gaps = {}

        def record(name, distance):
            gap = float(np.min(distance))
            if gap < min(6.0, gaps.get(name, np.inf)):
                gaps[name] = gap

        for name, box in obstacles(side):
            low, high = np.array(box).reshape(3, 2).T
            record(name, np.linalg.norm(points - np.clip(points, low, high), axis=1) - R)
        for name, line in routes.items():
            if name != side:
                record("hip_" + name, tree.query(line)[0] - 2 * R)
        for frame, pose in enumerate(samples.values()):
            for name, link, surface in meshes:
                if name == "j3507_plug_" + side[0] or (frame and link == "base_link"):
                    continue
                local = apply(np.linalg.inv(xform(link, pose)), points) if link != "base_link" else points
                record(name, surface.dist(local, reach=R + 6.1) - R)
            for wheel in GUIDES:
                for section, nodes in side_route(pose, wheel):
                    if frame and section == "to adapter":
                        continue
                    record("wheel_" + wheel, tree.query(sample(nodes))[0] - 2 * R)
        reports[side] = {
            "length_mm": round(polyline_len(points), 1),
            "gaps_below_6_mm": {name: round(gap, 2) for name, gap in sorted(gaps.items())},
        }
        if any(gap < 0 for gap in gaps.values()):
            raise ValueError(f"{side} hip cable intersects an obstacle: {gaps}")
    return {
        "bundle_diameter_mm": 2 * R, "sample_spacing_mm": 0.5,
        "axle_z_mm": [max(samples), min(samples)], "poses_per_side": len(samples),
        "excluded_contacts": ["own motor plug", "own adapter socket"],
        "routes": reports,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="compare against the published gaps")
    path = OUT / "hip_route.json"
    report = json.dumps(measure(), indent=2) + "\n"
    if parser.parse_args().check:
        if path.read_text() != report:
            raise SystemExit("Regenerate hip_route.json with body_route.py")
    else:
        OUT.mkdir(exist_ok=True)
        path.write_text(report)
    print(report, end="")
