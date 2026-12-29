"""Check the published STL files after running shell-front-rear/generate.py."""
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
import trimesh

ROOT = Path(__file__).resolve().parents[2]
HW = ROOT / "hardware"
SHELL_FILES = {"front.stl", "rear.stl", "key.stl", "eye_x2.stl", "beak.stl"}
SHELL_TOL_MM = 1e-6
PARTS = ("coupon_holes", "coupon_rings", "chassis_l", "chassis_r", "head_tray",
         "thigh_l", "thigh_r", "link_l", "link_r", "calf_l", "calf_r",
         "hub_l", "hub_r", "tyre_l", "tyre_r")


def oriented_faces(faces):
    """Ignore face order and cyclic rotations, preserving winding and multiplicity."""
    first = faces.argmin(axis=1)
    rows = np.take_along_axis(faces, (first[:, None] + np.arange(3)) % 3, axis=1)
    return rows[np.lexsort(rows.T[::-1])]


def compare_shell(reference, rebuilt):
    original, new = (trimesh.load_mesh(path) for path in (reference, rebuilt))
    for path, mesh in ((reference, original), (rebuilt, new)):
        if not mesh.is_volume or mesh.body_count != 1:
            raise ValueError(f"{path} must be a single closed solid")
    if len(original.vertices) != len(new.vertices) or len(original.faces) != len(new.faces):
        raise ValueError(f"{reference.name}: vertex or face count changed")
    distance, index = cKDTree(original.vertices).query(new.vertices)
    if distance.max() > SHELL_TOL_MM or len(np.unique(index)) != len(index):
        raise ValueError(f"{reference.name}: vertex mismatch (max distance {distance.max():.9g} mm)")
    if not np.array_equal(oriented_faces(original.faces), oriented_faces(index[new.faces])):
        raise ValueError(f"{reference.name}: triangle connectivity or winding changed")


def check_shell():
    expected = HW / "shell-front-rear/stl"
    generated = ROOT / "build/shell-front-rear"
    for folder in (expected, generated):
        diff = SHELL_FILES ^ {p.name for p in folder.glob("*.stl")}
        if diff:
            raise ValueError(f"Missing or extra STLs in {folder}: {sorted(diff)}")
    for name in sorted(SHELL_FILES):
        compare_shell(expected / name, generated / name)
    print(f"{len(SHELL_FILES)} shell STLs match (tolerance {SHELL_TOL_MM:g} mm, oriented faces checked)")


def check_batch():
    from batch import turned
    from print_orient import lookup

    source = HW / "reference/print/stl"
    batch = HW / "batches/01-skeleton/stl"
    files = {f"{i:02d}_{part}.stl": part for i, part in enumerate(PARTS, 1)}
    unexpected = set(files) ^ {p.name for p in batch.glob("*.stl")}
    if unexpected:
        raise ValueError(f"Missing or extra skeleton STLs: {sorted(unexpected)}")
    for filename, part in files.items():
        if not part.startswith("coupon_"):
            mesh = ROOT / "resources/meshes" / (part + ".stl")
            if mesh.read_bytes() != (source / mesh.name).read_bytes():
                raise ValueError(f"{part} differs between simulation and print sources")
        direction = (0, 0, -1) if part.startswith("coupon_") else lookup(part)[1]
        model, _ = turned(part, direction, source)
        printed = trimesh.load_mesh(batch / filename)
        if (not printed.is_volume or len(printed.faces) != len(model.faces)
                or not np.isclose(printed.volume, model.volume, rtol=1e-5)):
            raise ValueError(f"{filename} differs from print source")
        # A minimum-area rectangle can pick either end of the long axis.
        tree = cKDTree(printed.vertices)
        error = min(tree.query(model.vertices * signs)[0].max()
                    for signs in ((1, 1, 1), (-1, -1, 1)))
        if error > 0.001:
            raise ValueError(f"{filename} differs in print orientation by {error:.5f} mm")
    print(f"{len(files)} skeleton STLs match the print sources")


if __name__ == "__main__":
    check_shell()
    check_batch()
