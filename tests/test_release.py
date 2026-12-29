"""Check printable solids and the face ordering in the published offline guides."""
import base64
import json
from pathlib import Path

import numpy as np
import pytest


@pytest.mark.parametrize("name", ["shell", "chick_explode"])
def test_viewer_face_order(name):
    path = Path(__file__).resolve().parents[1] / "hardware/assembly" / f"{name}.html"
    data, _ = json.JSONDecoder().raw_decode(path.read_text().split("const PARTS=", 1)[1])
    meshes = data["meshes"] if isinstance(data, dict) else data[0]
    for part, _, _, _, _, _, encoded in meshes:
        faces = np.frombuffer(base64.b64decode(encoded), dtype="<u2").reshape(-1, 3)
        assert np.array_equal(np.lexsort(faces.T[::-1]), np.arange(len(faces))), part


def test_shell_geometry(tmp_path):
    tm = pytest.importorskip("trimesh")
    from hardware.cad.check_release import compare_shell

    reference, rebuilt = tmp_path / "a.stl", tmp_path / "b.stl"
    cube = tm.creation.box().apply_translation([0.5, 0.5, 0.5])
    cube.export(reference)
    shuffled = cube.copy()
    shuffled.faces = np.roll(shuffled.faces[::-1], 1, axis=1)
    shuffled.apply_translation([1e-12, 0, 0]).export(rebuilt)
    compare_shell(reference, rebuilt)

    cube.copy().apply_translation([0, 0, 0.001]).export(rebuilt)
    with pytest.raises(ValueError, match="vertex mismatch"):
        compare_shell(reference, rebuilt)

    # Rotate the same cube to flip the diagonals without moving its corners.
    rotated = cube.copy()
    rotated.apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [0, 0, 1], [0.5] * 3))
    rotated.export(rebuilt)
    with pytest.raises(ValueError, match="connectivity"):
        compare_shell(reference, rebuilt)

    cube.invert()
    cube.export(rebuilt)
    with pytest.raises(ValueError, match="closed solid"):
        compare_shell(reference, rebuilt)
