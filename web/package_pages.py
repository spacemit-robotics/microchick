"""Package the static simulator after running scripts/prepare_web.sh."""
from io import BytesIO
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

WEB = Path(__file__).resolve().parent
ROOT = WEB.parent
OUTPUT = ROOT / "build" / "microchick-pages.zip"

# Export only runtime files. A developer's assets directory may contain older meshes.
RUNTIME = (
    "index.html", "src/main.js", "src/chick.js", "src/jump.js", "src/recovery.js",
    "assets/chick.xml", "assets/scene.json", "vendor/VERSIONS",
    "vendor/mujoco/mujoco.js", "vendor/mujoco/mujoco.wasm", "vendor/mujoco/package.json",
    "vendor/three/three.module.js", "vendor/three/three.core.js", "vendor/three/LICENSE",
)


def main():
    scene = WEB / "assets/scene.json"
    if not scene.exists():
        raise SystemExit("Run sh scripts/prepare_web.sh before packaging the simulator.")
    files = {name: WEB / name for name in RUNTIME}
    files.update({name: ROOT / name for name in ("LICENSE", "NOTICE")})
    for mesh in json.loads(scene.read_text(encoding="utf-8"))["meshes"]:
        if Path(mesh).name != mesh or not mesh.endswith(".stl") or "\\" in mesh:
            raise ValueError(f"Invalid mesh name: {mesh}")
        name = f"assets/meshes/{mesh}"
        files[name] = WEB / name

    # Fixed timestamps and ordering keep repeated builds of the same files identical.
    package = BytesIO()
    with ZipFile(package, "w") as archive:
        archive.writestr(ZipInfo(".nojekyll"), b"")
        for name, source in sorted(files.items()):
            entry = ZipInfo(name)
            entry.external_attr = 0o100644 << 16
            archive.writestr(entry, source.read_bytes(), compress_type=ZIP_DEFLATED)
    OUTPUT.parent.mkdir(exist_ok=True)
    OUTPUT.write_bytes(package.getvalue())
    print(f"{OUTPUT} ({len(files) + 1} files)")


if __name__ == "__main__":
    main()
