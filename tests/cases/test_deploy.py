"""Check the K1 staging tree in isolation, without any device or network access."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
PROBE = '''
from pathlib import Path
from microchick.control import run
from microchick.calibration import calib
from microchick.policy import spec, lqr, teacher
from microchick.teleop import front
import numpy as np

assert Path(run.__file__).resolve().is_relative_to(Path.cwd() / "src")
assert Path(calib.PATH) == Path.cwd() / "state/calib.json"
assert set(front.MODES) == {"ppo", "bc", "v13p4", "lqr"}
assert (Path(front.__file__).parent / "webpad.html").is_file()
for name, mode in front.MODES.items():
    args = mode["args"]
    assert not front.preflight(name, args)
    assert Path(args[1]).is_relative_to(Path.cwd())
    if "--lqr" in args:
        lqr.Lqr.load(args[1])
assert len(teacher.hip_table()[0])
weights = list(Path("models").glob("*/policy.npz"))
assert {p.parent.name for p in weights} == {"v5", "v9a", "v10bc", "v13p4"}
for path in weights:
    policy = spec.NpPolicy(str(path))
    assert np.isfinite(policy(np.zeros(policy.obs_dim))).all()
'''

with tempfile.TemporaryDirectory() as tmp:
    stage = Path(tmp).resolve()
    env = {k: v for k, v in os.environ.items() if not k.startswith("MICROCHICK_")
           and k not in ("PYTHONPATH", "WHEEL")}
    cmd = ["bash", ROOT / "scripts/deploy_k1.sh"]
    subprocess.run(cmd, env=dict(env, LOCAL=str(stage)), check=True)
    assert {p.name for p in stage.iterdir()} == {"bin", "src", "models", "services", "config"}
    assert not (stage / "src/microchick/simulation").exists()
    assert not list(stage.rglob("*.pyc"))
    assert not list(stage.rglob("dm_imu"))
    subprocess.run([sys.executable, "-c", PROBE], cwd=stage, env=dict(env, PYTHONPATH="src"), check=True)
    saved = stage / "state/calib.json"
    saved.parent.mkdir(exist_ok=True)
    saved.write_text("existing device")
    subprocess.run(cmd, env=dict(env, LOCAL=str(stage)), check=True)
    assert saved.read_text() == "existing device"

    for name in ("microchick", "microchick-check", "microchick-run"):
        assert os.access(stage / "bin" / name, os.X_OK)
    launcher = stage / "bin/microchick-check"
    status = subprocess.check_output([launcher, "status"], env=dict(env, MICROCHICK_PYTHON=sys.executable,
                                     MICROCHICK_STATE=str(stage / "other")), text=True)
    assert "missing:" in status and "hip_zero" in status
    assert "microchick-check ports" in status and "8080" in status
    assert "systemctl stop chick-front" in status
    for doc in ("README.md", "docs/bringup.md"):
        guide = (ROOT / doc).read_text()
        assert "PREFIX=/opt/microchick bash build.sh" in guide and "microchick-check status" in guide
    assert saved.read_text() == "existing device"

    # Exercise the real preflight with a board-specific package inventory.
    ssh = stage / "ssh"
    ssh.write_text("""#!/bin/sh
set -eu
if [ "$2" = 'PYTHONPATH="$HOME/microchick/pylib" /usr/bin/python3 -' ]; then
    exec "$TEST_PYTHON" -I -c '
import importlib.metadata as md
import os, sys
def version(name):
    v = os.environ[{"dm-imu":"TEST_DM", "pyserial":"TEST_SERIAL"}[name]]
    if v == "missing":
        raise md.PackageNotFoundError(name)
    return v
md.version = version
exec(sys.stdin.read())
' "$3"
fi
cat > "$TEST_TAR"
""")
    ssh.chmod(0o755)
    archive = stage / "uploaded.tar"
    remote = dict(env, PATH=str(stage) + os.pathsep + env["PATH"], K1="mock",
                  TEST_PYTHON=sys.executable, TEST_TAR=str(archive))
    hint = ('/usr/bin/python3 -m pip install --upgrade --target "$HOME/microchick/pylib" '
            "'dm-imu==1.0.0' 'pyserial>=3.5'")
    assert hint in (ROOT / "docs/bringup.md").read_text()
    for imu, serial in (("missing", "3.5"), ("0.9.0", "3.5"), ("1.0.0", "missing"), ("1.0.0", "3.4")):
        result = subprocess.run(cmd, env=dict(remote, TEST_DM=imu, TEST_SERIAL=serial), capture_output=True, text=True)
        assert result.returncode != 0 and not archive.exists()
        assert hint in result.stderr and imu in result.stderr and serial in result.stderr
        assert "Traceback" not in result.stderr and "Broken pipe" not in result.stderr
    subprocess.run(cmd, env=dict(remote, TEST_DM="1.0.0", TEST_SERIAL="3.5"), check=True)
    assert archive.stat().st_size > 0
    # A local pyserial wheel covers a missing board package.
    wheel = stage / "pyserial-test.whl"
    with zipfile.ZipFile(wheel, "w") as z:
        z.writestr("serial/__init__.py", "")
    archive.unlink()
    subprocess.run(cmd, env=dict(remote, TEST_DM="1.0.0", TEST_SERIAL="missing", WHEEL=str(wheel)), check=True)
    assert archive.stat().st_size > 0
print("DEPLOY OK")
