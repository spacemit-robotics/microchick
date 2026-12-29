"""Load exactly the network whose digest selects the runtime defaults."""
import hashlib
import io
from pathlib import Path

from microchick.control import config
from microchick.policy import spec


def load_policy(path):
    data = Path(path).read_bytes()
    return spec.NpPolicy(io.BytesIO(data)), hashlib.sha256(data).hexdigest()


def defaults(profile, digest):
    if profile not in ("v9", "v10", "v11", "teacher"):
        return None
    speed = config.V_FOLLOW_FAST if digest in config.FAST_POLICIES else spec.V_AMAX
    friction = (spec.FRIC_TAU, spec.FRIC_EPS, spec.FRIC_HZ)
    return friction, spec.FRIC_W, speed
