"""Shared paths for a source checkout or a staged K1 application."""
import os
from pathlib import Path

_source = Path(__file__).resolve().parents[2]
_default = _source if (_source / "src/microchick").is_dir() else Path.cwd()
ROOT = os.path.abspath(os.path.expanduser(os.getenv("MICROCHICK_ROOT", str(_default))))
STATE = os.path.expanduser(os.getenv("MICROCHICK_STATE", os.path.join(ROOT, "state")))
