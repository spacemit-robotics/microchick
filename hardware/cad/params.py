"""Shared dimensions for the FreeCAD interpreter and Python runtime."""
from pathlib import Path
import sys

# FreeCAD runs its own interpreter, outside the editable environment.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from microchick.geometry import *  # noqa: F403, E402
