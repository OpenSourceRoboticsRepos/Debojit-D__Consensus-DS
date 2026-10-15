"""Old import path, kept so the hardware scripts run unchanged.

Loads consensus_ds.obstacle_modulation from this checkout's src/ directory, so no
installation is needed.
"""
import importlib as _importlib
import sys as _sys
from pathlib import Path as _Path

# Prefer this checkout's source, not an unrelated installed controller version.
_source_root = str(_Path(__file__).resolve().parents[2] / "src")
_sys.path.insert(0, _source_root)
_implementation = _importlib.import_module("consensus_ds.obstacle_modulation")
_sys.modules[__name__] = _implementation
