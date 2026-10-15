"""Consensus-driven dynamical systems for dual-arm handover (ICRA 2026).

NumPy only. The ROS integration lives in scripts/hardware_combined.
"""
from importlib import import_module as _import_module

__all__ = [
    "CoupledDSSynchronizer",
    "CoupledDSOrientationSynchronizer",
    "build_consensus_clock",
    "DSModulatorSphereBased",
    "DSModulatorEllipsoidBased",
]


def __getattr__(name):
    """Load exports on first use, so importing one submodule doesn't load the other."""
    if name in __all__[:3]:
        return getattr(_import_module(".synchronization", __name__), name)
    if name in __all__[3:]:
        return getattr(_import_module(".obstacle_modulation", __name__), name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
