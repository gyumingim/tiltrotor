"""Tiltrotor conceptual-design tool.

Wraps AeroSandbox (geometry + VLM/AeroBuildup + AVL/XFOIL) into a small,
task-focused API for tiltrotor sizing and a Streamlit dashboard.
"""
from .config import (
    AIRFOIL_CANDIDATES,
    Bounds,
    DesignInputs,
    DesignVars,
    Mission,
    ObjectiveWeights,
    TiltConfig,
)

__all__ = [
    "AIRFOIL_CANDIDATES",
    "Bounds",
    "DesignInputs",
    "DesignVars",
    "Mission",
    "ObjectiveWeights",
    "TiltConfig",
]
