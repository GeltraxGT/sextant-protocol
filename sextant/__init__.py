"""Sextant Protocol: localisation without GPS (simulation / research toy).

Position fixing from bearings to landmarks, dead reckoning between
fixes, and honest error ellipses.  See CONTRACT.md / SPEC.md.
"""

from .core import (
    CHI2_95_2DOF,
    ELLIPSE_SCALE_95,
    DeadReckoner,
    Fix,
    Landmark,
    Sight,
    fix,
    take_sights,
    true_bearing_deg,
)
from .sim import POLICIES, SCENARIOS, run_benchmark

__all__ = [
    "CHI2_95_2DOF",
    "ELLIPSE_SCALE_95",
    "DeadReckoner",
    "Fix",
    "Landmark",
    "Sight",
    "fix",
    "take_sights",
    "true_bearing_deg",
    "POLICIES",
    "SCENARIOS",
    "run_benchmark",
]
