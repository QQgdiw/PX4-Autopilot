"""Registry of available simulation suites."""

from __future__ import annotations

from .base import Suite, SuiteContext
from .unit import UnitSuite
from .dm_takeoff import DmTakeoffSuite
from .manual_morph import ManualMorphSuite

REGISTRY: dict[str, Suite] = {
    s.name: s for s in (
        UnitSuite(),
        DmTakeoffSuite(),
        ManualMorphSuite(),
    )
}

__all__ = ["REGISTRY", "Suite", "SuiteContext"]
