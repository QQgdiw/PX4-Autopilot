"""Base abstractions for pluggable simulation suites."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from harness.artifacts import RunArchive
from scoring.base import CaseResult


@dataclass
class SuiteContext:
    """Runtime context passed by the runner into every suite plugin."""

    build_dir: Path
    archive: RunArchive
    config: dict[str, Any]
    instance: int = 4
    cases: list[str] = field(default_factory=list)
    extra: dict[str, Any] = field(default_factory=dict)


class Suite:
    """Plugin interface for a simulation test suite.

    To add a new feature test suite:
      1. Create ``suites/<feature>.py`` subclassing ``Suite``.
      2. Register an instance in ``suites/__init__.py``.
    """

    name: str = ""
    description: str = ""
    default_config: str = "default_amphibious"

    def run(self, ctx: SuiteContext) -> list[CaseResult]:
        raise NotImplementedError
