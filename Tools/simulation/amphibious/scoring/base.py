"""Common scoring and result data structures shared across regression suites."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any


@dataclass
class ScoreBreakdown:
    """Quantified evaluation score (0..100) with per-term penalties/metrics."""

    total: float
    components: dict[str, float] = field(default_factory=dict)
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CaseResult:
    """Standardized outcome of a single test case inside a suite."""

    name: str
    passed: bool
    duration_s: float
    score: ScoreBreakdown | None = None
    metrics: dict[str, Any] = field(default_factory=dict)
    plots: list[str] = field(default_factory=list)
    error: str | None = None

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        if self.score is not None:
            data["score"] = self.score.to_dict()
        return data
