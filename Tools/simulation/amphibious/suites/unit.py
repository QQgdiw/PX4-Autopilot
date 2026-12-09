"""Offline unit/geometry suite (fast host checks without Gazebo)."""

from __future__ import annotations

import subprocess
import sys
import time

from harness.artifacts import SIM_ROOT
from scoring.base import CaseResult, ScoreBreakdown
from .base import Suite, SuiteContext


class UnitSuite(Suite):
    name = "unit"
    description = "离线单测：MorphSequence 状态机 C++ 回归 + 几何干涉检查"
    default_config = "default_amphibious"

    def run(self, ctx: SuiteContext) -> list[CaseResult]:
        results: list[CaseResult] = []
        selected = set(ctx.cases) if ctx.cases else {"sequence_test"}

        if "sequence_test" in selected:
            t0 = time.monotonic()
            out_dir = ctx.archive.case_dir("sequence_test")
            log_file = out_dir / "console.log"
            try:
                proc = subprocess.run(
                    [sys.executable, str(SIM_ROOT / "run_sequence_test.py"), str(ctx.build_dir)],
                    capture_output=True,
                    text=True,
                    timeout=120,
                )
                log_file.write_text(proc.stdout + proc.stderr, encoding="utf-8")
                passed = proc.returncode == 0
                error = None if passed else f"exit code {proc.returncode}"
                pass_lines = sum(1 for ln in proc.stdout.splitlines() if ln.strip().startswith("PASS"))
                results.append(CaseResult(
                    name="sequence_test",
                    passed=passed,
                    duration_s=round(time.monotonic() - t0, 2),
                    score=ScoreBreakdown(total=100.0 if passed else 0.0, metrics={"checks_passed": pass_lines}),
                    metrics={"checks_passed": pass_lines},
                    error=error,
                ))
            except Exception as exc:
                results.append(CaseResult(
                    name="sequence_test",
                    passed=False,
                    duration_s=round(time.monotonic() - t0, 2),
                    score=ScoreBreakdown(total=0.0),
                    error=str(exc),
                ))

        if "geometry" in selected and (SIM_ROOT / "check_geometry.py").exists():
            t0 = time.monotonic()
            out_dir = ctx.archive.case_dir("geometry")
            log_file = out_dir / "console.log"
            try:
                proc = subprocess.run(
                    [sys.executable, str(SIM_ROOT / "check_geometry.py")],
                    cwd=SIM_ROOT,
                    capture_output=True,
                    text=True,
                    timeout=60,
                )
                log_file.write_text(proc.stdout + proc.stderr, encoding="utf-8")
                passed = proc.returncode == 0
                results.append(CaseResult(
                    name="geometry",
                    passed=passed,
                    duration_s=round(time.monotonic() - t0, 2),
                    score=ScoreBreakdown(total=100.0 if passed else 0.0),
                    error=None if passed else f"exit code {proc.returncode}",
                ))
            except Exception as exc:
                results.append(CaseResult(
                    name="geometry",
                    passed=False,
                    duration_s=round(time.monotonic() - t0, 2),
                    score=ScoreBreakdown(total=0.0),
                    error=str(exc),
                ))

        return results
