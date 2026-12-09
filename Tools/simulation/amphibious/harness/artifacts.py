"""Run artifact management, latest symlink, and Markdown summary generation."""

from __future__ import annotations

from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
from typing import Any

from scoring.base import CaseResult

SIM_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = SIM_ROOT.parents[2]
RUNS_DIR = SIM_ROOT / "runs"


def _git_output(*args: str) -> str:
    try:
        res = subprocess.run(
            ["git", "-C", str(REPO_ROOT), *args],
            capture_output=True,
            text=True,
            timeout=5,
            check=True,
        )
        return res.stdout.strip()
    except Exception:
        return "unknown"


class RunArchive:
    """Manages one archived simulation run under ``runs/<timestamp>_<suite>/``."""

    def __init__(self, suite_name: str, runs_root: Path = RUNS_DIR, tag: str | None = None) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = f"_{tag}" if tag else ""
        self.suite_name = suite_name
        self.runs_root = runs_root
        self.run_dir = runs_root / f"{stamp}_{suite_name}{suffix}"
        self.plots_dir = self.run_dir / "plots"
        self.cases_dir = self.run_dir / "cases"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.plots_dir.mkdir(exist_ok=True)
        self.cases_dir.mkdir(exist_ok=True)

        self.meta: dict[str, Any] = {
            "suite": suite_name,
            "timestamp": stamp,
            "git_branch": _git_output("rev-parse", "--abbrev-ref", "HEAD"),
            "git_commit": _git_output("rev-parse", "--short", "HEAD"),
            "git_dirty": bool(_git_output("status", "--porcelain")),
        }

    def case_dir(self, case_name: str) -> Path:
        path = self.cases_dir / case_name
        path.mkdir(parents=True, exist_ok=True)
        return path

    def write_config(self, config: dict[str, Any]) -> None:
        (self.run_dir / "config.json").write_text(
            json.dumps(config, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )

    def finalize(self, results: list[CaseResult], config: dict[str, Any] | None = None) -> Path:
        if config is not None:
            self.write_config(config)

        payload = {
            "meta": self.meta,
            "passed": all(r.passed for r in results) and len(results) > 0,
            "cases": [r.to_dict() for r in results],
        }
        (self.run_dir / "results.json").write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )

        summary_path = self.run_dir / "summary.md"
        summary_path.write_text(self._render_markdown(results), encoding="utf-8")
        self._update_latest_symlink()
        return summary_path

    def _update_latest_symlink(self) -> None:
        latest = self.runs_root / "latest"
        tmp = self.runs_root / f".latest_{os.getpid()}"
        if tmp.exists() or tmp.is_symlink():
            tmp.unlink()
        tmp.symlink_to(self.run_dir.name)
        tmp.replace(latest)

    def _render_markdown(self, results: list[CaseResult]) -> str:
        passed_cnt = sum(1 for r in results if r.passed)
        lines = [
            f"# Simulation Run Summary: `{self.suite_name}`",
            "",
            f"- **Time**: `{self.meta['timestamp']}`",
            f"- **Branch / Commit**: `{self.meta['git_branch']}` @ `{self.meta['git_commit']}`"
            + (" (dirty)" if self.meta["git_dirty"] else ""),
            f"- **Result**: **{passed_cnt}/{len(results)} PASS**",
            "",
            "| Case | Status | Score | Duration (s) | Notes |",
            "| :--- | :---: | :---: | :---: | :--- |",
        ]
        for r in results:
            status = "PASS" if r.passed else "FAIL"
            score_str = f"{r.score.total:.1f}" if r.score is not None else "-"
            note = r.error or ", ".join(f"{k}={v}" for k, v in list(r.metrics.items())[:4])
            lines.append(f"| `{r.name}` | **{status}** | {score_str} | {r.duration_s:.1f} | {note} |")

        plot_files = sorted(self.plots_dir.glob("*.png"))
        if plot_files:
            lines.extend(["", "## Plots", ""])
            for img in plot_files:
                rel = img.relative_to(self.run_dir).as_posix()
                lines.append(f"### {img.stem}")
                lines.append(f"![{img.stem}]({rel})")
                lines.append("")

        return "\n".join(lines) + "\n"
