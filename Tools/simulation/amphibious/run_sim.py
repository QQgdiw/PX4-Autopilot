#!/usr/bin/env python3
"""Unified automated simulation runner for PX4 amphibious & flip regression suites.

Manual interactive Gazebo debugging should continue to use stock:
    make px4_sitl_default gz_amphibious
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Any

SIM_ROOT = Path(__file__).resolve().parent
if str(SIM_ROOT) not in sys.path:
    sys.path.insert(0, str(SIM_ROOT))

from harness import REPO_ROOT, RUNS_DIR, RunArchive, list_configs, load_config
from scoring import CaseResult
from suites import REGISTRY, SuiteContext


def _parse_kv(items: list[str]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for item in items:
        if "=" not in item:
            raise argparse.ArgumentTypeError(f"Expected KEY=VALUE, got: {item}")
        k, v = item.split("=", 1)
        try:
            parsed: Any = int(v)
        except ValueError:
            try:
                parsed = float(v)
            except ValueError:
                parsed = v
        out[k.strip()] = parsed
    return out


def cmd_list(_args: argparse.Namespace) -> int:
    print("Available suites:")
    for name, suite in REGISTRY.items():
        print(f"  - {name:8s} (default config: {suite.default_config}) : {suite.description}")
    print("\nAvailable parameter configs (configs/*.json):")
    for cfg in list_configs():
        print(f"  - {cfg['name']:20s} [{cfg['model']}] : {cfg['description']}")
    return 0


def cmd_run(args: argparse.Namespace) -> int:
    build_dir = args.build.resolve()
    if not (build_dir / "bin/px4").exists():
        print(f"ERROR: PX4 SITL binary not found at {build_dir / 'bin/px4'}", file=sys.stderr)
        print("Build first with: make px4_sitl_default", file=sys.stderr)
        return 2

    suite_names = list(REGISTRY.keys()) if args.suite == "all" else [args.suite]
    overrides = _parse_kv(args.param or [])

    archive = RunArchive(suite_name=args.suite, runs_root=args.runs_dir.resolve(), tag=args.tag)
    all_results: list[CaseResult] = []
    used_configs: dict[str, Any] = {}

    for idx, name in enumerate(suite_names):
        suite = REGISTRY[name]
        cfg_name = args.config or suite.default_config
        cfg = load_config(cfg_name, overrides=overrides)
        used_configs[name] = cfg

        print(f"=== Running suite: {name} (config={cfg.get('name')}) ===", flush=True)
        ctx = SuiteContext(
            build_dir=build_dir,
            archive=archive,
            config=cfg,
            instance=args.instance + idx,
            cases=args.case or [],
        )
        results = suite.run(ctx)
        all_results.extend(results)
        for r in results:
            score_txt = f" score={r.score.total:.1f}" if r.score is not None else ""
            print(f"  [{'PASS' if r.passed else 'FAIL'}] {r.name} ({r.duration_s:.1f}s){score_txt}", flush=True)
            if r.error:
                print(f"         error: {r.error}", flush=True)

    summary = archive.finalize(all_results, config=used_configs)
    print(f"\nSummary written to: {summary}")
    print(f"Latest symlink    : {archive.runs_root / 'latest' / 'summary.md'}")
    if any(archive.plots_dir.glob("*.png")):
        print(f"Plots directory   : {archive.runs_root / 'latest' / 'plots'}")

    return 0 if all(r.passed for r in all_results) and all_results else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_list = sub.add_parser("list", help="List available suites and parameter configs")
    p_list.set_defaults(func=cmd_list)

    p_run = sub.add_parser("run", help="Run one suite or all suites with automatic archiving")
    p_run.add_argument("suite", choices=list(REGISTRY.keys()) + ["all"])
    p_run.add_argument("--config", help="Override parameter config name or path under configs/")
    p_run.add_argument("--param", action="append", help="Override single PX4 parameter as KEY=VALUE (repeatable)")
    p_run.add_argument("--case", action="append", help="Specific case(s) to run inside the suite (repeatable)")
    p_run.add_argument("--instance", type=int, default=4, help="Starting SITL instance id (default: 4)")
    p_run.add_argument("--tag", help="Optional suffix tag for the run archive directory")
    p_run.add_argument("--build", type=Path, default=REPO_ROOT / "build/px4_sitl_default", help="PX4 SITL build dir")
    p_run.add_argument("--runs-dir", type=Path, default=RUNS_DIR, help="Root directory for archived runs")
    p_run.set_defaults(func=cmd_run)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
