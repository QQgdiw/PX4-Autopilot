"""Native DM-FC01 regression, usable standalone or as a unified runner plugin.

Standalone: python3 Tools/simulation/amphibious/suites/dm_takeoff.py build/px4_sitl_default
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shlex
import subprocess
import time

REPO_ROOT = Path(__file__).resolve().parents[4]


def run_native(build_dir: Path, output: Path) -> tuple[bool, str | None]:
    output.mkdir(parents=True, exist_ok=True)
    log = output / "console.log"
    db = json.loads((build_dir / "compile_commands.json").read_text())
    entry = next(row for row in db if row["file"].endswith("/ControlAllocationPseudoInverse.cpp"))
    command = shlex.split(entry["command"])
    flags = [arg for arg in command[1:] if arg.startswith(("-D", "-I", "-std=")) and arg != "-DNDEBUG"]
    library = REPO_ROOT / "src/lib/control_allocation/control_allocation"
    exe = output / "dm_takeoff_test"
    build = ["c++", *flags, "-DCONFIG_MODULES_MEDIUM_HYBRID=1", "-include", "visibility.h",
             str(Path(__file__).with_name("dm_takeoff_test.cpp")), str(library / "ControlAllocation.cpp"),
             str(library / "ControlAllocationPseudoInverse.cpp"), "-o", str(exe)]
    (output / "command.json").write_text(json.dumps(build, indent=2))
    passed = False
    error = None
    with log.open("w") as stream:
        try:
            subprocess.run(build, cwd=entry["directory"], stdout=stream, stderr=stream, check=True, timeout=120)
            subprocess.run([str(exe)], stdout=stream, stderr=stream, check=True, timeout=30)
            passed = True
        except (subprocess.SubprocessError, OSError) as exc:
            error = str(exc)
    return passed, error


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--output", type=Path, default=REPO_ROOT / "Tools/simulation/amphibious/runs" / (time.strftime("%Y%m%d_%H%M%S") + "_dm_takeoff_native"))
    args = parser.parse_args()
    passed, error = run_native(args.build.resolve(), args.output.resolve())
    print((args.output / "console.log").read_text())
    print("PASS" if passed else f"FAIL: {error}")
    raise SystemExit(0 if passed else 1)
else:
    from scoring.base import CaseResult
    from .base import Suite, SuiteContext

    class DmTakeoffSuite(Suite):
        name = "dm_takeoff"
        description = "DM-FC01 原生分配器和变形起飞超时回归（离线）"

        def run(self, ctx: SuiteContext) -> list[CaseResult]:
            start = time.monotonic()
            passed, error = run_native(ctx.build_dir, ctx.archive.case_dir(self.name))
            return [CaseResult(name=self.name, passed=passed, duration_s=time.monotonic() - start, error=error)]
