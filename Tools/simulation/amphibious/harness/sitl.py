"""Isolated headless PX4 SITL + Gazebo session manager.

Provides parameterized multi-instance port/partition isolation, MAVLink command
helpers, parameter injection, and guaranteed process-group teardown.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from typing import Any, Callable

from pymavlink import mavutil

MAV = mavutil.mavlink


class SITLSession:
    """Context-managed PX4 SITL headless session."""

    def __init__(
        self,
        build_dir: Path,
        work_dir: Path,
        *,
        model: str = "gz_amphibious",
        world: str = "default",
        instance: int = 4,
        params: dict[str, Any] | None = None,
        extra_env: dict[str, str] | None = None,
        headless: bool = True,
    ) -> None:
        self.build_dir = build_dir.resolve()
        self.work_dir = work_dir.resolve()
        self.model = model
        self.world = world
        self.instance = instance
        self.params = dict(params or {})
        self.extra_env = dict(extra_env or {})
        self.headless = headless

        self.proc: subprocess.Popen[str] | None = None
        self.link: Any = None
        self._console_fh: Any = None

        self.armed: bool = False
        self.nav_state: int = 0
        self.boot_ms: int = 0
        self.height_m: float = 0.0
        self.state: dict[str, Any] = {}
        self.acks: dict[int, int] = {}
        self.height_trace: list[tuple[int, float]] = []

    @property
    def target_system(self) -> int:
        return self.instance + 1

    @property
    def console_log(self) -> Path:
        return self.work_dir / "console.log"

    def start(self) -> "SITLSession":
        self.work_dir.mkdir(parents=True, exist_ok=True)
        gz_env = self.build_dir / "rootfs/gz_env.sh"
        if gz_env.exists() and not (self.work_dir / "gz_env.sh").exists():
            shutil.copy(gz_env, self.work_dir / "gz_env.sh")

        (self.work_dir / "parameters.json").write_text(
            json.dumps(self.params, indent=2) + "\n", encoding="utf-8"
        )

        env = dict(
            os.environ,
            PX4_SIM_MODEL=self.model,
            PX4_GZ_WORLD=self.world,
            GZ_IP="127.0.0.1",
            GZ_DISCOVERY_MSG_PORT=str(16000 + 2 * self.instance),
            GZ_DISCOVERY_SRV_PORT=str(16001 + 2 * self.instance),
            GZ_PARTITION=f"px4_sim_{self.instance}_{os.getpid()}",
            LP_NUM_THREADS="2",
        )
        if self.headless:
            env["HEADLESS"] = "1"
        for name, value in self.params.items():
            env[f"PX4_PARAM_{name}"] = str(value)
        env.update(self.extra_env)

        self.link = mavutil.mavlink_connection(
            f"udpout:127.0.0.1:{18570 + self.instance}", source_system=255
        )
        self._console_fh = self.console_log.open("w", encoding="utf-8")
        self.proc = subprocess.Popen(
            [str(self.build_dir / "bin/px4"), "-i", str(self.instance), "-d", "-w", str(self.work_dir), str(self.build_dir / "etc")],
            cwd=self.work_dir,
            env=env,
            stdout=self._console_fh,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        return self

    def stop(self) -> None:
        if self.proc is not None:
            if self.proc.poll() is None:
                try:
                    subprocess.run(
                        [str(self.build_dir / "bin/px4-shutdown"), "--instance", str(self.instance)],
                        cwd=self.work_dir,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=6,
                    )
                except Exception:
                    pass
                try:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pass
                time.sleep(0.3)
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.proc = None

        if self.link is not None:
            try:
                self.link.close()
            except Exception:
                pass
            self.link = None

        if self._console_fh is not None:
            try:
                self._console_fh.close()
            except Exception:
                pass
            self._console_fh = None

    def __enter__(self) -> "SITLSession":
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    def poll_messages(self) -> None:
        if self.link is None:
            return
        while (msg := self.link.recv_match()) is not None:
            if msg.get_srcSystem() != self.target_system:
                continue
            mtype = msg.get_type()
            self.state[mtype] = msg
            if mtype == "COMMAND_ACK":
                self.acks[msg.command] = msg.result
            elif mtype == "HEARTBEAT":
                self.armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                self.nav_state = msg.custom_mode >> 24
            elif mtype == "LOCAL_POSITION_NED":
                self.boot_ms = msg.time_boot_ms
                self.height_m = -msg.z
                self.height_trace.append((self.boot_ms, self.height_m))

    def wait(
        self,
        predicate: Callable[[], bool],
        description: str,
        timeout: float = 60.0,
        step_fn: Callable[[], None] | None = None,
        period_s: float = 0.03,
    ) -> None:
        deadline = time.monotonic() + timeout
        next_hb = 0.0
        while time.monotonic() < deadline:
            if self.proc is None or self.proc.poll() is not None:
                raise RuntimeError(f"SITL exited early while waiting for {description}")
            now = time.monotonic()
            if now >= next_hb:
                self.link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                next_hb = now + 0.5
            if step_fn is not None:
                step_fn()
            self.poll_messages()
            if predicate():
                return
            time.sleep(period_s)
        raise TimeoutError(
            f"Timeout waiting for {description} "
            f"(boot_ms={self.boot_ms}, height={self.height_m:.2f}, armed={self.armed}, nav={self.nav_state})"
        )

    def send_command(self, command: int, *params: float) -> None:
        padded = list(params) + [0.0] * (7 - len(params))
        self.link.mav.command_long_send(self.target_system, 1, command, 0, *padded[:7])

    def set_param(self, name: str, value: Any) -> None:
        res = subprocess.run(
            [str(self.build_dir / "bin/px4-param"), "--instance", str(self.instance), "set", name, str(value)],
            cwd=self.work_dir,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode != 0:
            raise RuntimeError(f"px4-param set {name}={value} failed: {res.stderr}")

    def latest_ulog(self) -> Path | None:
        ulogs = list(self.work_dir.rglob("*.ulg"))
        if not ulogs:
            return None
        return max(ulogs, key=lambda p: p.stat().st_size)
