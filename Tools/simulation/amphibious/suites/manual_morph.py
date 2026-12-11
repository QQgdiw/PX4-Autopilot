"""Manual morph regression: native state checks plus RC-to-Gazebo ESC outputs."""
from __future__ import annotations

import json
import re
import shlex
import subprocess
import time

from harness.artifacts import REPO_ROOT, SIM_ROOT
from harness.sitl import MAV, SITLSession
from pymavlink.dialects.v20 import common as mavlink2
from scoring.base import CaseResult
from .base import Suite, SuiteContext


class ManualMorphSuite(Suite):
    name = "manual_morph"
    description = "手动变形：地面停机、怠速、取消及空中动力保持回归"
    default_config = "manual_morph"

    def run(self, ctx: SuiteContext) -> list[CaseResult]:
        selected = ctx.cases or ["native", "rc", "joystick", "auto", "switch_guard", "landing_speed"]
        results = []
        for case in selected:
            start = time.monotonic()
            error = None
            try:
                if case == "native":
                    self.native(ctx)
                elif case in ("rc", "joystick", "auto", "switch_guard", "landing_speed"):
                    self.flight(ctx, case)
                else:
                    raise ValueError(f"Unknown manual_morph case: {case}")
            except Exception as exc:
                error = str(exc)
            results.append(CaseResult(name=f"manual_morph_{case}", passed=error is None,
                                      duration_s=time.monotonic() - start, error=error))
        return results

    @staticmethod
    def native(ctx: SuiteContext) -> None:
        out = ctx.archive.case_dir("native")
        exe = out / "motor_gate_test"
        commands = [["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(REPO_ROOT / "src"),
                     str(SIM_ROOT / "suites/motor_gate_test.cpp"), "-o", str(exe)], [str(exe)]]
        switch = out / "morph_switch_test"
        commands.extend([["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(REPO_ROOT / "src"),
                          str(SIM_ROOT / "suites/morph_switch_test.cpp"), "-o", str(switch)], [str(switch)]])
        # Run the existing hardware-angle landing/timeout test through the same entry point.
        db = json.loads((ctx.build_dir / "compile_commands.json").read_text())
        entry = next(row for row in db if row["file"].endswith("/MulticopterPositionControl.cpp"))
        flags = [x for x in shlex.split(entry["command"])[1:]
                 if x.startswith(("-D", "-I", "-std=")) and x != "-DNDEBUG"]
        landing = out / "morph_landing_test"
        commands.extend([["c++", *flags, "-DCONFIG_MODULES_MEDIUM_HYBRID=1", "-include", "visibility.h",
                          str(REPO_ROOT / "src/modules/medium_hybrid/test/MorphLandingTest.cpp"), "-o", str(landing)],
                         [str(landing)]])
        routing = out / "motor_routing_test"
        commands.extend([["c++", *flags, "-DCONFIG_MODULES_MEDIUM_HYBRID=1", "-include", "visibility.h",
                          str(SIM_ROOT / "suites/motor_routing_test.cpp"), "-o", str(routing)], [str(routing)]])
        (out / "commands.json").write_text(json.dumps(commands, indent=2))
        with (out / "console.log").open("w") as log:
            for command in commands:
                subprocess.run(command, cwd=entry["directory"], stdout=log, stderr=subprocess.STDOUT,
                               check=True, timeout=120)

    @staticmethod
    def flight(ctx: SuiteContext, case: str) -> None:
        out = ctx.archive.case_dir(case)
        env = (ctx.build_dir / "rootfs/gz_env.sh").read_text()
        worlds = (SIM_ROOT / ctx.config["worlds_dir"]).resolve()
        env += f"\nexport PX4_GZ_WORLDS={shlex.quote(str(worlds))}\n"
        env += 'export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$PX4_GZ_WORLDS"\n'
        (out / "gz_env.sh").write_text(env)
        marks = []
        stick = {"throttle": 0.0, "switch": False}
        params = dict(ctx.config["params"])
        if case == "joystick":
            params["COM_RC_IN_MODE"] = 1
        if case == "switch_guard":
            params["MORPH_RATE"] = 0.2  # Leave enough unfolding time to exercise a deliberate OFF/ON.
        if case == "landing_speed":
            # The generic SITL airframe uses MPC_LAND_SPEED for the morph cap.
            # Finish folding above the normal near-ground slowdown to distinguish
            # the extra morph limit from the FlightTask's ordinary pilot limits.
            params.update(MPC_LAND_SPEED=0.2, MPC_Z_VEL_MAX_DN=0.6,
                          MPC_LAND_ALT1=0.2, MPC_LAND_ALT2=0.1, MORPH_END_RNG=0.8)
        with SITLSession(ctx.build_dir, out, instance=ctx.instance, params=params) as s:
            gcs = mavlink2.MAVLink(s.link, srcSystem=255, srcComponent=190)

            def rc():
                if case == "joystick":
                    gcs.manual_control_send(s.target_system, 0, 0, round(500 + 500 * stick["throttle"]), 0, 0,
                                            enabled_extensions=1 << 3, aux2=1000 if stick["switch"] else -1000)
                    return
                channels = [1500, 1500, round(1500 + 500 * stick["throttle"]), 1500,
                            1500, 1500, 1500, 2000 if stick["switch"] else 1000]
                s.link.mav.rc_channels_override_send(s.target_system, 1, *channels)

            def wait(predicate, label, timeout=35):
                try:
                    s.wait(predicate, label, timeout=timeout, step_fn=rc)
                except Exception:
                    (out / "telemetry_at_failure.json").write_text(json.dumps(
                        {k: v.to_dict() for k, v in s.state.items()}, indent=2))
                    for topic in ("vehicle_status", "manual_control_setpoint", "input_rc", "failsafe_flags"):
                        listen(topic)
                    raise

            def hold(seconds):
                end = time.monotonic() + seconds
                wait(lambda: time.monotonic() >= end, "hold", seconds + 5)

            def listen(topic):
                rc()
                p = subprocess.run([str(ctx.build_dir / "bin/px4-listener"), "--instance", str(ctx.instance),
                                    topic, "-n", "1"], cwd=out, capture_output=True, text=True, timeout=3)
                if p.returncode:
                    raise RuntimeError(p.stdout + p.stderr)
                with (out / "observations.txt").open("a") as log:
                    log.write(p.stdout + "\n")
                return p.stdout

            def motors(label, stopped, idle=False):
                values = []
                for _ in range(3):
                    hold(0.2)
                    data = listen("esc_status")
                    count = re.search(r"esc_count:\s*(\d+)", data)
                    rpm = [float(x) for x in re.findall(r"esc_rpm:\s*([-+\d.eE]+)", data)][:4]
                    if not count or int(count[1]) != 4 or len(rpm) != 4:
                        raise AssertionError(f"{label}: expected 4 ESC outputs: {data}")
                    values.append(rpm)
                    assert all(x == 0 for x in rpm) if stopped else all(x > 0 for x in rpm), (label, rpm)
                    if idle:
                        # Configured SIM_GZ_EC_MIN1..4 = 100; allow small physical transients.
                        assert all(95 <= x <= 110 for x in rpm), (label, rpm)
                marks.append({"label": label, "boot_ms": s.boot_ms, "height": s.height_m, "esc": values})
                (out / "marks.json").write_text(json.dumps(marks, indent=2))

            def mode(main):
                s.send_command(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, 0)
                hold(0.5)

            def operation(action):
                return bool(re.search(rf"action:\s*{action}\b", listen("morph_operation")))

            def arms_open():
                data = listen("morph_arm_feedback")
                angles = re.search(r"angle:\s*\[([^]]+)\]", data)
                return angles and all(abs(float(x)) < 0.035 for x in angles[1].split(","))

            wait(lambda: s.boot_ms > 10000, "boot")
            mode(2 if case == "joystick" else 3)
            wait(lambda: "SYS_STATUS" in s.state and bool(
                s.state["SYS_STATUS"].onboard_control_sensors_health & MAV.MAV_SYS_STATUS_PREARM_CHECK), "prearm")
            s.send_command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            wait(lambda: s.armed, "arm")
            hold(2)
            motors("armed_off", True)
            if case == "auto":
                # Existing automatic Takeoff/Land remains usable with the manual switch OFF.
                s.send_command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), 3.0)
                wait(lambda: s.height_m > 2.7, "automatic takeoff", 35)
                wait(arms_open, "automatic unfold")
                motors("automatic_airborne", False)
                s.send_command(MAV.MAV_CMD_NAV_LAND)
                wait(lambda: not s.armed, "automatic landing/disarm", 60)
                motors("automatic_disarmed", True)
                return
            stick["throttle"] = 0.7
            hold(2)
            motors("off_high_throttle", True)
            assert s.height_m < 0.4, s.height_m
            stick["throttle"] = 0
            stick["switch"] = True
            hold(2)
            motors("on_idle", False, idle=True)
            assert operation(1), "ON must select TAKEOFF"
            assert s.height_m < 0.4, s.height_m
            stick["switch"] = False
            hold(1)
            motors("ground_cancel", True)
            if case == "joystick":
                s.send_command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0)
                wait(lambda: not s.armed, "disarm before preparation")
                stick["switch"] = True
                hold(4)
                assert operation(1), "disarmed ON preparation must survive the old three-second timeout"
                motors("disarmed_on", True)
                s.send_command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                wait(lambda: s.armed, "arm prepared")
                hold(2)
                motors("prepared_idle", False, idle=True)
            stick["switch"] = True
            hold(1)
            stick["throttle"] = 0.7
            if case == "switch_guard":
                wait(lambda: s.height_m > 0.4, "liftoff before unfolding completes", 25)
                assert not arms_open(), "guard test must run while arms are still deploying"
                stick["switch"] = False
                hold(0.3)
                stick["switch"] = True
                hold(0.3)
                assert operation(1), "airborne OFF/ON must not preempt TAKEOFF"
                stick["throttle"] = 0
                wait(arms_open, "complete deployment with inhibited switch ON", 20)
                hold(0.5)
                assert operation(0), "inhibited ON must not become a deferred LAND after deployment"
                stick["throttle"] = 0.7
            wait(lambda: s.height_m > 2.0, "manual liftoff", 25)
            stick["throttle"] = 0
            hold(3)
            stick["switch"] = False
            hold(1)
            motors("airborne_off", False)
            if case == "landing_speed":
                ManualMorphSuite.landing_speed(s, stick, wait, hold, listen, operation, arms_open, out)
                motors("landing_speed_disarmed", True)
                return
            # Position/Altitude changes must preserve rotor power.
            mode(2)
            hold(1)
            motors("altitude_airborne", False)
            mode(3)
            stick["switch"] = True
            stick["throttle"] = -0.6
            hold(1)
            assert operation(2), "airborne ON must select LAND"
            wait(lambda: s.height_m < 0.75, "manual descent", 40)
            stick["switch"] = False
            stick["throttle"] = 0
            # Wait for the debounced state, not 0.3 wall seconds: lockstep time
            # can advance more slowly while another Gazebo case is running.
            wait(lambda: operation(0), "switch OFF alone must cancel LAND", 3)
            stick["throttle"] = 0.5
            wait(lambda: s.height_m > 1.5, "switch go-around", 20)
            motors("go_around", False)
            stick["throttle"] = 0
            hold(3)
            wait(arms_open, "switch go-around unfold")
            stick["switch"] = True
            stick["throttle"] = -0.6
            wait(lambda: s.height_m < 0.75, "second manual descent", 40)
            assert operation(2), "second descent must select LAND"
            stick["throttle"] = 0.5
            wait(lambda: s.height_m > 1.5, "throttle-only go-around", 20)
            assert operation(0), "throttle-only climb must cancel LAND with switch still ON"
            motors("throttle_go_around", False)
            stick["throttle"] = 0
            stick["switch"] = False
            hold(3)
            wait(arms_open, "throttle go-around unfold")
            stick["switch"] = True
            stick["throttle"] = -0.6
            wait(lambda: not s.armed, "normal manual landing/disarm", 60)
            motors("landed_disarmed", True)
            stick["switch"] = False
            stick["throttle"] = 0
            hold(1)
            s.send_command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            wait(lambda: s.armed, "rearm off")
            hold(1)
            motors("rearmed_off", True)
            s.send_command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            wait(lambda: not s.armed, "final disarm")

    @staticmethod
    def landing_speed(s, stick, wait, hold, listen, operation, arms_open, out):
        samples = []

        def sample():
            feedback = listen("morph_arm_feedback")
            angles = [float(x) for x in re.search(r"angle:\s*\[([^]]+)\]", feedback)[1].split(",")]
            target = listen("morph_arm_setpoint")
            phase = int(re.search(r"phase:\s*(\d+)", target)[1])
            position = listen("vehicle_local_position_setpoint")
            vz = float(re.search(r"\bvz:\s*([-+\d.eE]+|nan)", position)[1])
            item = dict(boot_ms=s.boot_ms, height=s.height_m, angles=angles, phase=phase, vz=vz)
            samples.append(item)
            (out / "landing_speed.json").write_text(json.dumps(samples, indent=2))
            return item

        # Two cycles also verify that a previous completed fold cannot release
        # the cap during a new landing request after a go-around.
        for cycle in range(2):
            stick["switch"] = True
            stick["throttle"] = -1.0
            wait(lambda: operation(2), "landing request")
            hold(0.5)
            before = sample()
            assert max(before["angles"]) < 0.2, before
            assert 0.18 <= before["vz"] <= 0.201, before

            def folded_and_released():
                item = sample()
                # Ignore the angle-boundary transition between topic snapshots.
                if min(item["angles"]) < 1.05 - 0.06:
                    assert item["vz"] <= 0.201, item
                return all(abs(angle - 1.05) <= 0.035 for angle in item["angles"]) and item["vz"] > 0.45

            wait(folded_and_released, "normal descent restored after folding", 40)
            if cycle == 0:
                # Center stick must still brake; releasing the limit does not
                # turn a pilot request into an autonomous fast descent.
                stick["throttle"] = 0.0
                hold(0.5)
                centered = sample()
                assert abs(centered["vz"]) < 0.12, centered
                stick["throttle"] = 0.7
                wait(lambda: operation(0), "throttle go-around after completed fold")
                wait(lambda: s.height_m > 2.0, "go-around climb", 25)
                stick["throttle"] = 0.0
                stick["switch"] = False
                hold(2)
                wait(arms_open, "go-around unfold")
            else:
                wait(lambda: not s.armed, "landing after restored descent", 45)
