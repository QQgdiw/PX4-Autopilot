# Current Task: Remote Maintenance

当前任务清单见文件末尾2026-11-01条目。下面的FRD及先前任务记录保留为历史证据。

## 2026-10-29 FRD external-vision AUTO_LAND heading

- [x] Confirm reported source chain persists at a672224f4e: FRD EV yaw clears
      absolute yaw_align, Auto yaw qualification rejects it, land caches NaN.
- [x] Confirm heading reset adjusts _yaw_sp_prev only, not _land_heading.
- [x] Authorized independent local-heading validity, versioned VehicleLocalPosition,
      matched px4_msgs release and companion migration; no implicit old compatibility.
- [x] Failing reproduction (NaN vs 0.7 rad) captured before production changes.
- [x] Implement estimator-owned local qualification, selector-consistent forwarding,
      land capture/reset/loss/recovery and non-EKF producer compatibility.
- [x] Versioned message/archive/conversion and paired px4_msgs r2 commit prepared.
- [x] 148 unit/functional CTest suites, message contract tests, AStyle,
      git diff --check and zeroone_x6_hybrid build passed.
- [ ] Full make tests: blocked by existing HX8 Linux equal errno warning;
      do not describe the 148 separate suites as a full make tests pass.
- [x] Published firmware 2f04e0cf2a and px4_msgs r2 / 3b569db; remote refs
      and unchanged old r1 verified. Release document records exact artifacts.
- [ ] Companion ROS build and actual DDS/optional translation-node validation.
- [ ] Hardware validation with companion logs; no PID changes inferred.

## 2026-10-26 Quad idle beacon and landing gear policy

- [x] Read rules and audit current sequence, arming, command lifecycle and DShot paths.
- [x] Add gated Quad-only beep timer without interrupting DShot stop frames.
- [x] Sample pilot intention at accepted transition; manual retracts before arming,
      auto keeps airborne retraction; mode changes do not trigger gear action.
- [x] Preserve policy across fault clear; reject stale land evidence as airborne evidence.
- [x] Ten final targeted CTest suites passed, including automatic Quad takeoff-wait eligibility.
- [x] AStyle, git diff --check, hybrid build and firmware artifact verification completed.
- [x] User reported testing passed on 2026-10-28; individual test steps were not supplied.
- [x] User authorized commit and remote push on 2026-10-28.

## 2026-10-18 M2006 configurable IDs assessment

- [x] Inspect parameter limits, initialization validation, RX mapping and TX slots.
- [x] User authorized implementation; parameter bounds, validation and TX mapping updated.
- [x] Four targeted CTest suites passed (protocol, adapter, speed controller, drive gate).
- [x] make zeroone_x6_hybrid and git diff --check passed.
- [x] User reported hardware verification passed on 2026-10-21; detailed test
      procedure was not supplied.

## 2026-10-17 Motor test numbering

- [x] Inspect 1017 parameter export, allocator geometry, Hybrid copying and test routing.
- [x] Closed: user confirmed coordinate misunderstanding; no remapping required.

## 2026-10-17 Hybrid motor scheduling and Bluejay compatibility

- [x] Read development rules, inspect current branch and locate the actual
      `zeroone_hybird_1016_vaild1.params` file under `/mnt/e/PX4`.
- [x] Trace allocation -> Hybrid 20 ms polling -> motor callback -> DShot trigger;
      distinguish the DShot wire bit rate from frame repetition rate.
- [x] Implement motor callbacks plus 4 ms watchdog, retain 20 ms mechanism
      management, and preserve source command/sample timestamps.
- [x] Give DShot a 4 ms fallback and 100 ms motor-source timeout; restore
      global/per-motor 3D semantics without physical-channel special cases.
- [x] Complete 10 focused CTest targets, affected-file AStyle, `git diff --check`
      and `make zeroone_x6_hybrid`; retain hardware acceptance separately.
- [ ] Powered propeller-free acceptance: four-channel frame timing, Bluejay
      cold boot, QGC test, transitions, fault, stale producer and kill.

## 2026-09-02 landing gear and transformation actuator redesign

- [x] Confirm the requested base branch and commit.
- [x] Create a dedicated worktree and feature branch.
- [x] Locate the existing HX8 protocol, driver, hybrid state machine, and arming
      checks.
- [x] Read the local HX-65HM protocol PDF, user manual, register workbook, and
      SDK examples from `/mnt/e/PX4/HX-65HM`.
- [x] Compare FashionStar's public multi-turn protocol with the implemented HX8
      command subset.
- [x] Build the untouched `zeroone_x6_hybrid` baseline and record evidence.
- [x] Obtain owner approval for the bus architecture, explicit readiness model,
      manual-mode interlocks, and unresolved hardware parameters.
- [x] Write host tests for both wire protocols, mixed-protocol bus arbitration,
      dual-servo agreement, landing-gear sequencing, and arming gates.
- [x] Implement the approved UART bus driver and coordinator logic.
- [x] Run focused tests and `make zeroone_x6_hybrid` serially; report hardware
      acceptance separately.
- [x] Replace the fixed/guard-only HX8 baud setting with the shared `HX_BAUD`
      parameter, default 1 Mbps, and apply it to the UART termios setup.
- [x] Verify generated metadata, Hx8 tests (4/4), Hx65 tests (3/3), and the
      final `zeroone_x6_hybrid` firmware build after the baud-rate change.
- [x] Write the concise Simplified Chinese shared-bus commissioning guide with
      executable command templates and explicit measured-value placeholders.
- [x] Remove the remaining HX8 parameter-36 baud-code comparison, add a
      regression assertion that boot verification never reads it, pass Hx8
      tests 4/4, and rebuild `zeroone_x6_hybrid`.
- [x] Keep the last verified HX-65HM online/healthy state during retryable
      first-response timeouts; declare offline only after all retries fail,
      pass Hx65 tests 3/3, and rebuild `zeroone_x6_hybrid`.
- [x] Add a 5 ms shared-bus quiet interval across HX8/HX-65HM protocol
      switches, pass all Hx tests 7/7, and rebuild `zeroone_x6_hybrid`.
- [x] Add thread-safe left/right HX-65HM timeout and retry diagnostics to the
      driver CLI, pass all Hx tests 7/7, and rebuild the target firmware.
- [x] Keep an HX-65HM transaction active after malformed/unrelated RX frames,
      resynchronize the stream parser, pass all Hx tests 7/7, and rebuild the
      target firmware.
- [x] Add a bounded first-error HX-65HM RX byte snapshot with parser result,
      expected ID, and request kind to the driver CLI; rebuild and retest.
- [x] Decode the captured `ff ff ff ff` failure, make the H65 stream parser
      retain the last two bytes of repeated header preambles, add the captured
      Ping vector as a regression test, and rebuild the target firmware.
- [x] Decode the subsequent `ff ff 02 ff` capture, isolate the complete
      HX-65HM boot handshake from all HX8 traffic, pass all Hx tests 7/7, and
      rebuild `zeroone_x6_hybrid`.
- [x] Add a bounded 512-byte frozen HX-65HM boot transaction trace containing
      TX, RX, relative timestamps, parser results, and timeout events; expose it
      only through `hx8_uart_servo trace`, pass Hx tests 7/7, and rebuild.
- [ ] Configure all three servos individually to the selected `HX_BAUD`, assign
      HX-65HM IDs 1/2, then connect the shared bus with HX8 ID 0.
- [x] Restore valid replies from HX-65HM ID 1/2 after upper-computer setup;
      both servos now verify healthy at their Quad endpoints.
- [ ] Flash the retry-semantics firmware, clear the previously latched fault
      while fully disarmed, and confirm no new fault while timeout counters are
      observed for at least 60 seconds.
- [ ] Flash the shared-bus-spacing firmware and repeat the 60-second counter
      delta test; do not accept flight readiness unless timeout growth is
      eliminated or its remaining physical cause is identified.
- [ ] Use the per-side CLI counters to determine whether recovered monitor
      timeouts follow one actuator/wiring branch or affect both sides evenly.
- [ ] Flash the RX-resynchronization firmware and verify that left ID 1 boots
      reliably despite any counted stale or malformed frames.
- [ ] Capture and decode the first failing left-ID-1 Ping RX bytes on hardware;
      use the evidence to distinguish corruption, wrong-ID data, or other-
      protocol residue before making further timing changes.
- [ ] Flash the repeated-header parser firmware and confirm both H65 devices
      boot and remain reachable for a 60-second counter-delta test.
- [ ] Flash the HX-65HM-exclusive-boot firmware. If its first boot trace still
      fails, record the trace: it then occurred before any HX8 request and
      requires UART/electrical timing capture rather than more protocol
      interleaving changes.
- [x] Flash the boot-trace diagnostic firmware after a full power cycle and
      decode the complete trace: both first Ping responses were corrupt at the
      raw UART-read boundary, while both retries and all configuration reads
      succeeded.
- [ ] Capture flight-controller TX, RX, and the one-wire bus with a logic
      analyzer around a failed HX-65HM response to distinguish converter
      turnaround/bus contention from UART framing or signal-integrity faults.
- [x] Remove per-device HX-65HM Ping from multidrop boot verification and start
      directly with targeted identity-register reads; add a regression test
      proving the controller never emits Ping during boot.
- [x] Extend the bounded trace to discard successful Monitor transactions and
      freeze the first failed steady-state Monitor Read separately; do not
      assume its cause is the now-confirmed boot-Ping response collision.
- [x] Flash the no-Ping/Monitor-trace firmware, confirm zero startup contention,
      then return the first outcome-4 `hx8_uart_servo trace` capture.
- [x] Confirm no-Ping boot verification on hardware and capture an outcome-4
      Monitor failure: the exact request was transmitted, no RX bytes arrived,
      and every counted timeout remained within the retry budget.
- [x] Add a bounded circular pre-trigger trace covering both HX8 and HX-65HM TX
      and RX, then freeze on the first H65 Monitor timeout to verify whether a
      specific preceding HX8 frame or protocol-switch interval causes the miss.
- [ ] Flash the cross-protocol pre-trigger firmware and return the complete
      outcome-4 trace so the preceding HX8 frame and exact switch gap can be
      correlated with the H65 no-response transaction.
- [x] Correlate the first failure: 34.660 ms after HX8 RX succeeded, whereas
      9.629 ms after HX8 RX produced zero response, bounding the H65 parser
      recovery requirement between roughly 10 and 35 ms.
- [x] Enforce a fixed asymmetric 40 ms HX8-to-H65 guard and split
      long trace hex across bounded console lines, then rebuild the target.
- [ ] Flash the 40 ms recovery firmware and compare per-side timeout/retry
      counters before and after at least 60 seconds; accept only zero growth,
      otherwise return the complete outcome-4 trace.
- [x] Audit the reported second manual transition block and confirm it was
      caused by manual mode retaining automatic gear-position stages.
- [x] Implement the owner-approved manual sequence: no gear-angle stages,
      retain HX8 health and landing/disarm gates, and allow concurrent motion.
- [x] Pass Hybrid sequence/Commander tests, functional hybrid arming check,
      all seven Hx tests, `git diff --check`, and `make zeroone_x6_hybrid`.
- [ ] Hardware-test both manual shape directions with gear at non-endpoint
      angles, then inject HX8 communication/protection failure and confirm
      Ready/arming remains blocked.
- [x] Center the manual gear control and cold-start both FC and servo: HX8 is
      healthy with sequence zero, and either first gear move triggers `0x40`.
- [x] Fix HX8 `0x0e` multi-turn interval packing from 16-bit to the documented
      32-bit field, update controller tests, pass all seven HX tests, and build
      `zeroone_x6_hybrid`.
- [ ] Flash the corrected `0x0e` firmware and repeat both-direction landing-gear
      motion while checking that `protection_flags` remains zero.
- [ ] Record all seven physical endpoints, set nonzero motion power and
      tolerances, reboot, and pass `hx8_uart_servo config check`.
- [ ] Perform no-propeller automatic/manual sequence, induced feedback loss,
      skew, protection, power-cycle, and load acceptance tests.

- [x] Create an isolated worktree from `origin/testc1_v1.16.1`.
- [x] Verify branch, base commit, and clean initial worktree state.
- [x] Build `zeroone_x6_hybrid` and capture the result.
- [x] Confirm the build completed without a reproducible compile or link failure.
- [x] Identify the exact known-good firmware revision from the shared checkout artifact.
- [x] Compare USB/NuttX board configuration and startup behavior against `d86bdd6a4a`.
- [x] Flash the no-M2006 diagnostic firmware and observe whether main-firmware USB enumerates.
- [x] Flash Stage A (stop before UAVCAN `SystemClock`) and record USB enumeration.
- [x] Flash Stage B (initialize `SystemClock` only) and record USB enumeration.
- [x] Flash Stage C (run `_can.init(1000000)` only) and record USB enumeration.
- [x] Flash Stage D (configure CAN feedback filters only) and record USB enumeration.
- [x] Flash Stage E (full initialization with an empty scheduled `Run()`) and record USB enumeration.
- [x] Flash Stage F (full `Run()` with CAN transmit disabled) and record USB enumeration.
- [x] Flash Stage G (full `Run()` with exactly one CAN transmit attempt) and record USB enumeration.
- [x] Flash Stage H (one message-RAM fill, return before `TXBAR`) and record USB enumeration.
- [x] Flash Stage I (one `TXBAR` request with FDCAN interrupt lines disabled) and record USB enumeration.
- [x] Flash Stage J (one TX request with only bus-off interrupt disabled) and record USB enumeration.
- [x] Determine whether USB CDC is absent from the binary, fails during initialization, or is blocked after startup.
- [x] Confirm a single root-cause hypothesis before proposing a source fix.
- [x] Design the production fix for startup without CAN peers and runtime bus-off.
- [x] Repair the Commander unit-test/uORB generated-header dependency gate and
      validate it from clean test and normal firmware build directories.
- [x] Implement and independently verify M2006's feedback-aware transmit policy.
- [x] Correct the Task 2 host-test registration: the default SITL test board does
      not configure the UAVCAN CMake subtree, so its mandatory RED/GREEN command
      now compiles and runs the pure cleanup policy test.
- [x] Integrate and independently review STM32H7 bus-off pending-mailbox cleanup.
- [x] Integrate and independently review M2006 CAN maintenance and feedback-aware TX.
- [x] Implement the approved production fix with test-first verification and final
      clean focused tests/firmware build.
- [x] Perform the remaining target-hardware USB/CAN acceptance checks with C610
      nodes powered and during live disconnect/reconnect.
- [x] Verify USB-only startup with both C610 nodes unpowered after the filter
      configuration fix.
- [x] Isolate and fix post-init STM32H7 FDCAN filter configuration failure.
- [x] Confirm target topology: PMU DroneCAN on CAN1 and C610/M2006 on CAN2.
- [x] Verify CAN2 board routing and identify the existing H7 multi-instance
      mapping and global ownership blockers.
- [x] Obtain approval for the CAN2 isolation design.
- [x] Obtain approval for the written CAN2 isolation specification.
- [x] Review and execute the test-first CAN2 isolation implementation plan.
- [x] Define and host-test the physical-to-logical CAN interface mapping.
- [x] Implement and host-test atomic ownership per physical CAN bus.
- [x] Write focused failing tests for per-physical-bus ownership and local
      physical-to-logical FDCAN interface mapping.
- [x] Close Task 3 review findings: provide a real NuttX completion barrier for
      global FDCAN/IRQ initialization and shut down per-bus interrupt sources
      before detaching a destroyed driver instance.
- [x] Implement CAN1 DroneCAN and CAN2 M2006 isolation without reintroducing
      runtime FDCAN filter configuration.
- [x] Update stale M2006 Kconfig help from CAN1/DroneCAN mutual exclusion to the
      fixed CAN2 topology during final review cleanup.
- [x] Build `zeroone_x6_hybrid` and record the separated-bus firmware checksum.
- [x] Perform PMU/C610/USB target acceptance on the separated CAN buses.
- [ ] Diagnose why the target boot did not leave the DroneCAN application
      running; capture the direct `uavcan start` error before changing code.
- [x] Run a clean DroneCAN-only power-cycle test with `M2K_EN=0` and
      `UAVCAN_ENABLE=0` at boot, then set UAVCAN_ENABLE=3 and start manually.
- [x] Flash the staged DroneCAN startup diagnostic and locate the exact boundary
      at which `uavcan start` exits or the node instance disappears.
- [x] Confirm the DroneCAN startup root cause and approve the pre-init logical
      interface topology design.
- [x] Add a failing host regression test for the driver's pre-init interface
      count, then implement the approved constructor contract.
- [x] Write and self-review the implementation plan for the approved fix.
- [x] Remove temporary diagnostics, run final focused host tests, and build the
      named production firmware artifact.
- [x] Flash `zeroone_x6_hybrid_dronecan_topology_fix.px4` and validate
      DroneCAN/PMU alone after a full power cycle.
- [x] Confirm CAN1 error counters are not increasing before enabling
      simultaneous M2006 traffic.
- [x] Re-enable M2006 and validate simultaneous CAN1 DroneCAN, CAN2 M2006, and
      stable USB/QGC connectivity.
- [x] Confirm the simultaneous CAN2 hardware-error count remains static.
- [x] Perform the disarmed C610 disconnect/reconnect recovery check.
- [x] Complete fresh final tests/build and whole-change independent review.
- [x] Isolate the PMU comparison: PMU A fails on both controllers; PMU B
      publishes on both, so PMU A is faulty/misconfigured and controller A
      DroneCAN is healthy.
- [x] Read and record the numeric HX8 manufacturer-default protection values.
- [x] Confirm commissioning overrides: response=1, stall protection=1, and
      minimum voltage=9000 mV instead of incompatible factory values.
- [x] Decide whether to retain the 20 W factory internal power limit and lower
      runtime motion power to <=20 W, or commission a higher internal limit for
      the previously requested 36 W motion.
- [x] Fix register 41 expected configuration units from raw ADC to degrees C
      while retaining raw-ADC conversion for live status telemetry.
- [x] Fix HX8 backend validation so it does not require fake PWM endpoint
      parameters, and make absent-driver `config check` return failure.
- [ ] Flash the new firmware, set the reviewed HX8 parameter profile, fully
      power-cycle, confirm the automatically started driver, then run the
      intentional disarmed `config write`.
- [ ] After configuration write, verify readback/status and bench-test
      provisional 90/180 degree endpoint motion plus induced stall release.
- [ ] Push commit `ece4655271` only after explicit owner request or completed
      hardware acceptance.
- [ ] Flash the bounded HX8 TX diagnostic build and record `hx8_uart_servo
      status` after a full power cycle to distinguish serial write failure from
      an incorrect physical observation point.
- [ ] Flash the HX8 serial-work-queue FD fix, then record the new TX counters
      and first UART response before any further protocol or board-mapping work.
- [ ] Flash the echoed-parameter-response parser fix and confirm all 11 boot
      configuration reads complete before testing persistent writes.
- [ ] Flash the temperature Celsius-to-ADC encoding fix and confirm
      `config_verified`, `healthy`, and `config check` all pass.
- [x] Replace the invalid `RC_MAP_TRANS_SW` channel-to-AUX reinterpretation with
      the canonical `manual_control_switches.transition_switch` input.
- [x] Stop periodic stable-state HX8 timed-move/HOLD retransmission and cover
      the motion-enable edge behavior with a focused unit test.
- [x] Run the HX8, transformation-state-machine, and ManualControl tests and
      build `zeroone_x6_hybrid`.
- [ ] Flash the RC/HX8 fix and verify Channel 7 changes
      `manual_control_switches.transition_switch`, starts both transformation
      directions, and no longer reports `HX8 actuator command rejected` while
      remaining armed at a stable endpoint.
- [x] Reproduce the HX8 fault with a stable Quad HOLD and correlate
      `command_result=2` with the servo's `status_flags=1` executing state.
- [x] Treat HX8 command response code 1 as accepted/executing and retain
      response codes 2+ as rejection/error; add controller regression coverage.
- [ ] Flash the response-code fix and verify Quad HOLD, Rover MOVE, and arm
      preflight on hardware after a full power cycle.
- [x] Confirm on hardware that response code 1 is accepted for the secondary
      RELEASE after a Rover fault.
- [ ] Temporarily set `HX8_ANG_ROV=179`, reboot, and test the Rover MOVE to
      determine whether exact +180 degrees is a strict vendor command boundary.
- [ ] If 179 degrees is also rejected, capture the first TimedMove request and
      response (`12 4c 0b ...` / `05 1c 0b ...`) before RELEASE overwrites the
      aggregate command result.
- [ ] Flash the diagnostic artifact and capture `local motion accept` or
      `local motion reject`/`local sequence reject` for the first Rover request.
- [ ] Flash the corrected sequence/result diagnostic and capture `motion queued`
      or `controller motion reject`, plus `HX8 motion unhealthy` if fault 11 occurs.

## 2026-08-25 multicopter idle-output investigation

- [x] Audit the MC setpoint and final actuator-output path after the reported
      loss of quadrotor idle.
- [x] Build the corrected cached-status spool-up fix; artifact SHA-256 is
      `c97433197a51f651bc778b8447600c071fa4feb795991366814a1857fa3fc471`.
- [ ] Flash the current spool-up fix and capture `actuator_motors_mc`, final
      `actuator_motors`, `actuator_outputs`, `actuator_armed`, and `dshot
      status` at 0.5 s, 1 s, and 2 s after arming.
- [ ] Distinguish intentional `COM_SPOOLUP_TIME` zero-thrust from a missing
      DShot/PWM idle output before changing safety-critical output code.

## 2026-08-20 audit and implementation

- [x] Audit `testv3`/`change_v1.16.1` history and compare commit `325a9d07ba`.
- [x] Obtain approval for the proposed HX8 transformation/arming safety policy.
- [x] Selectively port Rover auto-disarm and ManualControl gesture fixes;
      do not cherry-pick `325a9d07ba` wholesale.
- [x] Implement disarmed transition MOVE gating while retaining lockdown/failsafe
      blocking and stable HOLD restrictions.
- [x] Prevent the RC re-arm grace period from bypassing fresh HX8 endpoint checks.
- [x] Add airborne-Quad degradation and Rover runtime endpoint fault gating,
      then add focused tests and build `zeroone_x6_hybrid`.

## 2026-08-20 M2006 gate diagnosis

- [x] Add one-shot `m2006_can` gate-fault diagnostics. The warning reports newly
      latched fault bits, armed/driving/inhibit state, feedback online state,
      command freshness/finiteness, controller configuration validity, CAN error
      count delta, TX failures, command age, and actuator controls without changing
      the safety gate behavior.
- [ ] Flash the diagnostic firmware and capture the first warning after Rover arm.
- [x] Change disarmed M2006 fault recovery to ignore normal invalid/NaN wheel
      commands while retaining strict command checks for armed Rover driving.
- [x] Flash the recovery-fix firmware and confirm `fault_flags` clears after
      disarm without a full reboot; cumulative `hw errors` behavior matches
      expectation.

## 2026-08-21 M2006 no-motion software audit

## 2026-08-21 M2006 speed-domain correction and startup preflight

- [x] Confirm hardware speed semantics: C610 feedback is rotor RPM before the
      36:1 gearbox; total mechanical reduction is 144:1 and wheel diameter is
      345 mm.
- [x] Change `M2K_MAX_RPM` and `M2K_RPM_SLEW` to rotor RPM units with defaults
      of 18000 and update the status-message comments, airframe defaults, and
      commissioning documentation.
- [ ] Run focused M2006 speed-controller tests and `make zeroone_x6_hybrid`.
- [ ] Flash and verify target `target_rpm`/`measured_rpm` semantics and loaded
      wheel-speed calibration.
- [ ] Reproduce an actual startup arming failure and capture the correctly
      named `hybrid_vehicle_status` plus health topics before changing startup
      fault policy.

- [x] Verify the live Rover chain reaches both C610 command slots: final motor
      outputs, target RPM, closed-loop current, and feedback all agree.
- [x] Audit the C610 frame encoder and STM32H7 FDCAN standard-frame path; no
      ID, byte-order, CAN-instance, or competing-sender defect was found.
- [x] Run the focused `unit-C610Protocol` regression suite (4/4 passed).
- [ ] Obtain approval for a bounded raw-current commissioning diagnostic only if
      the owner wants to distinguish the C610/motor power stage from the normal
      speed loop without a CAN analyzer.
- [ ] Measure C610 input voltage/current during a bounded raw-current test and
      capture the actual transmitted 0x200 payload before changing control code.
- [x] Add `m2006_can status` diagnostics for the most recent C610 TX ID, DLC,
      payload, and low-level send result without changing control behavior.
- [ ] Flash the TX-diagnostic firmware and capture the payload at the tested
      near-5000-current operating point.
- [x] Verify on hardware that the TX payload tracks the commanded current and
      remains error-free on CAN2.
- [ ] Capture `m2006_motor_status` beside a high-current TX sample, including
      RPM, torque_current, encoder, and both motor online flags.
- [x] Reach and verify the 5000/5000 TX command on hardware.
- [x] Capture a bounded oscilloscope/CAN comparison showing that the bus-side
      `0x200` current slots track PX4 and both C610 feedback current fields rise
      while RPM remains zero; input power increases by about 10.76 W.
- [ ] With the system disarmed, rotate each physical M2006 separately and map
      it to exactly one changing `0x201`/`0x202` encoder and RPM stream; verify
      each motor's phase and feedback cables terminate at the same C610.
- [ ] At a bounded 500--1000 command, use isolated/differential probing to
      determine whether each C610 produces valid three-phase PWM/commutation.
- [ ] If cable pairing and phase PWM are both valid, add an armed-driving,
      watchdog-limited one-motor-at-a-time raw-current commissioning command
      only after owner approval, to isolate left and right without the speed
      loop.
- [ ] Repeat at a lower sustained current (suggest 1500--2000) and determine
      whether the right feedback timeout/beep is current-dependent.
- [ ] If the timeout repeats, add one-shot per-motor feedback-age diagnostics
      to the gate warning before changing timeout policy.
- [ ] Run clean repeated Rover arm trials and capture the complete first CAN
      diagnostic warning before moving to oscilloscope analysis.
- [x] Identify arm-edge ordering: the first fault is `DriveFaultCommand` with a
      fresh but non-finite final wheel sample, before `DriveFaultCan`.
- [x] Add armed-command qualification: do not latch a command fault before the
      first fresh finite Rover sample; retain strict faulting after qualification.
- [ ] Flash the command-qualification firmware and repeat the neutral Rover arm
      test to determine whether the remaining first fault is CAN-only.
- [x] Hardware result after command qualification: neutral Rover arm produces
      only `fault_flags=0x04`, with `current_command=0` and both feedback streams
      online; the remaining fault is isolated to the CAN layer.
- [ ] Capture CAN2 physical-layer waveform and ACK/error behavior at the first
      100 ms after Rover arm.
- [x] Add a first-error STM32H7 FDCAN register snapshot for CEL protocol errors
      and Bus-Off, exposed by `m2006_can status` without changing gate behavior.
- [ ] Flash the register-snapshot artifact and capture the first snapshot after
      a clean disarm baseline followed by one neutral Rover arm.
- [x] Extend H7 diagnostics to split aggregate errors into internal, RX queue
      overflow, CEL, Bus-Off, TX timeout, RX FIFO lost, and voluntary aborts;
      print an explicit `first snapshot=none` when no snapshot trigger occurred.
- [ ] Flash diagnostic v2 and compare the source counters before and after one
      neutral Rover arm, with special attention to `rx_overflow`.
- [x] Confirm diagnostic v2: the entire arm-edge error increment was software
      RX queue overflow (`9 -> 73`), with CEL/Bus-Off/TX-timeout/RX-FIFO-loss all
      zero and both motors online.
- [ ] Flash the 128-entry M2006 RX queue build and repeat clean neutral Rover arm
      trials; verify `rx_overflow` and `fault_flags` remain zero.
- [x] Add an HX8 first-protection snapshot: preserve the first observed raw
      status/protection bits, command sequence, position, voltage, current,
      power, temperature and command result for the driver lifetime.
- [ ] Flash the HX8 protection-snapshot build, reproduce one installed
      transformation protection stop, then capture `hx8_uart_servo status`.
- [x] Capture installed-mechanism HX8 protection: raw `0x41` during sequence 3
      maps to executing plus the `0x40` power-protection bit at 24.718 W.
- [ ] Inspect the mechanism and motion profile around the Quad-direction
      9.4-degree servo position; only then run a lower-power/slower-motion
      confirmation trial without modifying stored HX8 protection thresholds.
- [x] Fix directed HX8/AS5600 angle normalization for a near-180-degree span;
      add regression coverage for `-85 -> 95` with feedback `95.1` and retain
      the existing exact `-90 -> 90` direction tests.
- [ ] Flash the angle-normalization artifact and verify Rover feedback near
      `95.1` reports `position_normalized` near `1.0` and clears the latched
      NoSensor fault only after the normal disarmed clear procedure.

## 2026-08-25 Rover manual steering direction

- [x] Confirm the installed mapping: left wheel is C610 ID 1, right wheel is
      ID 2; `M2K_L_REV=Enabled` and `M2K_R_REV=Disabled` preserve correct
      forward/reverse motion, but manual left steering produces a right turn.
- [x] Reverse only the manual Rover steering input at the shared Rover
      control boundary for Manual, Acro, Stability, and Position modes.
- [x] Build `zeroone_x6_hybrid`; the resulting artifact uses 95.25% FLASH and
      has SHA-256 `d49c3df7ac5818b1c9a91f671b345227e84432fb5b79870c737507eab779d6b0`.
- [ ] Flash the artifact and verify left/right steering on the installed
      vehicle while confirming forward/reverse remains unchanged.

## 2026-08-25 Multicopter zero-thrust fix

- [x] Trace zero rotor output from `manual_control_setpoint.throttle` through
      `vehicle_attitude_setpoint`, `vehicle_thrust_setpoint`, and the allocator.
- [x] Fix `mc_att_control` spool-up state refresh after the top-level
      `vehicle_status` subscription sample is consumed.
- [x] Build `zeroone_x6_hybrid`; artifact SHA-256 is
      `d5f657dd21fd0d0aa1a684cdd95ed7a0a23a6e4e6d55aa796ab7a16103910cb6`.
      FLASH usage is 1,872,832 / 1,966,080 B (95.26%).
- [ ] Flash and verify that manual throttle produces nonzero thrust after the
      configured `COM_SPOOLUP_TIME`, while Rover mode still suppresses MC output.

## 2026-08-26 Rover PID documentation and ULog tooling

- [x] Audit Manual, Acro, Stabilized, Position, Auto/Mission, and Offboard
      control paths in the current `debug/testc1-v1.16.1` source.
- [x] Document every Rover feedback loop with its setpoint, measurement,
      output, gains, cascade/parallel relationship, and applicable modes.
- [x] Document Rover-only and M2006 drive parameters, including airframe
      default overrides and non-PID motion/path limits.
- [x] Reorder the Rover parameter table by practical tuning sequence and add
      per-parameter test methods and high/low-value symptoms.
- [x] Replace the old plotting script with a current-worktree enhanced version
      that loads only a fixed Rover topic whitelist and writes structured plots
      and metrics without exporting raw samples.
- [x] Smoke-test the script on an existing Rover ULog and visually inspect the
      yaw-rate and mode-overview plots.
- [ ] Analyze the next owner-provided ULog using a bounded `--start/--end`
      interval selected from the test procedure.

## 2026-09-01 testc3 checkpoint and testc4 integration

- [x] Commit-ready audit and hybrid target build completed for the validated
      `debug/testc1-v1.16.1` working state on a
      new `testc3_v1.16.1` checkpoint branch and push it without modifying the
      original remote `testc1_v1.16.1`.
- [x] Create an independent `debug/testc4_v1.16.1` worktree from the identical
      checkpoint and publish remote `testc4_v1.16.1`.
- [x] Semantically merge and validate `origin/testc2_v1.16.1` at fixed commit
      `82478dbdf26540c7b8719f44cd07dcff1fb66b83`, preserving testc1 hardware
      behavior and testc2 independent Hybrid protocol/control behavior.
- [x] In a second independent worktree, migrate the Differential Rover tuning
      uORB/MAVLink streams and bounded stream-configuration lifecycle from
      `fix/mini-rover-mavlink-stream-config` without importing the mini board.
- [x] Publish combined MAVLink branch `feature/hybrid-rover-tuning-v1.16.1`
      and annotated tag `qgc-hybrid-rover-tuning-v1.16.1-r1` at
      `21922689c6fb113884df0f66582d8e602286fdc1`.
- [x] Run protocol generation checks, the Hybrid contract test, the 22-case
      stream-config test, and isolated-PATH full CTest (167/167 passed).
- [x] Run the final serial `make zeroone_x6_hybrid` after all documentation
      and source cleanup; FLASH is 1,894,168 / 1,966,080 bytes (96.34%), with
      final `.px4`/`.bin` hashes recorded in `state/README.md`.
- [x] Commit and push the completed PX4 integration to
      `origin/feature/testc4-rover-tuning`; final clean status and remote ref
      are verified during handoff.
- [ ] Perform powered USB/QGC validation of command 511 stream enable/disable,
      ACK behavior, termination frames, and live tuning values.

## 2026-09-02 remove legacy HYBR_QUAD_ROV parameter

- [x] Confirm that independent Quad-Rover identity is owned by `MAV_TYPE=200`
      and normal Hybrid startup launches multicopter controllers without the
      historical `vtol` argument.
- [x] Remove the obsolete `HYBR_QUAD_ROV` parameter definition and the three
      multicopter controller startup overrides.
- [x] Run source-reference, formatting, focused test, full hybrid build, and
      artifact checks. Hybrid contract and 6/6 focused CTests pass; generated
      parameter metadata contains no `HYBR_QUAD_ROV`.
- [x] Commit and push the cleanup to `origin/feature/testc4-rover-tuning`.

## 2026-09-05 merge shared-bus HX landing-gear servos

- [x] Create isolated worktree `PX4-Autopilot-testc4-hx-servos` and verify the
      target `96f3b716585996d5b5aeeca4d2d509b2451cceca`, source parent
      `285a9d5716e6f2935545532350645044a52ad11b`, and source endpoint
      `23d274ea60a7b7d9c408dc9866de905f84b1ff98`.
- [x] Semantically merge the HX8/HX-65HM shared 1 Mbps UART driver, mixed
      transformation/landing-gear sequence, safety checks, uORB status and
      parameters while preserving testc4 command-50000 lifecycle, Rover
      Offboard epoch gating and tuning streams.
- [x] Preserve the 14-byte HX8 command `0x0e` payload and the HX-65HM parser,
      retry, resynchronization and cross-protocol bus-quiet behavior.
- [x] Verify that the MAVLink gitlink remains `21922689c6fb113884df0f66582d8e602286fdc1`
      and that no MAVLink source, stream table or uXRCE-DDS topic list changes
      are introduced by this merge.
- [x] Pass isolated-PATH full CTest (171/171), 14 focused HX/Hybrid/Commander/
      Mission tests, Hybrid contract, AStyle and `git diff --check`.
- [x] Create merge commit `43dcabdcb1`, then rebuild `zeroone_x6_hybrid` from
      a clean target directory; FLASH is 1,869,472 / 1,966,080 bytes (95.09%)
      and the embedded version is `v1.16.1-152-g43dcabdcb1`.
- [x] Record the final evidence, fast-forward the local target branch, push the
      target branch without force, and verify final refs/status.
- [ ] Perform powered shared-UART, three-servo, landing-gear sequence, fault,
      QGC command/ACK and Rover tuning-stream acceptance tests.

## 2026-09-07 companion protocol release

- [x] Rewrite the companion-computer Hybrid MAVLink/uXRCE-DDS contract in
      Simplified Chinese with version pins, state machine, exact-one-bit
      Offboard mapping, HX coordination semantics and acceptance tests.
- [x] Create public fork `QQgdiw/px4_msgs`, synchronize the complete flattened
      message/service set from PX4 `7c4fb9e638`, and verify 236/236 messages and
      1/1 service match byte-for-byte.
- [x] Publish `px4_msgs` branch `hybrid-rover-v1.16.1` and protected annotated
      tag `hybrid-rover-v1.16.1-r1` at peeled commit `e0f41fb57e`.
- [x] Close the MAVLink HX65 enum compatibility gap with protected r2 tag
      `qgc-hybrid-rover-tuning-v1.16.1-r2` at `ec506d609e`.
- [x] Update the PX4 MAVLink gitlink, rebuild `zeroone_x6_hybrid`, update and
      rebuild QGC, and refresh the companion protocol guide.
- [x] Publish the complete `HybridVehicleStatus` as
      `/fmu/out/hybrid_vehicle_status`, verify generated XRCE serialization,
      rebuild the target, and update both companion contracts.
- [ ] Run `colcon build` and end-to-end DDS/MAVLink tests in the actual
      companion ROS 2 environment.
- [ ] On target hardware, measure `/fmu/out/hybrid_vehicle_status` frequency
      and XRCE load, then verify DDS-only Quad/Transition/Rover/Fault gating,
      epoch cache clearing and Offboard-loss behavior.

## 2026-09-09 Differential Rover yaw sign consistency

- [x] Trace the right-stick/right-turn telemetry mismatch through manual input,
      yaw-rate control, differential mixing and the 60100 MAVLink stream.
- [x] Replace the manual-only sign inversion with one FRD yaw convention and
      reverse the mixer differential signs while preserving physical steering.
- [x] Add unit coverage for positive manual yaw and positive rate feed-forward.
- [x] Pass `unit-RoverControl`, `functional-DifferentialOffboardControl`,
      affected-file AStyle, `git diff --check` and `make zeroone_x6_hybrid`.
- [ ] Flash the generated firmware and verify right stick still turns right,
      Rover Rate Setpoint/Response are both positive, and small nonzero
      `RO_YAW_RATE_P` produces damping rather than divergence.

## 2026-09-10 Hybrid HX feedback freshness timeout

- [x] Add runtime parameter `HYB_ACT_TO` with default 0.50 s and range
      0.10--5.00 s.
- [x] Use one threshold for HX8 transformation feedback, both HX-65HM
      transformation feedback channels, sequence-coordinator landing-gear
      freshness, and published landing-gear online state.
- [x] Preserve the independent 30 ms protocol response timeout, two retries,
      motion timeout, stall timeout and PWM sensor timeout semantics.
- [x] Pass affected-file AStyle, generated parameter metadata assertions,
      `unit-TransformationStateMachine`, `unit-Hx8Controller`,
      `unit-Hx65PairController`, `git diff --check`, and
      `make zeroone_x6_hybrid`.
- [ ] Flash the generated firmware and verify runtime parameter changes and
      HX8/HX-65HM disconnect/recovery behavior on the powered shared bus.

## 2026-10-01 Hybrid Quad Offboard admission

- [x] Confirm `154c614a20` incorrectly routes all `is_quad_rover` vehicles into
      the dedicated Rover Offboard check, including stable Quad shape.
- [x] Share shape-aware checks between Offboard admission and Commander control
      dispatch, retaining normal-aircraft behavior and estimator checks.
- [x] Cover Quad position routing, Rover exact-bit/epoch rules, unsafe shape,
      propulsion ownership, and real Offboard health-check behavior with tests.
- [x] Pass five focused CTest targets, changed-file AStyle, `git diff --check`,
      and `make zeroone_x6_hybrid`.
- [ ] Flash and verify companion Position Offboard entry in stable Quad,
      Rover dedicated velocity control, and shape-transition rejection.

## 2026-10-02 source checkpoint for companion review

- [x] Review and stage the completed yaw-sign, HX freshness and Hybrid Offboard
      fixes with their tests and documentation, excluding local build logs.
- [ ] Companion agent reviews the published checkpoint; powered acceptance
      remains separate from source publication and automated tests.
# 当前任务：远程维护（2026-11-01）

## 2026-11-03：A路线（保留Bootloader）

- [x] 用户确认日常更新全部走以太网；USB只作既有Bootloader的APP人工恢复，禁止SWD依赖。
- [x] 核对：APP跨两个Flash Bank，SDMMC2/FAT依赖现有APP，不能原地调用旧内核完成自覆盖。
- [x] 实现受控APP镜像上传、飞控独立校验和非擦写RAM诊断，更新NX客户端/协议。
- [x] 增加FAT32独立解析、碎片文件扇区映射及原始块哈希交叉校验；当前块读仍由NuttX完成。
- [x] 构建及针对性测试：45项Python、四组原生C++、177/177 CTest通过；第一阶段只读预检版。
- [ ] 实机核验原Bootloader USB恢复身份/容量与RAM诊断。
- [ ] 独立RAM存储读取/擦写环境及故障注入验证；验证前不提供擦写命令。

以下为原USB升级交接实现；它不是A路线完整OTA能力。

- [x] 核对远端基线并建立独立工作树与功能分支。
- [x] 应用只读TCP服务、认证/会话、防误拼接、活动日志识别。
- [x] Commander/Hybrid/执行器维护锁、持久锁、仅既有Bootloader交接。
- [x] 最小NX日志客户端、受信包准入及仅应用区刷写执行器。
- [x] RM01协议说明与NX责任边界。
- [x] 完成针对性测试、代码审查、格式与目标构建：33项Python、两组C++、177项CTest通过。
- [x] 实现提交2241898c6e已推送新分支，协议与NX交接文档已提供。
- [x] 实际构建包离线验证通过；最终提交/固件大小/FLASH/SHA256由发行记录保存。
- [ ] 用户/NX：USB、实际Bootloader、吞吐/DDS共存、安全与断电恢复实测。

本节之前为继承的历史任务。
