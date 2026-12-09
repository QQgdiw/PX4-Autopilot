# Amphibious simulation and regression

Interactive Gazebo uses the native target:

```sh
make px4_sitl_default gz_amphibious
```

Automated cases use the shared runner. Install `pymavlink` in
the host Python environment and build `px4_sitl_default` first.

```sh
python3 Tools/simulation/amphibious/run_sim.py list
python3 Tools/simulation/amphibious/run_sim.py run unit
python3 Tools/simulation/amphibious/run_sim.py run dm_takeoff
python3 Tools/simulation/amphibious/run_sim.py run manual_morph
```

`manual_morph` runs native state tests, RC input in Position, MAVLink 2
MANUAL_CONTROL input in Altitude, and automatic Takeoff/Land with the switch OFF.
Native tests exercise the hardware motor router and mixer conversion: car
forward/reverse/turn commands keep all rotors stopped while preserving wheel
duty; rotary-wing idle leaves all wheel outputs stopped.
Select individual cases with `--case native`, `--case rc`, `--case joystick`, or
`--case auto`. The manual cases check folded ground OFF at zero and high throttle,
ON idle, ground cancellation, airborne OFF, Position/Altitude transitions, separate
switch and throttle go-arounds, unfolding, landing, and rearming with OFF.
The joystick case also prepares takeoff while disarmed before arming.

The joystick case emulates the message protocol, not the QGC application or a
physical controller. Configure QGC to send AUX2 in the MANUAL_CONTROL extension;
`RC_MAP_AUX2` applies only to RC channels. A valid, fresh input and an OFF-to-ON
edge are required. Receiving ON as the initial input does not trigger a maneuver.
AUX2 values are -1 (OFF) and +1 (ON), with `MORPH_SW_AUX=2`.

The stop gate applies to folded ground operation with `MORPH_MODE=2`. Accepted
automatic takeoff remains available. Verified open arms allow ordinary rotor
flight. Once airborne, switching OFF cannot stop propulsion; disarming clears
this flight latch. Ground ON prepares idle and waits for pilot climb input.
During manual morph takeoff only ascent is limited by `MPC_TKO_SPEED`; during
manual morph landing descent is limited by `MPC_LAND_SPEED`. These are controller
velocity limits, not guarantees of measured instantaneous speed.

The versioned `configs/worlds/dm_regression/default.sdf` is used only by automated
regression presets. The native interactive target continues to use the existing
Gazebo default world. Automated tests use separate instance ports, working
directories, and Gazebo partitions; use `--instance` to choose a free instance.

Results, parameter snapshots, PX4 console output, ULogs and ESC observations are
archived in `runs/<timestamp>_<suite>/` (ignored by Git). `runs/latest/summary.md`
points to the most recent completed run. Review failed cases as well as passes.
Gazebo models rotor and arm motion; it does not exercise the hardware wheel
router, SP-15D bus, physical motor idle settings, or real radio configuration.

New tests belong in `suites/`, inheriting `Suite` and registered in
`suites/__init__.py`. Parameter presets belong in `configs/`, shared session
code in `harness/`, and scoring code in `scoring/`. Preserve evidence in `runs/`
and selected presentation plots in `showcase/`; both are ignored by Git.
