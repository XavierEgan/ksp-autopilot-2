If I ask you a quesiton, dont generate code unless I specifically ask you.

When writing code, write no comments. You should only use comments if you absolutely must.

# Overview
Aircraft autopilot for Kerbal Space Program, driven over kRPC. Built as a cascade of PID layers that fly the plane to a `Waypoint` (lat, lon, altitude, speed, heading). Game-agnostic core in `src/core/`, kRPC glue in `src/adaptors/krpc/`.

# Running
- Python 3.14 in `.venv/` (uses `typing.override`). Deps (no requirements file): `krpc`, `numpy`, `PyQt6`, `pyqtgraph`, `pytest`.
- Tests: `.venv/bin/python -m pytest` (no KSP needed). `pyproject.toml` puts `src/` on the path, so imports are `from core.x import ...`.
- Live runs need KSP open with the kRPC server running and a plane as the active vessel:
  - `python dev_main.py flight_bench -r -p -y -t [-gp] [-g RANGE] [-a ALT] [-s SPEED]` loads the quicksave first, then steps roll/pitch setpoints (10s hold, 6s smoothstep), enables yaw damper/throttle.
  - `flight_bench -R` benches the rate loops alone: a rate doublet per enabled axis (`-r`: 10 deg/s to +-RANGE bank, `-p`: 3 deg/s to +-RANGE/2 pitch, 4s holds at zero rate) while the other axis is held level by its angle loop. Only the directly commanded rate is logged, to `rate_bench_summary.csv`.
  - `python dev_main.py hold` holds 3 deg pitch, 0 bank until Ctrl-C.
  - `python dev_main.py takeoff [-a ALT]` runs `TakeoffMode` from the runway (no quickload) until ALT m msl (default 1000), then lets go of the sticks.
  - `python dev_main.py landing` runs `LandingMode` to KSC runway 09 (`KSC_RUNWAY_09` in `dev_main.py`) from wherever the plane is, until stopped on the runway.
  - `flight_bench`/`hold`/`takeoff` take `-v NAME` (one loaded vessel, default: active vessel) and `-c CLASS` (a `TunedControllers` class from `src/core/controllers/TunedControllers.py`, default `MediumAirliner`). To bench several planes at once, run one command per plane in separate terminals; vessel names must be unique in game.
  - Every command takes `-gp` (live-graph commanded/actual/output per active PID) and `-gt` (live-graph every telemetry field); graph windows stay open after the run until closed. `python dev_main.py -gt` with no command just graphs telemetry.
- Bench runs write `logs/<vessel>/<run>.csv` (time, pid, commanded, actual, error) and append gains + RMS/max error per PID to `logs/<vessel>/flight_bench_summary.csv` (or `rate_bench_summary.csv`). `python dev_tools/plot_summary.py [VESSEL]` graphs each summary's RMS/max error per run. Use the summary to compare tuning runs.

# Architecture
- `WaypointMode.update()` (`src/core/WaypointMode.py`; `DesiredState`, `Controller`, `Layer` live in `src/core/Layer.py`): reads one `TelemetryFrame`, updates reached/missed status, makes a fresh `DesiredState`, then runs each `Layer` top-down. Each `Controller.update(telemetry, desired_state, control_provider, tuned_controllers)` reads setpoints the layer above wrote into `DesiredState` and writes setpoints for the layer below, or calls `ControlProvider` directly.
- Current cascade: angle layer (`PitchAngle`, `BankAngle` -> `pitch_rate`/`roll_rate` in deg/s, `Centerline` -> `yaw_rate` on the ground) then rate layer (`PitchRate`, `RollRate`, `YawDamper` (tracks `yaw_rate`, 0 if `None`), `Speed` -> stick/throttle).
- `TakeoffMode` (`src/core/TakeoffMode.py`): `start()` captures the runway line and sets up the aircraft, `update()` holds pitch on the ground, rotates at 1.1x stall speed, `at_altitude()` ends it.
- `LandingMode` (`src/core/LandingMode.py`): `start(runway)` deploys gear, flies at 1.3x stall speed, zeroes the speed setpoint (throttle idle) below `FLARE_HEIGHT`, brakes on touchdown, `stopped()` ends it. Its cascade adds a top layer `Localizer` (heading = runway heading + `localizer_pid(-cross)`) and `Glideslope` (pitch = 3 deg glide path for the wheels + `glideslope_pid(wheel alt error)` + current AoA, flare by `gear_agl`), then `Heading` (`heading` -> `bank_angle` via track; 0 on ground). Rate/angle controllers raise `ValueError` if their input setpoint is `None`, so layer order matters.
- `Speed` uses feedforward `(drag + m g sin(fpa)) / available_thrust` plus a PID trim.
- Layering rules (`design/autopilot.md`): a layer only talks to the layers directly above/below; controllers in one layer must be independent; any layer may set a control only if no lower layer sets it.
- Not built yet: heading/line-following (planned in `design/heading.md`) and TECS replacing separate pitch/speed control. `dev_main.py`'s `BenchSetpoints` stands in as the top layer. Design docs are partly stale vs code (e.g. `WaypointCompletionReport` doesn't exist; `at_waypoint()`/`missed_waypoint()` replace it).
- Abstractions so the core can be mocked or moved to another game: `TelemetryProvider`, `ControlProvider`, `Constants` (gravity, radius). `Aircraft` bundles providers + `AircraftConstraints` + `TunedControllers`.

# Key files
- `src/core/kmath.py`: `PID`, `ScaledPID`, `Derivative`, `LowPass`, `Waypoint`, `clamp_angle`, `turn_radius`, `track_errors`.
- `src/core/controllers/TunedControllers.py`: gains per aircraft (`MediumAirliner`). Tuning happens here.
- `src/adaptors/krpc/TelemetryProvider.py`: all telemetry is kRPC streams; derives p/q/r, track, flight path angle, filtered `tas_dot`, energy terms. Field units in `design/telemetry.md`.
- `dev_main.py`: CLI, bench setpoints, CSV recorder, `RecordingControlProvider` (captures outputs for graphs). `dev_tools/grapher.py`: `ValueGrapher` (pyqtgraph live plots).
- `research/`: reference PDFs on flight control.

# Gotchas
- All angles and rates are degrees / deg/s. p/q/r are negated kRPC angular velocity in a body-rotation hybrid frame.
- `PID.update` clamps `scale * (kp e + integral + kd de/dt)` to [-1, 1], then multiplies by `output_scale`. So for angle loops, `output_scale` is the max commanded rate. Anti-windup is back-calculation with gain `kw`. `PID` tracks its own time from `telemetry.dt`.
- `ScaledPID` multiplies gains by `reference_dynamic_pressure / dynamic_pressure`, capped at 4 (`MAX_GAIN_SCALE`).
- `TunedControllers` subclasses define PIDs as class attributes; `TunedControllers.__init__` deep-copies them so each instance has its own PID state.
- `get_telemetry()` returns the cached frame with `sample_age > 0` when game time hasn't advanced. Main loops skip ticks unless `sample_age == 0.0`, so `dt` is never 0 inside the autopilot.
- `clamp_angle(min, max, a)` needs `max - min == 360` and only wraps once.
- Tests build `Aircraft(telemetry, None, constraints, None)` with a zeroed `TelemetryFrame` and `dataclasses.replace` to set fields.
