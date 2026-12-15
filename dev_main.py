import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
import sys
import time
from datetime import datetime
from math import cos, degrees, pi, radians, sin, sqrt, tan
from typing import TextIO, override

import krpc
from krpc.client import Client
from krpc.services.spacecenter import Vessel

sys.path.insert(0, str(Path(__file__).parent / "src"))
LOG_DIR: Path = Path(__file__).parent / "logs"
STEP_HOLD_TIME: float = 10
STEP_TRANSITION_TIME: float = 6
LEVEL_PITCH: float = 3
RATE_HOLD_TIME: float = 4
BENCH_SPEED_TOLERANCE: float = 5
RATE_TRANSITION_TIME: float = 0.5
ROLL_BENCH_RATE: float = 10
PITCH_BENCH_RATE: float = 3
TUNE_SETTLE_CYCLES: int = 3
TUNE_MEASURE_CYCLES: int = 3
TUNE_TIMEOUT: float = 120
TUNE_ORDER: tuple[str, ...] = ("pitch_rate", "roll_rate", "yaw_rate", "pitch_angle", "bank_angle", "speed")
RELAY: dict[str, tuple[float, float]] = {
    "pitch_rate": (0.25, 0.03),
    "roll_rate": (0.1, 0.1),
    "yaw_rate": (0.1, 0.1),
    "pitch_angle": (2, 0.1),
    "bank_angle": (5, 0.1),
    "speed": (0.2, 0.5),
}

from core import TelemetryProvider
from dev_tools.grapher import ValueGrapher
from adaptors.krpc.Constants import KRPCConstants
from adaptors.krpc.ControlProvider import KRPCControlProvider
from adaptors.krpc.TelemetryProvider import KRPCTelemetryProvider
from core.Aircraft import Aircraft, AircraftConstraints, TunedControllers
from core.ControlProvider import ControlProvider
from core.controllers.BankAngle import BankAngle
from core.controllers.Centerline import Centerline
from core.controllers.PitchAngle import PitchAngle
from core.controllers.PitchRate import PitchRate
from core.controllers.RollRate import RollRate
from core.controllers.Speed import Speed
import core.controllers.TunedControllers as tunings
from core.controllers.YawDamper import YawDamper
from core.kmath import PID, Relay, ScaledPID, Waypoint, track_errors
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState, Layer
from core.TakeoffMode import TakeoffMode
from core.LandingMode import LandingMode
from core.controllers.Glideslope import GLIDESLOPE, Glideslope
from core.controllers.Heading import Heading
from core.controllers.Localizer import Localizer
from core.WaypointMode import WaypointMode
from core.controllers.Altitude import Altitude

KSC_RUNWAY_09: Waypoint = Waypoint(latitude=-0.0486, longitude=-74.7244, altitude=69.1, speed=0, heading=90.4)


@dataclass
class Settings:
    command: str | None = None
    graph_telemetry: bool = False

    roll: bool = False
    pitch: bool = False
    yaw: bool = False
    throttle: bool = False
    graph_pids: bool = False
    rates: bool = False

    altitude: float | None = None
    speed: float | None = None
    rang: float = 30

    loops: list[str] | None = None

    vessel: str | None = None
    tuning: str = "MediumAirliner"

def get_arguments() -> Settings:
    parser = argparse.ArgumentParser("dev tools for autopilot")
    _ = parser.add_argument("--graph_telemetry", "-gt", action="store_true")
    commands = parser.add_subparsers(dest="command")

    flight_bench = commands.add_parser("flight_bench", help="tools for benchmarking autopilot performance on each axis")
    _ = flight_bench.add_argument("--roll", "-r", action="store_true")
    _ = flight_bench.add_argument("--pitch", "-p", action="store_true")
    _ = flight_bench.add_argument("--yaw", "-y", action="store_true")
    _ = flight_bench.add_argument("--throttle", "-t", action="store_true")
    _ = flight_bench.add_argument("--rates", "-R", action="store_true", help="step the rate loops directly, holding the other axis with its angle loop")

    _ = flight_bench.add_argument("--range", "-g", dest="rang", type=float, default=30)
    _ = flight_bench.add_argument("--altitude", "-a", type=float)
    _ = flight_bench.add_argument("--speed", "-s", type=float)

    hold = commands.add_parser("hold", help=f"hold {LEVEL_PITCH} deg pitch and 0 deg roll until stopped")

    zn_tune = commands.add_parser("zn_tune", help="Ziegler-Nichols tune the chosen loops using relay feedback, quickloading before each one")
    _ = zn_tune.add_argument("loops", nargs="+", choices=TUNE_ORDER)

    takeoff = commands.add_parser("takeoff", help="take off along the current heading and climb to altitude")
    _ = takeoff.add_argument("--altitude", "-a", type=float, default=1000)

    landing = commands.add_parser("landing", help="fly the approach to KSC runway 09 from wherever the plane is and land")

    low_fly = commands.add_parser("low_fly")

    for command in (flight_bench, hold, zn_tune, takeoff, landing, low_fly):
        _ = command.add_argument("--vessel", "-v", help="name of the loaded vessel to fly (default: active vessel)")
        _ = command.add_argument("--tuning", "-c", default="MediumAirliner", help="TunedControllers class to fly with")
        _ = command.add_argument("--graph-pids", "-gp", action="store_true", help="live-graph commanded/actual/output of each active PID")
        _ = command.add_argument("--graph_telemetry", "-gt", action="store_true", default=argparse.SUPPRESS, help="live-graph every telemetry field")

    args = parser.parse_args()

    return Settings(
        **{k: v for k, v in args._get_kwargs() if k in Settings.__dict__}
    )

class TelemetryGrapher(Controller):
    DONT_GRAPH: tuple[str, ...] = ("time", "dt", "sample_age", "on_ground", "terrain_height", "gear_agl", "dynamic_pressure", "density", "mach", "mass", "available_thrust")
    grapher: ValueGrapher
    frames: int

    def __init__(self, vessel_name: str) -> None:
        super().__init__()
        self.grapher = ValueGrapher(1000, title=f"telemetry: {vessel_name}", cols=6)
        self.frames = 0

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        for name, value in telemetry_frame.__dict__.items():
            if name not in self.DONT_GRAPH:
                self.grapher.add_point(name, (telemetry_frame.time, value))

        self.frames += 1
        if self.frames % 10 == 0:
            self.grapher.update()

def graph_telemetry() -> None:
    conn: Client = krpc.connect("graphing telemetry")
    vessel: Vessel | None = find_vessel(conn, None)
    if vessel is None:
        return

    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, KRPCConstants(vessel))
    grapher: TelemetryGrapher = TelemetryGrapher(vessel.name)

    while True:
        telemetry: TelemetryFrame = telemetry_provider.get_telemetry()
        if telemetry.sample_age == 0.0:
            grapher.update(telemetry, None, None, None)

def speed_settled(settings: Settings, telemetry_frame: TelemetryFrame, desired_state: DesiredState) -> bool:
    settled: bool = not settings.throttle or abs(telemetry_frame.tas - desired_state.waypoint.speed) <= BENCH_SPEED_TOLERANCE
    if settled and settings.throttle:
        print(f"speed within {BENCH_SPEED_TOLERANCE} m/s of {desired_state.waypoint.speed:.0f}, starting bench")
    return settled

class BenchSetpoints(Controller):
    settings: Settings
    steps: list[tuple[float, float]]
    start_time: float | None
    finished: bool

    def __init__(self, settings: Settings) -> None:
        super().__init__()
        self.settings = settings
        self.steps = []
        if settings.roll:
            self.steps += [(LEVEL_PITCH, -settings.rang), (LEVEL_PITCH, settings.rang)]
        if settings.pitch:
            self.steps += [(-settings.rang / 2, 0), (settings.rang / 2, 0)]
        if not self.steps or settings.command == "hold":
            self.steps = [(LEVEL_PITCH, 0)]
        self.start_time = None
        self.finished = False

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if self.start_time is None:
            if not speed_settled(self.settings, telemetry_frame, desired_state):
                if self.settings.pitch:
                    desired_state.pitch_angle = LEVEL_PITCH
                if self.settings.roll:
                    desired_state.bank_angle = 0
                return
            self.start_time = telemetry_frame.time

        elapsed: float = telemetry_frame.time - self.start_time
        step: int = int(elapsed // STEP_HOLD_TIME)
        if step >= len(self.steps):
            self.finished = self.settings.command != "hold"
            step = len(self.steps) - 1

        x: float = min(1.0, (elapsed - step * STEP_HOLD_TIME) / STEP_TRANSITION_TIME)
        blend: float = x * x * (3 - 2 * x)
        start_pitch, start_bank = self.steps[step - 1] if step > 0 else (LEVEL_PITCH, 0)
        end_pitch, end_bank = self.steps[step]
        pitch_angle: float = start_pitch + (end_pitch - start_pitch) * blend
        bank_angle: float = start_bank + (end_bank - start_bank) * blend
        if self.settings.pitch:
            desired_state.pitch_angle = pitch_angle
        if self.settings.roll:
            desired_state.bank_angle = bank_angle

class RateBenchSetpoints(Controller):
    settings: Settings
    segments: list[tuple[str, float, float]]
    start_time: float | None
    finished: bool

    def __init__(self, settings: Settings) -> None:
        super().__init__()
        self.settings = settings
        self.segments = []
        if settings.roll:
            self.segments += self.doublet("roll_rate", ROLL_BENCH_RATE, settings.rang)
        if settings.pitch:
            self.segments += self.doublet("pitch_rate", PITCH_BENCH_RATE, settings.rang / 2)
        self.start_time = None
        self.finished = False

    @staticmethod
    def doublet(axis: str, rate: float, angle: float) -> list[tuple[str, float, float]]:
        ramp: float = angle / rate
        return [(axis, rate, ramp), (axis, 0, RATE_HOLD_TIME), (axis, -rate, 2 * ramp), (axis, 0, RATE_HOLD_TIME), (axis, rate, ramp), (axis, 0, RATE_HOLD_TIME)]

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if self.start_time is None:
            if not speed_settled(self.settings, telemetry_frame, desired_state):
                desired_state.pitch_angle = LEVEL_PITCH
                desired_state.bank_angle = 0
                return
            self.start_time = telemetry_frame.time

        elapsed: float = telemetry_frame.time - self.start_time
        index: int = 0
        while index < len(self.segments) - 1 and elapsed >= self.segments[index][2]:
            elapsed -= self.segments[index][2]
            index += 1
        self.finished = index == len(self.segments) - 1 and elapsed >= self.segments[index][2]

        axis, rate, _ = self.segments[index]
        previous: float = self.segments[index - 1][1] if index > 0 and self.segments[index - 1][0] == axis else 0
        x: float = min(1.0, elapsed / RATE_TRANSITION_TIME)
        value: float = previous + (rate - previous) * x * x * (3 - 2 * x)
        if axis == "roll_rate":
            desired_state.roll_rate = value
            desired_state.pitch_angle = LEVEL_PITCH
        else:
            desired_state.pitch_rate = value
            desired_state.bank_angle = 0

class IfSet(Controller):
    inner: Controller
    setpoint: str

    def __init__(self, inner: Controller, setpoint: str) -> None:
        super().__init__()
        self.inner = inner
        self.setpoint = setpoint

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if getattr(desired_state, self.setpoint) is not None:
            self.inner.update(telemetry_frame, desired_state, control_provider, tuned_controllers)

def pid_pairs(settings: Settings, telemetry_frame: TelemetryFrame, desired_state: DesiredState) -> dict[str, tuple[float, float]]:
    pairs: dict[str, tuple[float | None, float]] = {
        "pitch_angle": (None if settings.rates else desired_state.pitch_angle, telemetry_frame.pitch),
        "pitch_rate": (None if settings.rates and desired_state.pitch_angle is not None else desired_state.pitch_rate, telemetry_frame.q),
        "bank_angle": (None if settings.rates else desired_state.bank_angle, telemetry_frame.roll),
        "roll_rate": (None if settings.rates and desired_state.bank_angle is not None else desired_state.roll_rate, telemetry_frame.p),
        "yaw_rate": ((desired_state.yaw_rate or 0.0) if settings.yaw else None, telemetry_frame.r),
        "heading": (desired_state.heading, telemetry_frame.track),
        "speed": (desired_state.waypoint.speed if settings.throttle else None, telemetry_frame.tas),
    }
    return {name: (commanded, actual) for name, (commanded, actual) in pairs.items() if commanded is not None}

PID_FIELDS: dict[str, str] = {
    "pitch_angle": "pitch_angle_pid",
    "pitch_rate": "pitch_rate_pid",
    "bank_angle": "bank_angle_pid",
    "roll_rate": "roll_rate_pid",
    "yaw_rate": "yaw_damper_pid",
    "speed": "speed_pid",
    "heading": "heading_pid",
}

class PidRecorder(Controller):
    settings: Settings
    log_dir: Path
    vessel_name: str
    bench: str
    started: str
    raw: TextIO
    tuned_controllers: TunedControllers | None
    squared_error: dict[str, float]
    max_error: dict[str, float]
    samples: dict[str, int]
    start_time: float | None
    end_time: float
    setpoints: BenchSetpoints | RateBenchSetpoints

    def __init__(self, settings: Settings, vessel_name: str, setpoints: BenchSetpoints | RateBenchSetpoints) -> None:
        super().__init__()
        self.settings = settings
        self.setpoints = setpoints
        self.vessel_name = vessel_name
        self.bench = "rate_bench" if settings.rates else "flight_bench"
        self.started = f"{"rate_bench" if settings.rates else settings.command}_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}"
        self.log_dir = LOG_DIR / vessel_name
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.raw = open(self.log_dir / f"{self.started}.csv", "w", newline="", buffering=1)
        self.writer = csv.writer(self.raw)
        self.tuned_controllers = None
        self.writer.writerow(["time", "pid", "commanded", "actual", "error"])
        self.squared_error = {}
        self.max_error = {}
        self.samples = {}
        self.start_time = None
        self.end_time = 0.0

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        self.tuned_controllers = tuned_controllers
        if self.setpoints.start_time is None:
            return
        if self.start_time is None:
            self.start_time = telemetry_frame.time
        self.end_time = telemetry_frame.time

        for name, (commanded, actual) in pid_pairs(self.settings, telemetry_frame, desired_state).items():
            error: float = commanded - actual
            self.writer.writerow([telemetry_frame.time, name, commanded, actual, error])
            self.squared_error[name] = self.squared_error.get(name, 0.0) + error**2
            self.max_error[name] = max(self.max_error.get(name, 0.0), abs(error))
            self.samples[name] = self.samples.get(name, 0) + 1

    def close(self) -> None:
        self.raw.close()
        if not self.samples or self.tuned_controllers is None or self.start_time is None:
            return

        summary_path: Path = self.log_dir / f"{self.bench}_summary.csv"
        new_file: bool = not summary_path.exists()
        duration: float = self.end_time - self.start_time

        with open(summary_path, "a", newline="") as summary:
            writer = csv.writer(summary)
            if new_file:
                writer.writerow(["run", "tuning", "pid", "kp", "ki", "kd", "kw", "scaled", "rms_error", "max_error", "samples", "duration"])

            for name, samples in self.samples.items():
                controller: PID | ScaledPID = getattr(self.tuned_controllers, PID_FIELDS[name])
                pid: PID = controller.pid if isinstance(controller, ScaledPID) else controller
                rms: float = sqrt(self.squared_error[name] / samples)
                writer.writerow([self.started, type(self.tuned_controllers).__name__, name, pid.kp, pid.ki, pid.kd, pid.kw, isinstance(controller, ScaledPID), rms, self.max_error[name], samples, duration])
                print(f"{name:12} rms {rms:8.3f}  max {self.max_error[name]:8.3f}  ({samples} samples)")

class RecordingControlProvider(ControlProvider):
    inner: ControlProvider
    outputs: dict[str, float]

    def __init__(self, inner: ControlProvider) -> None:
        self.inner = inner
        self.outputs = {}

    @override
    def set_pitch(self, value: float) -> None:
        self.outputs["pitch_rate"] = value
        self.inner.set_pitch(value)

    @override
    def set_roll(self, value: float) -> None:
        self.outputs["roll_rate"] = value
        self.inner.set_roll(value)

    @override
    def set_yaw(self, value: float) -> None:
        self.outputs["yaw_rate"] = value
        self.inner.set_yaw(value)

    @override
    def set_throttle(self, value: float) -> None:
        self.outputs["speed"] = value
        self.inner.set_throttle(value)

    @override
    def activate_engines(self) -> None:
        self.inner.activate_engines()

    @override
    def deploy_gear(self) -> None:
        self.inner.deploy_gear()

    @override
    def retract_gear(self) -> None:
        self.inner.retract_gear()

    @override
    def deploy_airbrakes(self) -> None:
        self.inner.deploy_airbrakes()

    @override
    def retract_airbrakes(self) -> None:
        self.inner.retract_airbrakes()

    @override
    def deploy_flaps(self) -> None:
        self.inner.deploy_flaps()

    @override
    def retract_flaps(self) -> None:
        self.inner.retract_flaps()

class PidGrapher(Controller):
    settings: Settings
    grapher: ValueGrapher
    frames: int

    def __init__(self, settings: Settings, vessel_name: str) -> None:
        super().__init__()
        self.settings = settings
        self.grapher = ValueGrapher(1000, title=f"pids: {vessel_name}", cols=2)
        self.frames = 0

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        outputs: dict[str, float] = control_provider.outputs if isinstance(control_provider, RecordingControlProvider) else {}
        for name, (commanded, actual) in pid_pairs(self.settings, telemetry_frame, desired_state).items():
            if name == "speed":
                continue
            self.grapher.add_point(name, (telemetry_frame.time, commanded), "commanded")
            self.grapher.add_point(name, (telemetry_frame.time, actual), "actual")
            if name in outputs:
                self.grapher.add_point(name, (telemetry_frame.time, outputs[name]), "output")

        self.frames += 1
        if self.frames % 10 == 0:
            self.grapher.update()

def make_graphers(settings: Settings, vessel_name: str) -> list[PidGrapher | TelemetryGrapher]:
    graphers: list[PidGrapher | TelemetryGrapher] = []
    if settings.graph_pids:
        graphers.append(PidGrapher(settings, vessel_name))
    if settings.graph_telemetry:
        graphers.append(TelemetryGrapher(vessel_name))
    return graphers

def keep_graphs_open(graphers: list[PidGrapher | TelemetryGrapher]) -> None:
    open_graphers: list[ValueGrapher] = [g.grapher for g in graphers if g.grapher.is_open()]
    if not open_graphers:
        return

    for grapher in open_graphers:
        grapher.update()
    print("Close the graph windows to exit")
    try:
        for grapher in open_graphers:
            grapher.process.join()
    except KeyboardInterrupt:
        pass

def find_vessel(conn: Client, name: str | None) -> Vessel | None:
    if name is None:
        if conn.space_center.active_vessel is None:
            print("You need to have an active vessel")
        return conn.space_center.active_vessel

    matches: list[Vessel] = [v for v in conn.space_center.vessels if v.name == name]
    if len(matches) != 1:
        print(f"Expected exactly one vessel named {name!r}, found {len(matches)}. Rename them in game so each is unique.")
        return None
    return matches[0]

def find_tuning(name: str) -> type[TunedControllers] | None:
    tuning: object = getattr(tunings, name, None)
    if not (isinstance(tuning, type) and issubclass(tuning, TunedControllers)) or tuning is TunedControllers:
        print(f"Unknown tuning {name!r} in core/controllers/TunedControllers.py")
        return None
    return tuning

def setup_autopilot(settings: Settings) -> None:
    tuning: type[TunedControllers] | None = find_tuning(settings.tuning)
    if tuning is None:
        return

    conn: Client = krpc.connect(f"flight bench {settings.vessel or 'active vessel'}")
    if settings.command == "flight_bench":
        conn.space_center.quickload()
    vessel: Vessel | None = find_vessel(conn, settings.vessel)
    if vessel is None:
        return

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    controls: RecordingControlProvider = RecordingControlProvider(KRPCControlProvider(vessel))
    aircraft: Aircraft = Aircraft(telemetry_provider, controls, constraints, tuning())

    angle_controllers: list[Controller] = []
    rate_controllers: list[Controller] = []
    if settings.rates:
        angle_controllers += [IfSet(PitchAngle(), "pitch_angle"), IfSet(BankAngle(), "bank_angle")]
        rate_controllers += [PitchRate(), RollRate()]
    if settings.pitch and not settings.rates:
        angle_controllers.append(PitchAngle())
        rate_controllers.append(PitchRate())
    if settings.roll and not settings.rates:
        angle_controllers.append(BankAngle())
        rate_controllers.append(RollRate())
    if settings.yaw:
        rate_controllers.append(YawDamper())
    if settings.throttle:
        rate_controllers.append(Speed(constants))

    setpoints: BenchSetpoints | RateBenchSetpoints = RateBenchSetpoints(settings) if settings.rates else BenchSetpoints(settings)
    recorder: PidRecorder = PidRecorder(settings, vessel.name, setpoints)
    graphers: list[PidGrapher | TelemetryGrapher] = make_graphers(settings, vessel.name)
    layers: list[Layer] = [Layer([setpoints]), Layer(angle_controllers), Layer(rate_controllers), Layer([recorder]), Layer([*graphers])]

    mode: WaypointMode = WaypointMode(aircraft, constants, layers)

    telemetry: TelemetryFrame = telemetry_provider.get_telemetry()
    _ = mode.set_waypoint(Waypoint(
        latitude=telemetry.latitude,
        longitude=telemetry.longitude,
        altitude=telemetry.altitude_msl if settings.altitude is None else settings.altitude,
        speed=telemetry.tas if settings.speed is None else settings.speed,
        heading=telemetry.heading,
    ))

    try:
        while not setpoints.finished:
            if telemetry_provider.get_telemetry().sample_age != 0.0:
                continue

            mode.update()
    except KeyboardInterrupt:
        pass
    finally:
        aircraft.control_provider.set_pitch(0)
        aircraft.control_provider.set_roll(0)
        aircraft.control_provider.set_yaw(0)
        recorder.close()

    keep_graphs_open(graphers)

class TuneSetpoints(Controller):
    loop: str

    def __init__(self, loop: str) -> None:
        super().__init__()
        self.loop = loop

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if self.loop == "pitch_rate":
            desired_state.pitch_rate = 0
        else:
            desired_state.pitch_angle = LEVEL_PITCH
        if self.loop == "roll_rate":
            desired_state.roll_rate = 0
        else:
            desired_state.bank_angle = 0

def relay_test(conn: Client, settings: Settings, tuned: TunedControllers, loop: str, relay: Relay, graphers: list[PidGrapher | TelemetryGrapher]) -> str | None:
    conn.space_center.quickload()
    vessel: Vessel | None = find_vessel(conn, settings.vessel)
    if vessel is None:
        return None

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    aircraft: Aircraft = Aircraft(telemetry_provider, RecordingControlProvider(KRPCControlProvider(vessel)), constraints, tuned)

    rate_controllers: list[Controller] = [PitchRate(), RollRate()]
    if loop == "yaw_rate":
        rate_controllers.append(YawDamper())
    if loop == "speed":
        rate_controllers.append(Speed(constants))
    layers: list[Layer] = [
        Layer([TuneSetpoints(loop)]),
        Layer([IfSet(PitchAngle(), "pitch_angle"), IfSet(BankAngle(), "bank_angle")]),
        Layer(rate_controllers),
        Layer([*graphers]),
    ]
    mode: WaypointMode = WaypointMode(aircraft, constants, layers)

    telemetry: TelemetryFrame = telemetry_provider.get_telemetry()
    _ = mode.set_waypoint(Waypoint(telemetry.latitude, telemetry.longitude, telemetry.altitude_msl, telemetry.tas, telemetry.heading))
    start_time: float = telemetry.time

    print(f"relay testing {loop} with amplitude {relay.amplitude}")
    try:
        while len(relay.cycles) < TUNE_SETTLE_CYCLES + TUNE_MEASURE_CYCLES and telemetry.time - start_time < TUNE_TIMEOUT:
            telemetry = telemetry_provider.get_telemetry()
            if telemetry.sample_age != 0.0:
                continue

            mode.update()
    finally:
        aircraft.control_provider.set_pitch(0)
        aircraft.control_provider.set_roll(0)
        aircraft.control_provider.set_yaw(0)

    return vessel.name

def zn_tune(settings: Settings) -> None:
    tuning: type[TunedControllers] | None = find_tuning(settings.tuning)
    if tuning is None or settings.loops is None:
        return

    conn: Client = krpc.connect(f"zn tune {settings.vessel or 'active vessel'}")
    tuned: TunedControllers = tuning()
    graphers: list[PidGrapher | TelemetryGrapher] = make_graphers(settings, settings.vessel or "active vessel")
    started: str = f"zn_tune_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}"

    for loop in sorted(set(settings.loops), key=TUNE_ORDER.index):
        field: str = PID_FIELDS[loop]
        original: PID | ScaledPID = getattr(tuned, field)
        scaled: bool = isinstance(original, ScaledPID)
        output_scale: float = original.pid.output_scale if isinstance(original, ScaledPID) else original.output_scale
        amplitude, hysteresis = RELAY[loop]
        relay: Relay = Relay(amplitude, hysteresis, output_scale)
        setattr(tuned, field, ScaledPID(relay, original.reference_dynamic_pressure) if isinstance(original, ScaledPID) else relay)

        try:
            vessel_name: str | None = relay_test(conn, settings, tuned, loop, relay, graphers)
        except KeyboardInterrupt:
            setattr(tuned, field, original)
            break
        if vessel_name is None:
            return

        measured: list[tuple[float, float, float]] = relay.cycles[TUNE_SETTLE_CYCLES:]
        if len(measured) < TUNE_MEASURE_CYCLES:
            print(f"{loop}: no steady oscillation within {TUNE_TIMEOUT}s ({len(relay.cycles)} cycles), try a bigger relay amplitude in RELAY")
            setattr(tuned, field, original)
            continue

        tu: float = sum(c[0] for c in measured) / len(measured)
        a: float = sum(c[1] for c in measured) / len(measured)
        gain: float = output_scale * sum(c[2] for c in measured) / len(measured)
        ku: float = 4 * amplitude / (pi * a)

        pid: PID = PID.from_zn(ku / gain, tu, output_scale=output_scale)
        kp, ki, kd, kw = pid.kp, pid.ki, pid.kd, pid.kw
        setattr(tuned, field, ScaledPID(pid, original.reference_dynamic_pressure) if isinstance(original, ScaledPID) else pid)

        text: str = f"PID.from_zn(ku={ku / gain:.4g}, tu={tu:.4g}" + (f", output_scale={output_scale:g}" if output_scale != 1 else "") + ")"
        print(f"{loop}: Ku {ku:.4g}  Tu {tu:.3f}s  bias {relay.bias:.3f}")
        print(f"    {field}: PID | ScaledPID = {f'ScaledPID({text}, REFERENCE_DYNAMIC_PRESSURE)' if scaled else text}")

        log_dir: Path = LOG_DIR / vessel_name
        log_dir.mkdir(parents=True, exist_ok=True)
        summary_path: Path = log_dir / "zn_tune_summary.csv"
        new_file: bool = not summary_path.exists()
        with open(summary_path, "a", newline="") as summary:
            writer = csv.writer(summary)
            if new_file:
                writer.writerow(["run", "tuning", "pid", "relay_amplitude", "ku", "tu", "bias", "kp", "ki", "kd", "kw", "scaled"])
            writer.writerow([started, tuning.__name__, loop, amplitude, ku, tu, relay.bias, kp, ki, kd, kw, scaled])

    keep_graphs_open(graphers)

def takeoff(settings: Settings) -> None:
    tuning: type[TunedControllers] | None = find_tuning(settings.tuning)
    if tuning is None or settings.altitude is None:
        return

    conn: Client = krpc.connect(f"takeoff {settings.vessel or 'active vessel'}")
    vessel: Vessel | None = find_vessel(conn, settings.vessel)
    if vessel is None:
        return

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    aircraft: Aircraft = Aircraft(telemetry_provider, RecordingControlProvider(KRPCControlProvider(vessel)), constraints, tuning())
    graphers: list[PidGrapher | TelemetryGrapher] = make_graphers(settings, vessel.name)
    layers: list[Layer] = [
        Layer([PitchAngle(), BankAngle(), Centerline(constants)]),
        Layer([PitchRate(), RollRate(), YawDamper(), Speed(constants)]),
        Layer([*graphers]),
    ]
    mode: TakeoffMode = TakeoffMode(aircraft, constants, layers, settings.altitude)
    mode.start()

    try:
        while not mode.at_altitude():
            if telemetry_provider.get_telemetry().sample_age != 0.0:
                continue

            mode.update()
        print(f"reached {settings.altitude} m")
    except KeyboardInterrupt:
        pass
    finally:
        aircraft.control_provider.set_pitch(0)
        aircraft.control_provider.set_roll(0)
        aircraft.control_provider.set_yaw(0)

    keep_graphs_open(graphers)

def landing(settings: Settings) -> None:
    tuning: type[TunedControllers] | None = find_tuning(settings.tuning)
    if tuning is None:
        return

    conn: Client = krpc.connect(f"landing {settings.vessel or 'active vessel'}")
    vessel: Vessel | None = find_vessel(conn, settings.vessel)
    if vessel is None:
        return

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    aircraft: Aircraft = Aircraft(telemetry_provider, RecordingControlProvider(KRPCControlProvider(vessel)), constraints, tuning())
    graphers: list[PidGrapher | TelemetryGrapher] = make_graphers(settings, vessel.name)
    layers: list[Layer] = [
        Layer([Localizer(constants), Glideslope(constants)]),
        Layer([Heading()]),
        Layer([PitchAngle(), BankAngle(), Centerline(constants)]),
        Layer([PitchRate(), RollRate(), YawDamper(), Speed(constants)]),
        Layer([*graphers]),
    ]
    mode: LandingMode = LandingMode(aircraft, constants, layers)
    mode.start(KSC_RUNWAY_09)

    try:
        while not mode.stopped():
            if telemetry_provider.get_telemetry().sample_age != 0.0:
                continue

            mode.update()
        print("stopped on the runway")
    except KeyboardInterrupt:
        pass
    finally:
        aircraft.control_provider.set_pitch(0)
        aircraft.control_provider.set_roll(0)
        aircraft.control_provider.set_yaw(0)

    keep_graphs_open(graphers)

def ocean_fly(settings: Settings) -> None:
    tuning: type[TunedControllers] | None = find_tuning(settings.tuning)
    if tuning is None:
        return

    heading: float = 90
    altitude: float = 5
    speed: float = 200

    conn: Client = krpc.connect(f"low_fly {settings.vessel or 'active vessel'}")
    vessel: Vessel | None = find_vessel(conn, settings.vessel)
    if vessel is None:
        return

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    aircraft: Aircraft = Aircraft(telemetry_provider, RecordingControlProvider(KRPCControlProvider(vessel)), constraints, tuning())
    graphers: list[PidGrapher | TelemetryGrapher] = make_graphers(settings, vessel.name)
    glide: Layer = Layer([Heading(), Glideslope(constants)])
    hold: Layer = Layer([Heading(), Altitude()])
    lower_layers: list[Layer] = [
        Layer([PitchAngle(), BankAngle()]),
        Layer([PitchRate(), RollRate(), YawDamper(), Speed(constants)]),
        Layer([*graphers]),
    ]

    start: TelemetryFrame = telemetry_provider.get_telemetry()
    wheel_altitude: float = start.altitude_msl - (start.altitude_agl - start.gear_agl)
    distance: float = (wheel_altitude - altitude) / tan(radians(GLIDESLOPE))
    waypoint: Waypoint = Waypoint(
        start.latitude + degrees(distance * cos(radians(heading)) / constants.radius),
        start.longitude + degrees(distance * sin(radians(heading)) / (constants.radius * cos(radians(start.latitude)))),
        altitude,
        speed,
        heading,
    )

    try:
        while True:
            telemetry_frame: TelemetryFrame = telemetry_provider.get_telemetry()
            if telemetry_frame.sample_age != 0.0:
                continue

            along, _ = track_errors(constants, telemetry_frame.latitude, telemetry_frame.longitude, waypoint)
            desired_state: DesiredState = DesiredState(waypoint=waypoint, heading=heading)

            for layer in [glide if along > 0 else hold, *lower_layers]:
                layer.update(telemetry_frame, desired_state, aircraft.control_provider, aircraft.tuned_controllers)
    except KeyboardInterrupt:
        pass
    finally:
        aircraft.control_provider.set_pitch(0)
        aircraft.control_provider.set_roll(0)
        aircraft.control_provider.set_yaw(0)

    keep_graphs_open(graphers)


def main() -> None:
    settings: Settings = get_arguments()

    if settings.command == "hold":
        settings.pitch = True
        settings.roll = True

    if settings.command in ("takeoff", "landing", "low_fly") or (settings.command == "zn_tune" and "yaw_rate" in (settings.loops or [])):
        settings.yaw = True

    if settings.command in ("flight_bench", "hold"):
        setup_autopilot(settings)

    if settings.command == "takeoff":
        takeoff(settings)

    if settings.command == "landing":
        landing(settings)

    if settings.command == "low_fly":
        ocean_fly(settings)

    if settings.command == "zn_tune":
        zn_tune(settings)

    if settings.command is None and settings.graph_telemetry:
        graph_telemetry()

if __name__ == "__main__":
    main()