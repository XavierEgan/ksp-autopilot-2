import argparse
from dataclasses import dataclass
from pathlib import Path
import sys
import time
from typing import override

import krpc
from krpc.client import Client
from krpc.services.spacecenter import Vessel

sys.path.insert(0, str(Path(__file__).parent / "src"))

from dev_tools.grapher import ValueGrapher
from adaptors.krpc.Constants import KRPCConstants
from adaptors.krpc.ControlProvider import KRPCControlProvider
from adaptors.krpc.TelemetryProvider import KRPCTelemetryProvider
from core.Aircraft import Aircraft, AircraftConstraints, TunedControllers
from core.ControlProvider import ControlProvider
from core.controllers.BankAngle import BankAngle
from core.controllers.PitchAngle import PitchAngle
from core.controllers.PitchRate import PitchRate
from core.controllers.RollRate import RollRate
from core.controllers.Speed import Speed
from core.controllers.TunedControllers import MediumAirliner
from core.controllers.YawDamper import YawDamper
from core.kmath import Waypoint
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState, Layer, WaypointAutoPilot


@dataclass
class Settings:
    command: str | None = None
    graph_telemetry: bool = False

    roll: bool = False
    pitch: bool = False
    yaw: bool = False
    throttle: bool = False
    graph_pids: bool = False

    altitude: float | None = None
    speed: float | None = None
    rang: float = 30

def get_arguments() -> Settings:
    parser = argparse.ArgumentParser("dev tools for autopilot")
    _ = parser.add_argument("--graph_telemetry", "-gt", action="store_true")
    commands = parser.add_subparsers(dest="command")

    flight_bench = commands.add_parser("flight_bench", help="tools for benchmarking autopilot performance on each axis")
    _ = flight_bench.add_argument("--roll", "-r", action="store_true")
    _ = flight_bench.add_argument("--pitch", "-p", action="store_true")
    _ = flight_bench.add_argument("--yaw", "-y", action="store_true")
    _ = flight_bench.add_argument("--throttle", "-t", action="store_true")
    _ = flight_bench.add_argument("--graph-pids", "-gp", action="store_true")

    _ = flight_bench.add_argument("--range", "-g", dest="rang", type=float, default=30)
    _ = flight_bench.add_argument("--altitude", "-a", type=float)
    _ = flight_bench.add_argument("--speed", "-s", type=float)

    args = parser.parse_args()

    return Settings(
        **{k: v for k, v in args._get_kwargs() if k in Settings.__dict__}
    )

def graph_telemetry() -> None:
    conn: Client=  krpc.connect("graphing telemetry")
    vessel: Vessel | None = conn.space_center.active_vessel
    if vessel is None:
        print("You need to have an active vessel")
        return

    grapher: ValueGrapher = ValueGrapher(1000, cols=6)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, KRPCConstants(vessel))
    i = 0

    while True:
        telemetry = telemetry_provider.get_telemetry()

        if telemetry.sample_age != 0.0:
            continue
        
        i += 1

        dont_graph: tuple[str, ...] = ("time", "dt", "sample_age", "on_ground", "terrain_height", "gear_agl", "dynamic_pressure", "density", "mach", "mass", "available_thrust")

        for v in telemetry.__dict__:
            if v in dont_graph:
                continue
            grapher.add_point(v, (telemetry.time, telemetry.__dict__[v]))
        
        if i % 10 == 0:
            grapher.update()
        
class BenchSetpoints(Controller):
    settings: Settings

    def __init__(self, settings: Settings) -> None:
        super().__init__()
        self.settings = settings

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if self.settings.pitch:
            desired_state.pitch_angle = 0
        if self.settings.roll:
            desired_state.bank_angle = 0

class PidGrapher(Controller):
    settings: Settings
    grapher: ValueGrapher
    frames: int

    def __init__(self, settings: Settings) -> None:
        super().__init__()
        self.settings = settings
        self.grapher = ValueGrapher(1000, title="pids", cols=2)
        self.frames = 0

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        pairs: dict[str, tuple[float | None, float]] = {
            "pitch_angle": (desired_state.pitch_angle, telemetry_frame.pitch),
            "pitch_rate": (desired_state.pitch_rate, telemetry_frame.q),
            "bank_angle": (desired_state.bank_angle, telemetry_frame.roll),
            "roll_rate": (desired_state.roll_rate, telemetry_frame.p),
            "yaw_rate": (0.0 if self.settings.yaw else None, telemetry_frame.r),
            "speed": (desired_state.waypoint.speed if self.settings.throttle else None, telemetry_frame.tas),
        }

        for name, (commanded, actual) in pairs.items():
            if commanded is None:
                continue
            self.grapher.add_point(name, (telemetry_frame.time, commanded), "commanded")
            self.grapher.add_point(name, (telemetry_frame.time, actual), "actual")

        self.frames += 1
        if self.frames % 10 == 0:
            self.grapher.update()

def setup_autopilot(settings: Settings) -> None:
    conn: Client = krpc.connect("flight bench")
    vessel: Vessel | None = conn.space_center.active_vessel
    if vessel is None:
        print("You need to have an active vessel")
        return

    constants: KRPCConstants = KRPCConstants(vessel)
    telemetry_provider: KRPCTelemetryProvider = KRPCTelemetryProvider(conn, vessel, constants)
    constraints: AircraftConstraints = AircraftConstraints(
        min_speed=80, max_speed=250, stall_speed=70, max_gs=2.5, min_gs=-1, max_bank=30, max_pitch=20, min_pitch=-15
    )
    aircraft: Aircraft = Aircraft(telemetry_provider, KRPCControlProvider(vessel), constraints, MediumAirliner())

    angle_controllers: list[Controller] = []
    rate_controllers: list[Controller] = []
    if settings.pitch:
        angle_controllers.append(PitchAngle())
        rate_controllers.append(PitchRate())
    if settings.roll:
        angle_controllers.append(BankAngle())
        rate_controllers.append(RollRate())
    if settings.yaw:
        rate_controllers.append(YawDamper())
    if settings.throttle:
        rate_controllers.append(Speed(constants))

    layers: list[Layer] = [Layer([BenchSetpoints(settings)]), Layer(angle_controllers), Layer(rate_controllers)]
    if settings.graph_pids:
        layers.append(Layer([PidGrapher(settings)]))

    autopilot: WaypointAutoPilot = WaypointAutoPilot(aircraft, constants, layers)

    telemetry: TelemetryFrame = telemetry_provider.get_telemetry()
    _ = autopilot.set_waypoint(Waypoint(
        latitude=telemetry.latitude,
        longitude=telemetry.longitude,
        altitude=telemetry.altitude_msl if settings.altitude is None else settings.altitude,
        speed=telemetry.tas if settings.speed is None else settings.speed,
        heading=telemetry.heading,
    ))

    while True:
        if telemetry_provider.get_telemetry().sample_age != 0.0:
            continue

        autopilot.update()

def main() -> None:
    settings: Settings = get_arguments()

    if settings.command == "flight_bench":
        setup_autopilot(settings)

    if settings.graph_telemetry:
        graph_telemetry()

if __name__ == "__main__":
    main()