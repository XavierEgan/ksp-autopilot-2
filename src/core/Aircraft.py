

from abc import ABC
from dataclasses import dataclass
from core.ControlProvider import ControlProvider
from core.kmath import PID, ScaledPID
from core.TelemetryProvider import TelemetryProvider

@dataclass
class AircraftConstraints:
    min_speed: float
    max_speed: float
    stall_speed: float
    max_gs: float
    min_gs: float
    max_bank: float
    max_pitch: float
    min_pitch: float

class TunedControllers(ABC):
    pitch_rate_pid: PID | ScaledPID
    roll_rate_pid: PID | ScaledPID
    yaw_damper_pid: PID | ScaledPID
    centerline_pid: PID | ScaledPID
    localizer_pid: PID | ScaledPID
    glideslope_pid: PID | ScaledPID
    heading_pid: PID | ScaledPID
    altitude_pid: PID | ScaledPID

    pitch_angle_pid: PID | ScaledPID
    bank_angle_pid: PID | ScaledPID

    speed_pid: PID | ScaledPID

class Aircraft:
    telemetry_provider: TelemetryProvider
    control_provider: ControlProvider
    constraints: AircraftConstraints
    tuned_controllers: TunedControllers

    def __init__(self, telemetry_provider: TelemetryProvider, control_provider: ControlProvider, constraints: AircraftConstraints, tuned_controllers: TunedControllers) -> None:
        self.telemetry_provider = telemetry_provider
        self.control_provider = control_provider
        self.constraints = constraints
        self.tuned_controllers = tuned_controllers