

from dataclasses import dataclass
from core.ControlProvider import ControlProvider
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

class Aircraft:
    telemetry_provider: TelemetryProvider
    control_provider: ControlProvider
    constraints: AircraftConstraints

    def __init__(self, telemetry_provider: TelemetryProvider, control_provider: ControlProvider, constraints: AircraftConstraints) -> None:
        self.telemetry_provider = telemetry_provider
        self.control_provider = control_provider
        self.constraints = constraints