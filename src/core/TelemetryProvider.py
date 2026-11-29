from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class TelemetryFrame:
    time: float
    dt: float
    sample_age: float

    on_ground: bool

    latitude: float
    longitude: float
    altitude_msl: float
    altitude_agl: float
    terrain_height: float
    gear_agl: float

    pitch: float
    roll: float
    heading: float
    p: float
    q: float
    r: float

    tas: float
    vertical_speed: float
    track: float
    flight_path_angle: float
    tas_dot: float

    dynamic_pressure: float
    density: float
    mach: float
    angle_of_attack: float
    sideslip: float
    load_factor: float

    mass: float
    thrust: float
    available_thrust: float
    drag: float

    spec_energy: float
    spec_energy_rate: float
    energy_balance: float
    energy_balance_rate: float

    fuel: float


class TelemetryProvider(ABC):
    @abstractmethod
    def get_telemetry(self) -> TelemetryFrame: ...