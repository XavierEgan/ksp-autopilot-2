from abc import ABC, abstractmethod
from dataclasses import dataclass

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.kmath import Waypoint
from core.Logger import Logger
from core.TelemetryProvider import TelemetryFrame


@dataclass
class DesiredState:
    waypoint: Waypoint

    heading: float | None = None
    altitude: float | None = None

    pitch_angle: float | None = None
    bank_angle: float | None = None

    pitch_rate: float | None = None
    roll_rate: float | None = None
    yaw_rate: float | None = None

class Controller(ABC):
    logger: Logger

    def __init__(self) -> None:
        self.logger = Logger(type(self).__name__)

    @abstractmethod
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        pass

class Layer:
    controllers: list[Controller]
    logger: Logger

    def __init__(self, controllers: list[Controller]) -> None:
        self.controllers = controllers
        self.logger = Logger(type(self).__name__)

    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        for controller in self.controllers:
            controller.update(telemetry_frame, desired_state, control_provider, tuned_controllers)
