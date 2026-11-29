from math import radians, sin
from typing import override

from core.Aircraft import TunedControllers
from core.Constants import Constants
from core.ControlProvider import ControlProvider
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState


class Speed(Controller):
    constants: Constants

    def __init__(self, constants: Constants) -> None:
        super().__init__()
        self.constants = constants

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if telemetry_frame.available_thrust <= 0:
            return

        climb_force: float = telemetry_frame.mass * self.constants.gravity * sin(radians(telemetry_frame.flight_path_angle))
        feedforward: float = (telemetry_frame.drag + climb_force) / telemetry_frame.available_thrust

        error = desired_state.waypoint.speed - telemetry_frame.tas
        trim = tuned_controllers.speed_pid.update(error, telemetry_frame)
        control_provider.set_throttle(max(0.0, min(1.0, feedforward + trim)))
