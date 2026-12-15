from typing import override

from core.Aircraft import TunedControllers
from core.Constants import Constants
from core.ControlProvider import ControlProvider
from core.kmath import track_errors
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState


class Localizer(Controller):
    constants: Constants

    def __init__(self, constants: Constants) -> None:
        super().__init__()
        self.constants = constants

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        _, cross = track_errors(self.constants, telemetry_frame.latitude, telemetry_frame.longitude, desired_state.waypoint)
        desired_state.heading = desired_state.waypoint.heading + tuned_controllers.localizer_pid.update(-cross, telemetry_frame)
