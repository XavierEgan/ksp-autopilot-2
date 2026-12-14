from typing import override

from core.Aircraft import TunedControllers
from core.Constants import Constants
from core.ControlProvider import ControlProvider
from core.kmath import clamp_angle, track_errors
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState

INTERCEPT_GAIN: float = 1
MAX_INTERCEPT_ANGLE: float = 10


class Centerline(Controller):
    constants: Constants

    def __init__(self, constants: Constants) -> None:
        super().__init__()
        self.constants = constants

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if not telemetry_frame.on_ground:
            return

        _, cross = track_errors(self.constants, telemetry_frame.latitude, telemetry_frame.longitude, desired_state.waypoint)
        intercept: float = max(-MAX_INTERCEPT_ANGLE, min(MAX_INTERCEPT_ANGLE, INTERCEPT_GAIN * cross))
        error: float = clamp_angle(-180, 180, desired_state.waypoint.heading - intercept - telemetry_frame.heading)
        desired_state.yaw_rate = tuned_controllers.centerline_pid.update(error, telemetry_frame)
