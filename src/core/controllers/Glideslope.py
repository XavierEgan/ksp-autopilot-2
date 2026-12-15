from math import radians, tan
from typing import override

from core.Aircraft import TunedControllers
from core.Constants import Constants
from core.ControlProvider import ControlProvider
from core.kmath import AOA_FILTER_TAU, LowPass, track_errors
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState

GLIDESLOPE: float = 3
FLARE_HEIGHT: float = 15
MIN_FLARE_ANGLE: float = 0.5


class Glideslope(Controller):
    constants: Constants
    angle_of_attack_filter: LowPass

    def __init__(self, constants: Constants) -> None:
        super().__init__()
        self.constants = constants
        self.angle_of_attack_filter = LowPass(AOA_FILTER_TAU)

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if telemetry_frame.on_ground:
            desired_state.pitch_angle = 0
            return

        if telemetry_frame.gear_agl < FLARE_HEIGHT:
            flight_path_angle: float = -max(MIN_FLARE_ANGLE, GLIDESLOPE * telemetry_frame.gear_agl / FLARE_HEIGHT)
        else:
            along, _ = track_errors(self.constants, telemetry_frame.latitude, telemetry_frame.longitude, desired_state.waypoint)
            wheel_altitude: float = telemetry_frame.altitude_msl - (telemetry_frame.altitude_agl - telemetry_frame.gear_agl)
            error: float = desired_state.waypoint.altitude + along * tan(radians(GLIDESLOPE)) - wheel_altitude
            flight_path_angle = -GLIDESLOPE + tuned_controllers.glideslope_pid.update(error, telemetry_frame)

        angle_of_attack: float = self.angle_of_attack_filter((telemetry_frame.time, telemetry_frame.pitch - telemetry_frame.flight_path_angle))
        desired_state.pitch_angle = flight_path_angle + angle_of_attack
