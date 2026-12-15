from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.kmath import AOA_FILTER_TAU, LowPass
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState


class Altitude(Controller):
    angle_of_attack_filter: LowPass

    def __init__(self) -> None:
        super().__init__()
        self.angle_of_attack_filter = LowPass(AOA_FILTER_TAU)

    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        error: float = desired_state.waypoint.altitude - telemetry_frame.altitude_msl
        flight_path_angle: float = tuned_controllers.altitude_pid.update(error, telemetry_frame)
        angle_of_attack: float = self.angle_of_attack_filter((telemetry_frame.time, telemetry_frame.pitch - telemetry_frame.flight_path_angle))
        desired_state.pitch_angle = flight_path_angle + angle_of_attack
