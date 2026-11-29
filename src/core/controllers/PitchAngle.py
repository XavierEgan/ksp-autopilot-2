from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState


class PitchAngle(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if desired_state.pitch_angle is None:
            raise ValueError
        
        error = desired_state.pitch_angle - telemetry_frame.pitch
        desired_state.pitch_rate = tuned_controllers.pitch_angle_pid.update(error, telemetry_frame.dt)
