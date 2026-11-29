from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState


class PitchRate(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if desired_state.pitch_rate is None:
            raise ValueError
        
        error = desired_state.pitch_rate - telemetry_frame.q
        control = tuned_controllers.pitch_rate_pid.update(error, telemetry_frame.dt)
        control_provider.set_pitch(control)
        