from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState


class RollRate(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if desired_state.roll_rate is None:
            raise ValueError
        
        error = desired_state.roll_rate - telemetry_frame.p
        control = tuned_controllers.roll_rate_pid.update(error, telemetry_frame.dt)
        control_provider.set_roll(control)
