from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.kmath import clamp_angle
from core.TelemetryProvider import TelemetryFrame
from core.WaypointAutoPilot import Controller, DesiredState


class BankAngle(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if desired_state.bank_angle is None:
            raise ValueError
        
        error = clamp_angle(-180, 180, desired_state.bank_angle - telemetry_frame.roll)
        desired_state.roll_rate = tuned_controllers.bank_angle_pid.update(error, telemetry_frame.dt)
