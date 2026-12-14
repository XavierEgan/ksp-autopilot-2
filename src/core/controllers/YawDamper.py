from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState


class YawDamper(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        error = (desired_state.yaw_rate or 0.0) - telemetry_frame.r
        control = tuned_controllers.yaw_damper_pid.update(error, telemetry_frame)
        control_provider.set_yaw(control)
