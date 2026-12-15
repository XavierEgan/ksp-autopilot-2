from typing import override

from core.Aircraft import TunedControllers
from core.ControlProvider import ControlProvider
from core.kmath import clamp_angle
from core.TelemetryProvider import TelemetryFrame
from core.Layer import Controller, DesiredState


class Heading(Controller):
    @override
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        if desired_state.heading is None:
            raise ValueError

        if telemetry_frame.on_ground:
            desired_state.bank_angle = 0
            return

        error = clamp_angle(-180, 180, desired_state.heading - telemetry_frame.track)
        desired_state.bank_angle = tuned_controllers.heading_pid.update(error, telemetry_frame)
