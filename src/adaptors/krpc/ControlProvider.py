from typing import override
from krpc.services.spacecenter import (
    Vessel
)
from core.ControlProvider import ControlProvider

class KRPCControlProvider(ControlProvider):
    vessel: Vessel
    
    def __init__(self, vessel: Vessel) -> None:
        self.vessel = vessel
    
    @override
    def set_pitch(self, value: float) -> None:
        self.vessel.control.pitch = value
    
    @override
    def set_roll(self, value: float) -> None:
        self.vessel.control.roll = value

    @override
    def set_yaw(self, value: float) -> None:
        self.vessel.control.yaw = value

    @override
    def set_throttle(self, value: float) -> None:
        self.vessel.control.throttle = value

    @override
    def activate_engines(self) -> None:
        _ = self.vessel.control.activate_next_stage()

    @override
    def deploy_gear(self) -> None:
        self.vessel.control.gear = True

    @override
    def retract_gear(self) -> None:
        self.vessel.control.gear = False

    @override
    def deploy_airbrakes(self) -> None:
        self.vessel.control.brakes = True

    @override
    def retract_airbrakes(self) -> None:
        self.vessel.control.brakes = False

    @override
    def deploy_flaps(self) -> None:
        self.vessel.control.set_action_group(1, True)

    @override
    def retract_flaps(self) -> None:
        self.vessel.control.set_action_group(1, False)