

from abc import ABC, abstractmethod
from typing import override
from krpc.connection import Connection
from krpc.services.spacecenter import (
    Vessel
)

class ControlProvider(ABC):
    @abstractmethod
    def set_pitch(self, value: float) -> None: pass

    @abstractmethod
    def set_roll(self, value: float) -> None: pass

    @abstractmethod
    def set_yaw(self, value: float) -> None: pass

    @abstractmethod
    def set_throttle(self, value: float) -> None: pass

    @abstractmethod
    def deploy_gear(self) -> None: pass

    @abstractmethod
    def retract_gear(self) -> None: pass

    @abstractmethod
    def deploy_airbrakes(self) -> None: pass

    @abstractmethod
    def retract_airbrakes(self) -> None: pass

class KRPCControlProvider(ControlProvider):
    conn: Connection
    vessel: Vessel
    
    def __init__(self, conn: Connection, vessel: Vessel) -> None:
        self.conn = conn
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
