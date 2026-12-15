from abc import ABC, abstractmethod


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
    def activate_engines(self) -> None: pass

    @abstractmethod
    def deploy_gear(self) -> None: pass

    @abstractmethod
    def retract_gear(self) -> None: pass

    @abstractmethod
    def deploy_airbrakes(self) -> None: pass

    @abstractmethod
    def retract_airbrakes(self) -> None: pass

    @abstractmethod
    def deploy_flaps(self) -> None: pass

    @abstractmethod
    def retract_flaps(self) -> None: pass