from abc import ABC, abstractmethod


class Constants(ABC):
    @property
    @abstractmethod
    def gravity(self) -> float: ...

    @property
    @abstractmethod
    def radius(self) -> float: ...
