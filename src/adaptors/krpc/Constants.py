from typing import override

from krpc.services.spacecenter import Vessel

from core.Constants import Constants


class KRPCConstants(Constants):
    def __init__(self, vessel: Vessel) -> None:
        body = vessel.orbit.body
        self._gravity: float = body.surface_gravity
        self._radius: float = body.equatorial_radius

    @property
    @override
    def gravity(self) -> float:
        return self._gravity

    @property
    @override
    def radius(self) -> float:
        return self._radius
