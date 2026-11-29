from dataclasses import dataclass
from math import cos, radians, sin, tan

from core.Constants import Constants


def clamp_angle(min: float, max: float, angle: float) -> float:
    if abs(min - max) != 360:
        raise ValueError("clamp_angle needs 360deg to clamp")
    
    if angle > max: return angle - 360
    elif angle < min: return angle + 360
    else: return angle

class Derivative:
    prev: tuple[float, float] | None
    def __init__(self) -> None:
        self.prev = None
    
    def __call__(self, pc: tuple[float, float]) -> float:
        if self.prev == None:
            self.prev = pc
            return 0.0

        dy: float = pc[1] - self.prev[1]
        dt: float = pc[0] - self.prev[0]
        if dt == 0:
            return 0.0

        self.prev = pc

        return dy/dt

class LowPass:
    prev: tuple[float, float] | None
    def __init__(self, tau: float) -> None:
        self.tau: float = tau
        self.prev = None

    def __call__(self, pc: tuple[float, float]) -> float:
        if self.prev is None:
            self.prev = pc
            return pc[1]

        dt: float = pc[0] - self.prev[0]
        alpha: float = dt / (self.tau + dt)
        y: float = self.prev[1] + alpha * (pc[1] - self.prev[1])

        self.prev = (pc[0], y)

        return y

class PID:
    kp: float
    kd: float
    ki: float
    kw: float

    wind: float
    time: float
    derivative: Derivative

    def __init__(self, kp: float, kd: float, ki: float, kw: float) -> None:
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.kw = kw

        self.wind = 0.0
        self.time = 0.0
        self.derivative = Derivative()

    def update(self, error: float, dt: float) -> float:
        self.wind = max(-self.kw, min(self.kw, self.wind + error * dt))
        self.time += dt

        return self.kp * error + self.ki * self.wind + self.kd * self.derivative((self.time, error))


@dataclass
class Waypoint:
    latitude: float
    longitude: float
    altitude: float
    speed: float
    heading: float
    lead_radii: float = 0

def turn_radius(constants: Constants, tas: float, max_bank: float) -> float:
    return tas**2 / (constants.gravity * tan(radians(max_bank)))

def track_errors(constants: Constants, latitude: float, longitude: float, waypoint: Waypoint) -> tuple[float, float]:
    east: float = constants.radius * radians(clamp_angle(-180, 180, longitude - waypoint.longitude)) * cos(radians(waypoint.latitude))
    north: float = constants.radius * radians(latitude - waypoint.latitude)
    h: float = radians(waypoint.heading)

    along: float = -(east * sin(h) + north * cos(h))
    cross: float = east * cos(h) - north * sin(h)

    return along, cross
