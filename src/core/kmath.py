from dataclasses import dataclass
from math import cos, radians, sin, tan
from typing import Literal, Self, override

from core.Constants import Constants
from core.TelemetryProvider import TelemetryFrame

MAX_GAIN_SCALE: float = 4
D_FILTER_TAU: float = 0.08
AOA_FILTER_TAU: float = 2.5
ZN_RULES: dict[str, tuple[float, float, float]] = {"pid": (0.6, 2.0, 0.125), "pi": (0.45, 1.2, 0.0)}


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

    output_scale: float

    integral: float
    time: float
    derivative: Derivative
    d_filter: LowPass

    def __init__(self, kp: float = 0.0, kd: float = 0.0, ki: float = 0.0, kw: float = 0.0, output_scale: float = 1.0, d_tau: float = D_FILTER_TAU) -> None:
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.kw = kw
        self.output_scale = output_scale

        self.integral = 0.0
        self.time = 0.0
        self.derivative = Derivative()
        self.d_filter = LowPass(d_tau)

    @classmethod
    def from_zn(cls, ku: float, tu: float, rule: Literal["pid", "pi"] = "pid", output_scale: float = 1.0) -> Self:
        kp_ratio, ki_ratio, kd_ratio = ZN_RULES[rule]
        kp: float = kp_ratio * ku
        return cls(kp=kp, ki=kp * ki_ratio / tu, kd=kp * kd_ratio * tu, kw=4 / tu, output_scale=output_scale)

    def update(self, error: float, telemetry_frame: TelemetryFrame, scale: float = 1.0) -> float:
        self.time += telemetry_frame.dt

        unsaturated: float = scale * (self.kp * error + self.integral + self.kd * self.d_filter((self.time, self.derivative((self.time, error)))))
        output: float = max(-1.0, min(1.0, unsaturated))
        self.integral += (self.ki * error + self.kw * (output - unsaturated) / scale) * telemetry_frame.dt

        return output * self.output_scale

class ScaledPID:
    pid: PID
    reference_dynamic_pressure: float

    def __init__(self, pid: PID, reference_dynamic_pressure: float) -> None:
        self.pid = pid
        self.reference_dynamic_pressure = reference_dynamic_pressure

    def update(self, error: float, telemetry_frame: TelemetryFrame) -> float:
        scale: float = min(MAX_GAIN_SCALE, self.reference_dynamic_pressure / max(telemetry_frame.dynamic_pressure, 1e-9))
        return self.pid.update(error, telemetry_frame, scale)

class Relay(PID):
    amplitude: float
    hysteresis: float
    bias: float
    high: bool
    rise_time: float | None
    cycle_min: float
    cycle_max: float
    cycle_output: float
    cycle_scale: float
    cycles: list[tuple[float, float, float]]

    def __init__(self, amplitude: float, hysteresis: float, output_scale: float = 1.0) -> None:
        super().__init__(output_scale=output_scale)
        self.amplitude = amplitude
        self.hysteresis = hysteresis
        self.bias = 0.0
        self.high = False
        self.rise_time = None
        self.cycles = []
        self.reset_cycle()

    def reset_cycle(self) -> None:
        self.cycle_min = float("inf")
        self.cycle_max = float("-inf")
        self.cycle_output = 0.0
        self.cycle_scale = 0.0

    @override
    def update(self, error: float, telemetry_frame: TelemetryFrame, scale: float = 1.0) -> float:
        self.time += telemetry_frame.dt

        if not self.high and error > self.hysteresis:
            self.high = True
            if self.rise_time is not None:
                period: float = self.time - self.rise_time
                self.cycles.append((period, (self.cycle_max - self.cycle_min) / 2, self.cycle_scale / period))
                self.bias = self.cycle_output / period
            self.rise_time = self.time
            self.reset_cycle()
        elif self.high and error < -self.hysteresis:
            self.high = False

        output: float = self.bias + (self.amplitude if self.high else -self.amplitude)
        self.cycle_min = min(self.cycle_min, error)
        self.cycle_max = max(self.cycle_max, error)
        self.cycle_output += output * telemetry_frame.dt
        self.cycle_scale += scale * telemetry_frame.dt
        return output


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
