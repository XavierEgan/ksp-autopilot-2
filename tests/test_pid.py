from math import pi, sin
from types import SimpleNamespace
from typing import cast

import pytest
from core.kmath import PID
from core.TelemetryProvider import TelemetryFrame


def peak_output(d_tau: float, hz: float) -> float:
    dt: float = 0.02
    pid: PID = PID(kd=0.01, d_tau=d_tau)
    frame: TelemetryFrame = cast(TelemetryFrame, SimpleNamespace(dt=dt))
    outputs: list[float] = [pid.update(sin(2 * pi * hz * i * dt), frame) for i in range(500)]
    return max(abs(o) for o in outputs[250:])

def test_d_filter_attenuates_flex_frequency() -> None:
    assert peak_output(0.08, 4.5) < 0.4 * peak_output(1e-9, 4.5)

def test_d_filter_passes_slow_motion() -> None:
    assert peak_output(0.08, 0.3) > 0.9 * peak_output(1e-9, 0.3)

def test_from_zn_matches_classic_rules() -> None:
    pid: PID = PID.from_zn(ku=2.0, tu=0.5, output_scale=5)
    assert (pid.kp, pid.ki, pid.kd, pid.kw, pid.output_scale) == pytest.approx((1.2, 4.8, 0.075, 8.0, 5))

    pi_only: PID = PID.from_zn(ku=2.0, tu=0.5, rule="pi")
    assert (pi_only.kp, pi_only.ki, pi_only.kd) == pytest.approx((0.9, 2.16, 0.0))
