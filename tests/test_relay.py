from collections import deque
from types import SimpleNamespace
from typing import cast

import pytest
from core.kmath import Relay
from core.TelemetryProvider import TelemetryFrame


def run_delayed_integrator(disturbance: float) -> Relay:
    dt: float = 0.001
    delay: float = 0.25
    relay: Relay = Relay(amplitude=1, hysteresis=1e-6)
    frame: TelemetryFrame = cast(TelemetryFrame, SimpleNamespace(dt=dt))
    pending: deque[float] = deque([0.0] * int(delay / dt))
    y: float = 0.0

    for _ in range(int(20 / dt)):
        pending.append(relay.update(-y, frame))
        y += (pending.popleft() + disturbance) * dt

    return relay

def test_period_and_amplitude() -> None:
    relay: Relay = run_delayed_integrator(0.0)
    period, amplitude, scale = relay.cycles[-1]

    assert period == pytest.approx(1.0, abs=0.01)
    assert amplitude == pytest.approx(0.25, abs=0.01)
    assert scale == pytest.approx(1.0)

def test_bias_cancels_disturbance() -> None:
    relay: Relay = run_delayed_integrator(0.3)

    assert relay.bias == pytest.approx(-0.3, abs=0.02)
    assert relay.cycles[-1][0] == pytest.approx(1.0, abs=0.02)
