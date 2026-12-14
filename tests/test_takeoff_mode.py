from dataclasses import fields, replace
from types import SimpleNamespace
from unittest.mock import Mock

from core.Aircraft import Aircraft, AircraftConstraints
from core.Constants import Constants
from core.controllers.Centerline import Centerline
from core.kmath import PID, Waypoint
from core.Layer import Controller, DesiredState, Layer
from core.TakeoffMode import CLIMB_PITCH, TakeoffMode
from core.TelemetryProvider import TelemetryFrame, TelemetryProvider


class KerbinConstants(Constants):
    gravity = 9.81
    radius = 600000

class FakeTelemetry(TelemetryProvider):
    frame: TelemetryFrame

    def __init__(self) -> None:
        self.frame = TelemetryFrame(**{f.name: 0 for f in fields(TelemetryFrame)})

    def get_telemetry(self) -> TelemetryFrame:
        return self.frame

class Capture(Controller):
    desired_state: DesiredState | None = None

    def update(self, telemetry_frame, desired_state, control_provider, tuned_controllers) -> None:
        self.desired_state = desired_state


def make_mode() -> tuple[TakeoffMode, FakeTelemetry, Capture, Mock]:
    telemetry: FakeTelemetry = FakeTelemetry()
    telemetry.frame = replace(telemetry.frame, on_ground=True, pitch=2, heading=90)
    controls: Mock = Mock()
    capture: Capture = Capture()
    constraints: AircraftConstraints = AircraftConstraints(0, 0, 70, 0, 0, 30, 20, 0)
    mode: TakeoffMode = TakeoffMode(Aircraft(telemetry, controls, constraints, None), KerbinConstants(), [Layer([capture])], 1000)
    mode.start()
    return mode, telemetry, capture, controls

def test_start_releases_brakes_and_starts_engines() -> None:
    _, _, _, controls = make_mode()

    controls.activate_engines.assert_called_once()
    controls.retract_airbrakes.assert_called_once()

def test_holds_attitude_before_rotate_speed() -> None:
    mode, _, capture, _ = make_mode()
    mode.update()

    assert capture.desired_state.pitch_angle == 2
    assert capture.desired_state.bank_angle == 0
    assert capture.desired_state.waypoint.heading == 90

def test_rotates_at_rotate_speed_and_stays_rotated() -> None:
    mode, telemetry, capture, _ = make_mode()
    telemetry.frame = replace(telemetry.frame, tas=80)
    mode.update()
    telemetry.frame = replace(telemetry.frame, tas=60)
    mode.update()

    assert capture.desired_state.pitch_angle == CLIMB_PITCH

def test_at_altitude_once_climbed() -> None:
    mode, telemetry, _, _ = make_mode()
    mode.update()
    assert not mode.at_altitude()

    telemetry.frame = replace(telemetry.frame, altitude_msl=1000)
    mode.update()
    assert mode.at_altitude()

def run_centerline(**frame) -> DesiredState:
    telemetry_frame: TelemetryFrame = replace(FakeTelemetry().frame, dt=0.1, **frame)
    desired_state: DesiredState = DesiredState(waypoint=Waypoint(0, 0, 1000, 90, 0))
    tuned = SimpleNamespace(centerline_pid=PID(kp=1, output_scale=5))
    Centerline(KerbinConstants()).update(telemetry_frame, desired_state, None, tuned)
    return desired_state

def test_centerline_steers_left_when_right_of_line() -> None:
    assert run_centerline(on_ground=True, longitude=0.001).yaw_rate < 0

def test_centerline_steers_right_when_pointing_left() -> None:
    assert run_centerline(on_ground=True, heading=-5).yaw_rate > 0

def test_centerline_does_nothing_airborne() -> None:
    assert run_centerline(on_ground=False, longitude=0.001).yaw_rate is None
