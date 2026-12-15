from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

from core.Aircraft import Aircraft, AircraftConstraints
from core.controllers.Glideslope import Glideslope
from core.controllers.Heading import Heading
from core.controllers.Localizer import Localizer
from core.kmath import PID, Waypoint
from core.LandingMode import APPROACH_SPEED_FACTOR, LandingMode
from core.Layer import DesiredState, Layer
from core.TelemetryProvider import TelemetryFrame
from test_takeoff_mode import Capture, FakeTelemetry, KerbinConstants

RUNWAY: Waypoint = Waypoint(0, 0, 100, 0, 90)
TUNED = SimpleNamespace(localizer_pid=PID(kp=0.01, output_scale=30), glideslope_pid=PID(kp=0.1, output_scale=3), heading_pid=PID(kp=0.1, output_scale=25))


def make_mode() -> tuple[LandingMode, FakeTelemetry, Capture, Mock]:
    telemetry: FakeTelemetry = FakeTelemetry()
    telemetry.frame = replace(telemetry.frame, gear_agl=500, tas=90, longitude=-0.1)
    controls: Mock = Mock()
    capture: Capture = Capture()
    constraints: AircraftConstraints = AircraftConstraints(0, 0, 70, 0, 0, 30, 20, 0)
    mode: LandingMode = LandingMode(Aircraft(telemetry, controls, constraints, None), KerbinConstants(), [Layer([capture])])
    mode.start(RUNWAY)
    return mode, telemetry, capture, controls

def test_start_deploys_gear() -> None:
    _, _, _, controls = make_mode()
    controls.deploy_gear.assert_called_once()

def test_approach_speed_then_idle_in_flare() -> None:
    mode, telemetry, capture, _ = make_mode()
    mode.update()
    assert capture.desired_state.waypoint.speed == APPROACH_SPEED_FACTOR * 70

    telemetry.frame = replace(telemetry.frame, gear_agl=5)
    mode.update()
    telemetry.frame = replace(telemetry.frame, gear_agl=30)
    mode.update()
    assert capture.desired_state.waypoint.speed == 0

def test_brakes_on_touchdown_and_stops() -> None:
    mode, telemetry, _, controls = make_mode()
    telemetry.frame = replace(telemetry.frame, on_ground=True, gear_agl=0)
    mode.update()
    mode.update()
    controls.deploy_airbrakes.assert_called_once()
    assert not mode.stopped()

    telemetry.frame = replace(telemetry.frame, tas=0.5)
    mode.update()
    assert mode.stopped()

def run(controller, desired_state: DesiredState | None = None, **frame) -> DesiredState:
    desired_state = desired_state or DesiredState(waypoint=RUNWAY)
    controller.update(replace(FakeTelemetry().frame, dt=0.1, **frame), desired_state, None, TUNED)
    return desired_state

def test_localizer_points_down_runway_when_on_centerline() -> None:
    assert abs(run(Localizer(KerbinConstants()), longitude=-0.1).heading - 90) < 1e-6

def test_localizer_offsets_heading_toward_centerline() -> None:
    assert run(Localizer(KerbinConstants()), longitude=-0.1, latitude=0.01).heading > 90
    assert run(Localizer(KerbinConstants()), longitude=-0.1, latitude=-0.01).heading < 90

def test_glideslope_descends_on_slope_and_pitches_down_when_high() -> None:
    on_slope = run(Glideslope(KerbinConstants()), longitude=-0.1, altitude_msl=100 + 0.1 * 600000 * 0.01745 * 0.0524 + 4, altitude_agl=504, gear_agl=500)
    assert abs(on_slope.pitch_angle + 3) < 0.1
    assert run(Glideslope(KerbinConstants()), longitude=-0.1, altitude_msl=2000, gear_agl=500).pitch_angle < on_slope.pitch_angle

def test_glideslope_adds_angle_of_attack_and_flares() -> None:
    flare = run(Glideslope(KerbinConstants()), gear_agl=1, pitch=5, flight_path_angle=-2)
    assert flare.pitch_angle == -0.5 + 7

def test_heading_banks_toward_heading_and_levels_on_ground() -> None:
    assert run(Heading(), DesiredState(waypoint=RUNWAY, heading=100), track=90).bank_angle > 0
    assert run(Heading(), DesiredState(waypoint=RUNWAY, heading=80), track=90).bank_angle < 0
    assert run(Heading(), DesiredState(waypoint=RUNWAY, heading=100), track=90, on_ground=True).bank_angle == 0
