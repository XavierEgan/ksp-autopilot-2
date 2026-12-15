from dataclasses import replace
from types import SimpleNamespace

from core.controllers.Altitude import Altitude
from core.kmath import PID, Waypoint
from core.Layer import DesiredState
from test_takeoff_mode import FakeTelemetry

TUNED = SimpleNamespace(altitude_pid=PID(kp=0.02, output_scale=8))


def pitch_for(**frame) -> float:
    desired_state: DesiredState = DesiredState(waypoint=Waypoint(0, 0, 1000, 100, 90))
    Altitude().update(replace(FakeTelemetry().frame, dt=0.1, **frame), desired_state, None, TUNED)
    return desired_state.pitch_angle

def test_level_at_target_climbs_below_descends_above() -> None:
    assert pitch_for(altitude_msl=1000) == 0
    assert pitch_for(altitude_msl=900) > 0
    assert pitch_for(altitude_msl=1100) < 0

def test_adds_angle_of_attack_and_caps_flight_path_angle() -> None:
    assert pitch_for(altitude_msl=1000, pitch=4, flight_path_angle=1) == 3
    assert pitch_for(altitude_msl=0) == 8

def test_filters_angle_of_attack() -> None:
    altitude: Altitude = Altitude()
    frame = replace(FakeTelemetry().frame, dt=0.1, altitude_msl=1000, pitch=4, flight_path_angle=1)
    pitches: list[float] = []
    for time, pitch in ((0, 4), (0.1, 9)):
        desired_state: DesiredState = DesiredState(waypoint=Waypoint(0, 0, 1000, 100, 90))
        altitude.update(replace(frame, time=time, pitch=pitch), desired_state, None, TUNED)
        pitches.append(desired_state.pitch_angle)

    assert pitches[0] == 3
    assert 3 < pitches[1] < 4
