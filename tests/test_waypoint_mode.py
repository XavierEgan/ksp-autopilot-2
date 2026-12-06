from dataclasses import fields, replace

from core.Aircraft import Aircraft, AircraftConstraints
from core.Constants import Constants
from core.kmath import Waypoint
from core.TelemetryProvider import TelemetryFrame, TelemetryProvider
from core.WaypointMode import WaypointMode


class KerbinConstants(Constants):
    gravity = 9.81
    radius = 600000

class FakeTelemetry(TelemetryProvider):
    frame: TelemetryFrame

    def __init__(self) -> None:
        self.frame = TelemetryFrame(**{f.name: 0 for f in fields(TelemetryFrame)})

    def get_telemetry(self) -> TelemetryFrame:
        return self.frame

WAYPOINT: Waypoint = Waypoint(latitude=0, longitude=0, altitude=1000, speed=100, heading=0)


def make_mode() -> tuple[WaypointMode, FakeTelemetry]:
    telemetry: FakeTelemetry = FakeTelemetry()
    constraints: AircraftConstraints = AircraftConstraints(0, 0, 0, 0, 0, 30, 0, 0)
    mode: WaypointMode = WaypointMode(Aircraft(telemetry, None, constraints, None), KerbinConstants(), [])
    telemetry.frame = replace(telemetry.frame, latitude=-0.1, altitude_msl=1000, tas=100, track=0)
    mode.set_waypoint(WAYPOINT)
    return mode, telemetry

def test_neither_before_crossing() -> None:
    mode, _ = make_mode()
    mode.update()

    assert not mode.at_waypoint()
    assert not mode.missed_waypoint()

def test_reached_when_crossing_within_tolerance() -> None:
    mode, telemetry = make_mode()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    mode.update()

    assert mode.at_waypoint()
    assert not mode.missed_waypoint()

def test_missed_when_crossing_at_wrong_altitude() -> None:
    mode, telemetry = make_mode()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001, altitude_msl=2000)
    mode.update()

    assert mode.missed_waypoint()
    assert not mode.at_waypoint()

def test_result_is_kept_after_crossing() -> None:
    mode, telemetry = make_mode()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    mode.update()
    telemetry.frame = replace(telemetry.frame, latitude=0.05, altitude_msl=2000)
    mode.update()

    assert mode.at_waypoint()

def test_new_waypoint_resets_result() -> None:
    mode, telemetry = make_mode()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    mode.update()
    telemetry.frame = replace(telemetry.frame, latitude=-0.1)
    mode.set_waypoint(WAYPOINT)

    assert not mode.at_waypoint()
    assert not mode.missed_waypoint()

def test_lead_radii_checks_before_crossing() -> None:
    mode, telemetry = make_mode()
    mode.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    mode.update()

    assert not mode.at_waypoint()

    telemetry.frame = replace(telemetry.frame, latitude=-0.005)
    mode.update()

    assert mode.at_waypoint()

def test_not_missed_inside_lead_until_past() -> None:
    mode, telemetry = make_mode()
    mode.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    telemetry.frame = replace(telemetry.frame, latitude=-0.005, altitude_msl=2000)
    mode.update()

    assert not mode.missed_waypoint()

    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    mode.update()

    assert mode.missed_waypoint()

def test_reached_if_fixed_inside_lead() -> None:
    mode, telemetry = make_mode()
    mode.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    telemetry.frame = replace(telemetry.frame, latitude=-0.005, altitude_msl=2000)
    mode.update()
    telemetry.frame = replace(telemetry.frame, latitude=-0.004, altitude_msl=1000)
    mode.update()

    assert mode.at_waypoint()
