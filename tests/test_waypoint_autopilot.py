from dataclasses import fields, replace

from core.Aircraft import Aircraft, AircraftConstraints
from core.Constants import Constants
from core.kmath import Waypoint
from core.TelemetryProvider import TelemetryFrame, TelemetryProvider
from core.WaypointAutoPilot import WaypointAutoPilot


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


def make_autopilot() -> tuple[WaypointAutoPilot, FakeTelemetry]:
    telemetry: FakeTelemetry = FakeTelemetry()
    constraints: AircraftConstraints = AircraftConstraints(0, 0, 0, 0, 0, 30, 0, 0)
    autopilot: WaypointAutoPilot = WaypointAutoPilot(Aircraft(telemetry, None, constraints, None), KerbinConstants(), [])
    telemetry.frame = replace(telemetry.frame, latitude=-0.1, altitude_msl=1000, tas=100, track=0)
    autopilot.set_waypoint(WAYPOINT)
    return autopilot, telemetry

def test_neither_before_crossing() -> None:
    autopilot, _ = make_autopilot()
    autopilot.update()

    assert not autopilot.at_waypoint()
    assert not autopilot.missed_waypoint()

def test_reached_when_crossing_within_tolerance() -> None:
    autopilot, telemetry = make_autopilot()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    autopilot.update()

    assert autopilot.at_waypoint()
    assert not autopilot.missed_waypoint()

def test_missed_when_crossing_at_wrong_altitude() -> None:
    autopilot, telemetry = make_autopilot()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001, altitude_msl=2000)
    autopilot.update()

    assert autopilot.missed_waypoint()
    assert not autopilot.at_waypoint()

def test_result_is_kept_after_crossing() -> None:
    autopilot, telemetry = make_autopilot()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    autopilot.update()
    telemetry.frame = replace(telemetry.frame, latitude=0.05, altitude_msl=2000)
    autopilot.update()

    assert autopilot.at_waypoint()

def test_new_waypoint_resets_result() -> None:
    autopilot, telemetry = make_autopilot()
    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    autopilot.update()
    telemetry.frame = replace(telemetry.frame, latitude=-0.1)
    autopilot.set_waypoint(WAYPOINT)

    assert not autopilot.at_waypoint()
    assert not autopilot.missed_waypoint()

def test_lead_radii_checks_before_crossing() -> None:
    autopilot, telemetry = make_autopilot()
    autopilot.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    autopilot.update()

    assert not autopilot.at_waypoint()

    telemetry.frame = replace(telemetry.frame, latitude=-0.005)
    autopilot.update()

    assert autopilot.at_waypoint()

def test_not_missed_inside_lead_until_past() -> None:
    autopilot, telemetry = make_autopilot()
    autopilot.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    telemetry.frame = replace(telemetry.frame, latitude=-0.005, altitude_msl=2000)
    autopilot.update()

    assert not autopilot.missed_waypoint()

    telemetry.frame = replace(telemetry.frame, latitude=0.0001)
    autopilot.update()

    assert autopilot.missed_waypoint()

def test_reached_if_fixed_inside_lead() -> None:
    autopilot, telemetry = make_autopilot()
    autopilot.set_waypoint(replace(WAYPOINT, lead_radii=0.5))
    telemetry.frame = replace(telemetry.frame, latitude=-0.005, altitude_msl=2000)
    autopilot.update()
    telemetry.frame = replace(telemetry.frame, latitude=-0.004, altitude_msl=1000)
    autopilot.update()

    assert autopilot.at_waypoint()
