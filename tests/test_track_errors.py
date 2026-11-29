from pytest import approx

from core.Constants import Constants
from core.kmath import Waypoint, track_errors


class KerbinConstants(Constants):
    gravity = 9.81
    radius = 600000

CONSTANTS: Constants = KerbinConstants()
WAYPOINT: Waypoint = Waypoint(latitude=0, longitude=0, altitude=1000, speed=100, heading=0)


def test_south_of_northbound_waypoint_is_before_it() -> None:
    along, cross = track_errors(CONSTANTS, -0.01, 0, WAYPOINT)

    assert along > 0
    assert cross == approx(0)

def test_north_of_northbound_waypoint_is_past_it() -> None:
    along, _ = track_errors(CONSTANTS, 0.01, 0, WAYPOINT)

    assert along < 0

def test_east_of_northbound_line_is_right_of_it() -> None:
    _, cross = track_errors(CONSTANTS, 0, 0.01, WAYPOINT)

    assert cross == approx(600000 * 0.01 * 3.141592653589793 / 180)
