

from abc import ABC, abstractmethod
from dataclasses import dataclass
from math import radians, tan

from core.ControlProvider import ControlProvider
from core.Aircraft import Aircraft, TunedControllers
from core.Constants import Constants
from core.kmath import Waypoint, clamp_angle, track_errors, turn_radius
from core.Logger import Logger
from core.TelemetryProvider import TelemetryFrame


MAX_INTERCEPT_ANGLE: float = 45
TURN_MARGIN: float = 1.5
ON_LINE_CROSS_TRACK: float = 50
ON_LINE_HEADING_ERROR: float = 5
WAYPOINT_CROSS_TRACK: float = 50
WAYPOINT_ALTITUDE: float = 50
WAYPOINT_SPEED: float = 10
WAYPOINT_HEADING: float = 10

@dataclass
class DesiredState:
    waypoint: Waypoint

    pitch_angle: float | None = None
    bank_angle: float | None = None

    pitch_rate: float | None = None
    roll_rate: float | None = None

class Controller(ABC):
    logger: Logger

    def __init__(self) -> None:
        self.logger = Logger(type(self).__name__)

    @abstractmethod
    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        pass

class Layer:
    controllers: list[Controller]
    logger: Logger

    def __init__(self, controllers: list[Controller]) -> None:
        self.controllers = controllers
        self.logger = Logger(type(self).__name__)

    def update(self, telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers) -> None:
        for controller in self.controllers:
            controller.update(telemetry_frame, desired_state, control_provider, tuned_controllers)

class WaypointAutoPilot:
    '''
    Attempts to fly self.aircraft to self.waypoint (at the correct altitude, velocity and heading) while abiding by aircraft.constraints
    Note: The autopilot will immidiently try to fly the speed specified on the waypont, it wont inteligently speed up if the waypoint is further away
    this means if you set a waypoint really far away that has a slow speed on it, then it will take a long time to get there
    '''
    aircraft: Aircraft
    constants: Constants
    waypoint: Waypoint | None
    reached: bool | None
    layers_top_down: list[Layer]
    logger: Logger

    def __init__(self, aircraft: Aircraft, constants: Constants, layers_top_down: list[Layer]) -> None:
        self.aircraft = aircraft
        self.constants = constants
        self.waypoint = None
        self.reached = None
        self.layers_top_down = layers_top_down
        self.logger = Logger(type(self).__name__)

    def update(self) -> None:
        if self.waypoint is None:
            return

        telemetry_frame: TelemetryFrame = self.aircraft.telemetry_provider.get_telemetry()

        along, cross = track_errors(self.constants, telemetry_frame.latitude, telemetry_frame.longitude, self.waypoint)
        lead: float = self.waypoint.lead_radii * turn_radius(self.constants, telemetry_frame.tas, self.aircraft.constraints.max_bank)
        if self.reached is None:
            within_tolerance: bool = (
                abs(cross) <= WAYPOINT_CROSS_TRACK
                and abs(telemetry_frame.altitude_msl - self.waypoint.altitude) <= WAYPOINT_ALTITUDE
                and abs(telemetry_frame.tas - self.waypoint.speed) <= WAYPOINT_SPEED
                and abs(clamp_angle(-180, 180, telemetry_frame.track - self.waypoint.heading)) <= WAYPOINT_HEADING
            )

            if along <= lead and within_tolerance:
                self.reached = True
            elif along <= 0:
                self.reached = False

        desired_state: DesiredState = DesiredState(
            waypoint=self.waypoint
        )

        for layer in self.layers_top_down:
            layer.update(telemetry_frame, desired_state, self.aircraft.control_provider, self.aircraft.tuned_controllers)
    
    def set_waypoint(self, waypoint: Waypoint) -> bool:
        self.waypoint = waypoint
        self.reached = None

        telemetry_frame: TelemetryFrame = self.aircraft.telemetry_provider.get_telemetry()
        along, cross = track_errors(self.constants, telemetry_frame.latitude, telemetry_frame.longitude, waypoint)
        heading_error: float = clamp_angle(-180, 180, telemetry_frame.track - waypoint.heading)

        on_line: bool = abs(cross) < ON_LINE_CROSS_TRACK and abs(heading_error) < ON_LINE_HEADING_ERROR
        r: float = turn_radius(self.constants, telemetry_frame.tas, self.aircraft.constraints.max_bank)
        distance_needed: float = 0 if on_line else TURN_MARGIN * (abs(cross) / tan(radians(MAX_INTERCEPT_ANGLE)) + r)

        return along - waypoint.lead_radii * r >= distance_needed and abs(heading_error) <= 90
    
    def at_waypoint(self) -> bool:
        return self.reached is True

    def missed_waypoint(self) -> bool:
        return self.reached is False
