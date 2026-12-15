from dataclasses import replace

from core.Aircraft import Aircraft
from core.Constants import Constants
from core.controllers.Glideslope import FLARE_HEIGHT
from core.Layer import DesiredState, Layer
from core.kmath import Waypoint
from core.Logger import Logger
from core.TelemetryProvider import TelemetryFrame


APPROACH_SPEED_FACTOR: float = 1.3
STOPPED_SPEED: float = 1

class LandingMode:
    '''
    Lands on the runway passed to start() (threshold lat/lon, runway surface altitude msl, runway heading).
    Steers runway heading plus a PID offset from cross track error, follows the glideslope at APPROACH_SPEED_FACTOR * stall speed,
    flares and cuts the throttle below FLARE_HEIGHT, then brakes until stopped
    '''
    aircraft: Aircraft
    constants: Constants
    runway: Waypoint | None
    flared: bool
    touched_down: bool
    is_stopped: bool
    layers_top_down: list[Layer]
    logger: Logger

    def __init__(self, aircraft: Aircraft, constants: Constants, layers_top_down: list[Layer]) -> None:
        self.aircraft = aircraft
        self.constants = constants
        self.runway = None
        self.flared = False
        self.touched_down = False
        self.is_stopped = False
        self.layers_top_down = layers_top_down
        self.logger = Logger(type(self).__name__)

    def start(self, runway: Waypoint) -> None:
        self.runway = replace(runway, speed=APPROACH_SPEED_FACTOR * self.aircraft.constraints.stall_speed)
        self.flared = False
        self.touched_down = False
        self.is_stopped = False

        self.aircraft.control_provider.deploy_gear()
        self.aircraft.control_provider.retract_airbrakes()

    def update(self) -> None:
        if self.runway is None:
            return

        telemetry_frame: TelemetryFrame = self.aircraft.telemetry_provider.get_telemetry()

        if telemetry_frame.on_ground or telemetry_frame.gear_agl < FLARE_HEIGHT:
            self.flared = True
        if telemetry_frame.on_ground and not self.touched_down:
            self.touched_down = True
            self.aircraft.control_provider.deploy_airbrakes()
        if self.touched_down and telemetry_frame.tas < STOPPED_SPEED:
            self.is_stopped = True

        desired_state: DesiredState = DesiredState(
            waypoint=replace(self.runway, speed=0) if self.flared else self.runway,
        )

        for layer in self.layers_top_down:
            layer.update(telemetry_frame, desired_state, self.aircraft.control_provider, self.aircraft.tuned_controllers)

    def stopped(self) -> bool:
        return self.is_stopped
