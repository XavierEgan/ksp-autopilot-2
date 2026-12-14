from core.Aircraft import Aircraft
from core.Constants import Constants
from core.Layer import DesiredState, Layer
from core.kmath import Waypoint
from core.Logger import Logger
from core.TelemetryProvider import TelemetryFrame


ROTATE_SPEED_FACTOR: float = 1.1
CLIMB_SPEED_FACTOR: float = 1.3
CLIMB_PITCH: float = 10

class TakeoffMode:
    '''
    Takes off along the line the aircraft is pointing when start() is called, rotates at ROTATE_SPEED_FACTOR * stall speed,
    then climbs straight ahead at CLIMB_PITCH until self.altitude (msl)
    '''
    aircraft: Aircraft
    constants: Constants
    altitude: float
    runway: Waypoint | None
    rotated: bool
    climbed: bool
    layers_top_down: list[Layer]
    logger: Logger

    def __init__(self, aircraft: Aircraft, constants: Constants, layers_top_down: list[Layer], altitude: float) -> None:
        self.aircraft = aircraft
        self.constants = constants
        self.altitude = altitude
        self.runway = None
        self.rotated = False
        self.climbed = False
        self.layers_top_down = layers_top_down
        self.logger = Logger(type(self).__name__)

    def start(self) -> None:
        telemetry_frame: TelemetryFrame = self.aircraft.telemetry_provider.get_telemetry()
        climb_speed: float = CLIMB_SPEED_FACTOR * self.aircraft.constraints.stall_speed
        self.runway = Waypoint(telemetry_frame.latitude, telemetry_frame.longitude, self.altitude, climb_speed, telemetry_frame.heading)
        self.rotated = False
        self.climbed = False

        self.aircraft.control_provider.activate_engines()
        self.aircraft.control_provider.retract_airbrakes()

    def update(self) -> None:
        if self.runway is None:
            return

        telemetry_frame: TelemetryFrame = self.aircraft.telemetry_provider.get_telemetry()

        if telemetry_frame.tas >= ROTATE_SPEED_FACTOR * self.aircraft.constraints.stall_speed:
            self.rotated = True
        if telemetry_frame.altitude_msl >= self.altitude:
            self.climbed = True

        desired_state: DesiredState = DesiredState(
            waypoint=self.runway,
            pitch_angle=min(CLIMB_PITCH, self.aircraft.constraints.max_pitch) if self.rotated else telemetry_frame.pitch,
            bank_angle=0,
        )

        for layer in self.layers_top_down:
            layer.update(telemetry_frame, desired_state, self.aircraft.control_provider, self.aircraft.tuned_controllers)

    def at_altitude(self) -> bool:
        return self.climbed
