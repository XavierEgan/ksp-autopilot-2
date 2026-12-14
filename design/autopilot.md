

```mermaid
flowchart TD
    Mode -->|sets| Second_Layer
    Second_Layer -->|sets| First_Layer
    First_Layer -->|sets| ControlProvider
```

```mermaid
classDiagram
    class Aircraft {
        +telemetry_provider: TelemetryProvider
        +control_provider: ControlProvider
        +constraints: AircraftConstraints
        +tuned_controllers: TunedControllers
    }

    class AircraftConstraints {
        <<dataclass>>
        +min_speed: float
        +max_speed: float
        +stall_speed: float

        +max_gs: float
        +min_gs: float

        +max_bank: float

        +max_pitch: float
        +min_pitch: float
    }

    class DesiredState {
        <<dataclass>>
        +waypoint: Waypoint
        +pitch_angle: float | None
        +bank_angle: float | None
        +pitch_rate: float | None
        +roll_rate: float | None
        +yaw_rate: float | None
    }

    class Controller {
        <<abstract>>
        -logger: Logger

        +update(telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers)*
    }

    class Layer {
        -controllers: list[Controller]
        -logger: Logger
        +update(telemetry_frame: TelemetryFrame, desired_state: DesiredState, control_provider: ControlProvider, tuned_controllers: TunedControllers)
    }

    class Mode {
        <<abstract>>
        -aircraft: Aircraft
        -constants: Constants
        -layers_top_down: list[Layer]
        -logger: Logger
        +update()*
    }

    class Waypoint {
        <<dataclass>>
        +latitude: float
        +longitude: float
        +altitude: float
        +speed: float
        +heading: float
        +lead_radii: float
    }

    class WaypointMode {
        +waypoint: Waypoint | None
        +reached: bool | None
        +set_waypoint(waypoint: Waypoint) bool
        +at_waypoint() bool
        +missed_waypoint() bool
    }

    class TakeoffMode {
        +altitude: float
        +runway: Waypoint | None
        +rotated: bool
        +start()
        +at_altitude() bool
    }

    class LandingMode {

    }

    Mode *-- Layer
    Mode o-- Aircraft

    WaypointMode --|> Mode
    TakeoffMode --|> Mode
    LandingMode --|> Mode
    WaypointMode o-- Waypoint

    Aircraft *-- AircraftConstraints
    Layer *-- Controller
    DesiredState <.. Mode : creates
    Controller ..> DesiredState : reads/writes
```

## `Mode`
Planned abstract base class. Only `WaypointMode` exists so far, and it does not subclass anything yet.

Each layer can strictly only access the layer below and above itself. Each controller in the layers must be independent (that is the output of one does not depend on the output of another). However any layer can set a control if and only if no layers below it set it (example is TECS directly setting throttle. Without this we would have to move it down two layers for no reason)

Implementations of Mode change how update initializes `DesiredState`

Not designed yet: what switches between modes, and when `WaypointMode` hands over to `LandingMode`.

## `TakeoffMode`
handles flight from loading in until a set altitude.
scope:
 - set up aircraft for takeoff
    - flaps
    - brakes (off)
    - engines (on)
 - maintain centerline
 - rotate at vr

MVP: the runway is the line through where the aircraft sits along its heading when `start()` is called (stored as a `Waypoint`). `start()` activates engines and releases brakes. On the ground it holds current pitch; from `1.1 * stall_speed` it holds `CLIMB_PITCH`, wings level, `Speed` targets `1.3 * stall_speed`. `Centerline` (angle layer) turns cross-track and heading error into `yaw_rate` while on the ground; airborne `yaw_rate` stays `None` and `YawDamper` damps to 0. Not done yet: flaps, gear retraction.

## `WaypointMode`
handles flight from when we reach the set altitude
scope:
 - follows the currently set waypoint

## `LandingMode`
handles final, flare and rollout
scope:
 - maintain extended centerline
 - maintain glide slope
 - reach landing speed at runway threshold


## Appendix:
### Problem 1:
Problem: IDK how to pass output from the previous layer into the input of the next layer cleanly
I would ideally like to change the number of things in each layer easily

solution 1: write output from previous layer into dict and pass it to next layer
 - Pros:
    - Easy to write
 - Cons: 
    - Easy for keys to get mixed up and hard to change

solution 2: put a setpoint on each Controller and make the layers set them automatically
 - Pros:
    - not much lol
 - Cons:
    - everything becomes dependent on everything else
    - harder to set up

solution 3: make a DesiredState class with fields for like pitch rate, yaw rate, thrust etc
 - Pros:
    - Everything has an explicit type
    - Everything is in one place which is easy to log
 - Cons:
    - classes need to keep up with it if any changes are made

Solution 3 is the best