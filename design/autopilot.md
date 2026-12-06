

```mermaid
flowchart 
    KRPC_Plane_Control <--> First_Layer
    First_Layer <--[sets]--> SecondLayer
    SecondLayer <--[sets]--> Mode
```

```mermaid
classDiagram
    class Aircraft {
        +telemetry_provider: TelemetryProvider
        +constraints: AircraftConstraints
        +control_provider: ControlProvider
    }

    class AircraftConstraints {
        <<dataclass>>
        +min_speed: float
        +max_speed: float
        +stall_speed: float

        +max_gs: float
        +min_gs: float

        + max_bank: float

        + max_pitch: float
        + min_pitch: float

    }

    class DesiredState {
        <<dataclass>>
        +pitch_rate: float
        +roll_rate: float
        +pitch_angle: float
        +bank_angle: float
        +altitude: float
        +speed: float
        +heading: float
    }

    class Controller {
        <<abstract>>
        -logger: Logger

        +update(telemetry: TelemetryFrame, desired_state: DesiredState)*
    }

    class Layer {
        -controllers: List[Controller]
        -logger: Logger
        +update(telemetry: TelemetryFrame, desired_state: DesiredState)
    }

    class Mode {
        <<abstract>>
        -aircraft: Aircraft
        -layers: list[Layer]
        -logger: Logger
        +update()*
    }


    class WaypointCompletionReport {
        <<dataclass>>
        +latitude: bool
        +longitude: bool
        +altitude: bool
        +velocity: bool
    }

    class Waypoint {
        <<dataclass>>
        +latitude: float
        +longitude: float
        +altitude: float
        +velocity: float

        +at_waypoint(telemetry: TelemetryFrame) WaypointCompletionReport
    }

    class WaypointMode {
        +waypoint: Waypoint
    }

    class TakeoffMode {

    }

    Mode *-- Layer
    Mode o-- Aircraft

    Mode --|> WaypointMode
    WaypointMode o-- Waypoint

    Aircraft *-- AircraftConstraints
    Layer *-- Controller
    DesiredState <.. Mode : creates
    Controller ..> DesiredState : reads/writes
    Waypoint ..> WaypointCompletionReport : returns
```

## `Mode`
each layer can strictly only acccess the layer below and above itself. Each controlelr in the layers must be indpendant (that is the output of one does not depend on the output of another). However any layer can set a control if and only if no layers below it set it (example is TECS directly setting throttole. Without this we would have to move it down two layers for no reason)

Implimentation of Mode change how update initializes `DesiredState`

## `TakeoffMode`
handles flight from loading in untill a set altitude.
scope:
 - set up aircraft for takeoff
    - flaps
    - brakes (off)
    - engines (on)
 - maintain centerline
 - rotate at vr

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
Problem: IDK how to pass output from the prevous layer into the input of the next layer cleanly
I would idealy like the number of things in each layer easily

solution 1: write output from previous layer intto dict and pass it to next layer
 - Pros:
    - Easy to write
 - Cons: 
    - Easy for keys to get mixed up and hard to change

solution 2: put a setpoint on each Controller and make the layers set them automatically
 - Pros:
    - not much lol
 - Cons:
    - everything becomes dependant on everything else
    - harder to set up

solution 3: make a DesiredState class with fields for like pitch rate, yaw rate, thrust etc
 - Pros:
    - Everything has an explicit type
    - Everything is in one place which is easy to log
 - Cons:
    - classes need to keep up with it if any changes are made

Solution 3 is the best