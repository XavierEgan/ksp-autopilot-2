The control layers should be split up

First layer:
 - pitch_rate
 - roll_rate
 - yaw_damper

Second layer:
 - pitch_angle
 - bank_angle

Third layer:

 - TECS (directly sets thrust)
 - heading

each layer can strictly only acccess the layer below and above itself. Each controlelr in the layers must be indpendant (that is the output of one does not depend on the output of another). However any layer can set a control if and only if no layers below it set it (example is TECS directly setting throttole. Without this we would have to move it down two layers for no reason)
```mermaid
flowchart 
    KRPC_Plane_Control <--> First_Layer
    First_Layer <--[sets]--> SecondLayer
    SecondLayer <--> AutoPilot

```

```mermaid
classDiagram
    class Aircraft {
        -vessel: Vessel
        -telemetry_provider: TelemetryProvider
        -constraints: AircraftConstraints
    }

    class AircraftConstraints {
        -min_speed
        -max_speed
        -stall_speed

        -max_gs
        -min_gs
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

        +at_waypoint() WaypointCompletionReport
    }

    class DesiredState {
        <<dataclass>>
        pitch_rate: float
        roll_rate: float
        pitch_angle: float
        bank_angle: float
        tecs: float
        heading: float
    }

    class Controller {
        <<abstract>>
        -logger: Logger
        -setpoint: float

        +update(telemetry: Telemetry, desired_state: DesiredState)
    }

    class Layer {
        -controllers: List[Controller]
        -logger: Logger
        +update(telemetry: Telemetry, desired_state: DesiredState)
    }

    class AutoPilot {
        -aircraft: Aircraft
        -waypoint: Waypoint
        -layers: list[Layer]
        -logger: Logger
        +set_waypoint() void
        +update(telemetry: Telemetry)
    }
    
    AutoPilot *-- Layer
    AutoPilot o-- Aircraft
    AutoPilot o-- Waypoint
    Aircraft *-- AircraftConstraints
    Layer *-- Controller
    DesiredState <.. AutoPilot : creates
    Waypoint ..> WaypointCompletionReport

```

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