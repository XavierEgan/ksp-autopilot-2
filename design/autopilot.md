The control layers should be split up

First layer:
inner most control
 - pitch
 - roll
 - yaw
 - thrust

Second layer:
controls the setpoint of the first layer
 - altitude
 - TECS

each layer can strictly only acccess the layer below and above itself. Each controlelr in the layers must be indpendant (that is the output of one does not depend on the output of another).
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

    class Waypoint {
        <<dataclass>>
        +latitude: float
        +longitude: float
        +altitude: float
        +velocity: float
    }

    class WaypointCompletionReport {
        <<dataclass>>
        +latitude: bool
        +longitude: bool
        +altitude: bool
        +velocity: bool
    }

    class Controller {
        
    }

    class Layer {

    }

    class AutoPilot {
        -aircraft: Aircraft
        -waypoint: Waypoint
        -layers: list[Layer]
        +set_waypoint() void
        +at_waypoint() WaypointCompletionReport
        +update(telemetry: Telemetry)
    }
    
    Aircraft *-- AutoPilot
    Waypoint *-- AutoPilot
    WaypointCompletionReport *-- AutoPilot

```