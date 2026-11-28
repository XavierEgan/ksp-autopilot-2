# why
why not use krpc's control
well i want to be able to mock the class, so this design enhanses testability
also it will be easier to integrate into other games if needed


# controlls needed
pitch: float
roll: float
yaw: float

throttle: float
deploy_gear: void
retract_gear: void
deploy_airbrakes: void
retract_airbrakes: void


```mermaid
classDiagram
    class ControlProvider {
        <<abstract>>
        +set_pitch(value: float)*
        +set_roll(value: float)*
        +set_yaw(value: float)*
        +set_throttle(value: float)*
        +deploy_gear()*
        +retract_gear()*
        +deploy_airbrakes()*
        +retract_airbrakes()*
    }

    class KRPCControlProvider {
        -aircraft: Aircraft
        +set_pitch(value: float)
        +set_roll(value: float)
        +set_yaw(value: float)
        +set_throttle(value: float)
        +deploy_gear()
        +retract_gear()
        +deploy_airbrakes()
        +retract_airbrakes()
    }

    ControlProvider <|-- KRPCControlProvider
    KRPCControlProvider --> Aircraft : controls
```