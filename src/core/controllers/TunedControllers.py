from core.Aircraft import TunedControllers
from core.kmath import PID, ScaledPID

REFERENCE_DYNAMIC_PRESSURE: float = 0.5 * 0.9 * 150**2


class MediumAirliner(TunedControllers):
    """
    name: CAL (on mac laptop/windows home pc)
    wet mass: 85.5t
    dry mass: 49.5t

    height: m
    width: m
    length: m

    TWR (wet) = 1.1
    """
    pitch_rate_pid: PID | ScaledPID = ScaledPID(PID(kp=0.2285, kd=0.02037, ki=0.6406, kw=5.607), REFERENCE_DYNAMIC_PRESSURE)
    roll_rate_pid: PID | ScaledPID = ScaledPID(PID(kp=0.03994, kd=0.003229, ki=0.1235, kw=6.186), REFERENCE_DYNAMIC_PRESSURE)
    yaw_damper_pid: PID | ScaledPID = ScaledPID(PID(kp=0.05, kd=0.0), REFERENCE_DYNAMIC_PRESSURE)

    pitch_angle_pid: PID | ScaledPID = PID(kp=0.1, kd=0.0, output_scale=5)
    bank_angle_pid: PID | ScaledPID = PID(kp=0.1, kd=0.0, output_scale=10)

    speed_pid: PID | ScaledPID = PID(kp=0.05, kd=0.0, ki=0.01, kw=20)