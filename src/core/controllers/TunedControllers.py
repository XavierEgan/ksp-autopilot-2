from core.Aircraft import TunedControllers
from core.kmath import PID, ScaledPID

REFERENCE_DYNAMIC_PRESSURE: float = 0.5 * 0.9 * 150**2


class MediumAirliner(TunedControllers):
    """
    name: plen (on linux home pc)
    wet mass: 66.5t
    dry mass: 36t

    height: 16m
    width: 39m
    length: 47m

    TWR (wet) = 1.1
    """
    pitch_rate_pid: PID | ScaledPID = ScaledPID(PID(kp=2, kd=0.5, ki=0.02, kw=10, limit=1), REFERENCE_DYNAMIC_PRESSURE)
    roll_rate_pid: PID | ScaledPID = ScaledPID(PID(kp=0.03, kd=0.001, ki=0.01, kw=10, limit=1), REFERENCE_DYNAMIC_PRESSURE)
    yaw_damper_pid: PID | ScaledPID = ScaledPID(PID(kp=0.05, kd=0.0, ki=0.0, kw=0, limit=1), REFERENCE_DYNAMIC_PRESSURE)

    pitch_angle_pid: PID | ScaledPID = PID(kp=0.8, kd=0.05, ki=0.1, kw=5, limit=5)
    bank_angle_pid: PID | ScaledPID = PID(kp=1.0, kd=0.05, ki=0.05, kw=5, limit=10)

    speed_pid: PID | ScaledPID = PID(kp=0.05, kd=0.0, ki=0.01, kw=20, limit=1)