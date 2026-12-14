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
    pitch_rate_pid: PID | ScaledPID = ScaledPID(PID.from_zn(ku=0.3692, tu=0.7133), REFERENCE_DYNAMIC_PRESSURE)
    roll_rate_pid: PID | ScaledPID = ScaledPID(PID.from_zn(ku=0.07667, tu=0.56, rule="pi"), REFERENCE_DYNAMIC_PRESSURE)
    yaw_damper_pid: PID | ScaledPID = ScaledPID(PID(kp=0.05, kd=0.0), REFERENCE_DYNAMIC_PRESSURE)
    centerline_pid: PID | ScaledPID = PID(kp=0.2, output_scale=5)

    pitch_angle_pid: PID | ScaledPID = PID.from_zn(ku=0.8185, tu=1.287, output_scale=5)
    bank_angle_pid: PID | ScaledPID = PID.from_zn(ku=0.2326, tu=1.813, output_scale=10)
    speed_pid: PID | ScaledPID = PID(kp=0.05, kd=0.0, ki=0.01, kw=20)