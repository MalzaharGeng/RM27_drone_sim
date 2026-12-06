"""Re-express measured RM27 excitation as physical targets, without RC I/O."""
import math


def ramp(x):
    s=min(1.,max(0.,x))
    return s*s*(3.-2.*s)


def physical_motion(t,forward_offset,forward_velocity,*,amplitude):
    """Return (height, height rate, up acceleration, x, x rate, pitch acceleration).

    The reference is the mean height and a center 25 mm behind the pad.
    The early alternating pitch component is conditioned on a projected
    stopping margin. The later fore-aft cycle carries both position and
    velocity targets. The 90-degree phase difference leaves usable
    translation when the vertical cycle turns around.
    """
    level=ramp(t/1.4)
    wz=math.tau/2.4
    heave=.085*level*math.sin(wz*t)
    climb_rate=.085*level*wz*math.cos(wz*t)
    climb_accel=-wz*wz*heave
    forward=rate=pulse=0.
    if 1.3<t<5.0:
        active=ramp((t-1.3)/.6)*ramp((5.-t)/.6)
        a=1.35*active*math.sin(math.tau/0.54*(t-1.3))
        predicted=forward_offset+.21*forward_velocity+.5*a*.21**2
        if -.088<=predicted<=.058 and (abs(forward_velocity)<.18 or a*forward_velocity<0):
            pulse=a
    if t>=4.0:
        travel=ramp((t-4.)/1.1)
        phase=wz*t+math.pi/2
        forward=amplitude*travel*math.sin(phase)
        rate=amplitude*travel*wz*math.cos(phase)
    return heave,climb_rate,climb_accel,forward,rate,pulse
