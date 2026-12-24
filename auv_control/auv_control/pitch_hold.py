"""Nose-angle limit for the depth loop.

The vehicle dives by tipping its nose down and driving forward.  Left alone,
the depth PID keeps pushing the nose down until the depth is right, which can
tip the hull so far that the stern thruster leaves the water.  These helpers
turn the depth PID's output into a nose-down ANGLE to aim for (never more than
a set limit) and work out the pitch thrust that holds that angle.

Angles are in radians, + = nose down (mavros base_link: x forward, y left).
"""
import math


def pitch_from_quat(x, y, z, w):
    """Nose-down angle from an orientation quaternion, rad."""
    s = 2.0 * (w * y - z * x)
    if s > 1.0:
        s = 1.0
    if s < -1.0:
        s = -1.0
    return math.asin(s)


def angle_setpoint(depth_out, out_min, out_max, limit_rad):
    """Scale the depth PID output to a nose angle inside +/- limit_rad.

    Full "dive" output (out_max) asks for +limit_rad, full "rise" output
    (out_min) asks for -limit_rad.
    """
    if depth_out >= 0.0:
        full = out_max
    else:
        full = -out_min
    if full <= 0.0:
        return 0.0
    fraction = depth_out / full
    if fraction > 1.0:
        fraction = 1.0
    if fraction < -1.0:
        fraction = -1.0
    return fraction * limit_rad


def pitch_thrust(angle_sp, angle, angle_rate, kp, kd, out_min, out_max):
    """Thrust that drives the nose angle to angle_sp, clamped to the limits."""
    thrust = kp * (angle_sp - angle) - kd * angle_rate
    if thrust > out_max:
        thrust = out_max
    if thrust < out_min:
        thrust = out_min
    return thrust
