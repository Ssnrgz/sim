"""Bicycle-model conversion between a body twist and an Ackermann steering command."""

import math


def steering_command(v, omega, wheelbase, max_steer, min_speed=0.05):
    """
    Return the angular.z to send to gazebo_ros_ackermann_drive for (v, omega).

    The plugin reads angular.z as a steering angle and multiplies it by sign(v)
    (so reversing mirrors the steering). For a yaw rate omega at speed v the
    bicycle model needs tan(delta) = omega * L / v, so the value to send is
    atan(omega * L / |v|), clamped to the steering limit.

    Below min_speed the yaw rate cannot be produced by steering; the wheels are
    kept straight instead of slamming to full lock at standstill.
    """
    if not (math.isfinite(v) and math.isfinite(omega)) or abs(v) < min_speed:
        return 0.0
    delta = math.atan(omega * wheelbase / abs(v))
    return max(-max_steer, min(max_steer, delta))


def yaw_rate(v, steer, wheelbase):
    """Yaw rate produced by sending angular.z = steer at speed v (inverse of the above)."""
    return abs(v) * math.tan(steer) / wheelbase if v != 0 else 0.0
