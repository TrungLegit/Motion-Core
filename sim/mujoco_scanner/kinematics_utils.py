"""Zero-dependency kinematics and trajectory helpers shared by MuJoCo plugins and capture tools."""

from __future__ import annotations

import math


def shortest_angle_diff_deg(target_deg: float, current_deg: float) -> float:
    """Return signed shortest-arc difference (target - current) wrapped to [-180, 180) deg."""
    return ((target_deg - current_deg + 180.0) % 360.0) - 180.0


def step_trapezoidal_axis(
    pos: float,
    vel: float,
    target: float,
    max_vel: float,
    max_accel: float,
    dt: float,
    is_rotary_wrap: bool = False,
) -> tuple[float, float]:
    """
    Advance a single axis by dt using an acceleration-limited trapezoidal velocity ramp.
    Respects max_vel, max_accel, and stops cleanly on arrival without overshoot.
    """
    if dt <= 0.0:
        return pos, vel

    err = shortest_angle_diff_deg(target, pos) if is_rotary_wrap else (target - pos)
    if abs(err) <= 1e-7 and abs(vel) <= 1e-7:
        return target, 0.0

    # Discrete-time braking envelope so trapezoidal integration stops without exceeding max_accel
    half_dv = 0.5 * max_accel * dt
    v_stop = max(0.0, -half_dv + math.sqrt(half_dv * half_dv + 2.0 * max_accel * abs(err))) if abs(err) > 1e-9 else 0.0
    v_des = math.copysign(min(max_vel, v_stop), err) if abs(err) > 1e-9 else 0.0

    max_dv = max_accel * dt
    dv = max(-max_dv, min(max_dv, v_des - vel))
    new_vel = max(-max_vel, min(max_vel, vel + dv))
    new_pos = pos + 0.5 * (vel + new_vel) * dt

    new_err = shortest_angle_diff_deg(target, new_pos) if is_rotary_wrap else (target - new_pos)
    crossed_target = (err * new_err <= 0.0) and (abs(err) < 90.0 if is_rotary_wrap else True)
    if (crossed_target or abs(new_err) <= 1e-6) and abs(vel) <= max_dv + 1e-9:
        return target, 0.0

    if is_rotary_wrap:
        new_pos %= 360.0

    return new_pos, new_vel
