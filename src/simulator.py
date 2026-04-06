"""
Engagement simulator: runs a missile-target intercept engagement.
"""

import numpy as np
from dataclasses import dataclass, field
from kinematics import Body, Target
from guidance import GuidanceLaw


@dataclass
class EngagementResult:
    guidance_name: str
    miss_distance: float          # meters at closest approach
    intercept_time: float | None  # seconds (None = no intercept)
    missile_history: np.ndarray
    target_history: np.ndarray
    times: np.ndarray
    miss_x: float
    miss_y: float


def run_engagement(
    guidance: GuidanceLaw,
    missile_speed: float = 600.0,     # m/s
    missile_heading_deg: float = 45.0,
    missile_start: tuple = (0.0, 0.0),
    missile_max_accel: float = 300.0,
    target_speed: float = 250.0,
    target_heading_deg: float = 200.0,
    target_start: tuple = (8000.0, 6000.0),
    target_turn_rate: float = 0.0,
    dt: float = 0.01,
    max_time: float = 60.0,
    intercept_radius: float = 10.0,  # meters (lethal radius)
) -> EngagementResult:

    # Initialize bodies
    missile = Body(
        x=missile_start[0], y=missile_start[1],
        vx=missile_speed * np.cos(np.deg2rad(missile_heading_deg)),
        vy=missile_speed * np.sin(np.deg2rad(missile_heading_deg)),
        max_accel=missile_max_accel,
    )
    target = Target(
        x=target_start[0], y=target_start[1],
        vx=target_speed * np.cos(np.deg2rad(target_heading_deg)),
        vy=target_speed * np.sin(np.deg2rad(target_heading_deg)),
        max_accel=100.0,
        turn_rate_deg_per_s=target_turn_rate,
    )

    times = []
    min_range = float("inf")
    min_x = missile.x
    min_y = missile.y
    intercept_time = None

    t = 0.0
    while t < max_time:
        times.append(t)

        # Check range
        range_ = np.linalg.norm(target.position - missile.position)
        if range_ < min_range:
            min_range = range_
            min_x, min_y = missile.x, missile.y

        if range_ <= intercept_radius:
            intercept_time = t
            missile._history.append((missile.x, missile.y))
            target._history.append((target.x, target.y))
            break

        # Compute guidance commands
        ax, ay = guidance.compute(missile, target, dt)
        missile.ax = ax
        missile.ay = ay

        missile.step(dt)
        target.step(dt)
        t += dt

    return EngagementResult(
        guidance_name=guidance.name,
        miss_distance=min_range,
        intercept_time=intercept_time,
        missile_history=missile.history,
        target_history=target.history,
        times=np.array(times),
        miss_x=min_x,
        miss_y=min_y,
    )
