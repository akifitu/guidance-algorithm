"""
Guidance Laws for missile intercept.

Implemented:
    1. Pure Pursuit (PP)          — always points nose at target
    2. Proportional Navigation (PN) — commercial/military standard
    3. Augmented PN (APN)         — PN + target acceleration feedforward
    4. Line-of-Sight (CLOS)       — command guidance variant
"""

import numpy as np
from abc import ABC, abstractmethod
from kinematics import Body


class GuidanceLaw(ABC):
    """Base class for all guidance laws."""

    @abstractmethod
    def compute(self, missile: Body, target: Body, dt: float) -> tuple[float, float]:
        """
        Returns commanded acceleration (ax, ay) in m/s².
        """
        ...

    @property
    def name(self) -> str:
        return self.__class__.__name__


class PurePursuit(GuidanceLaw):
    """
    Pure Pursuit: missile velocity vector always points at target.
    Simple but energy-inefficient against crossing targets.
    """

    def __init__(self, gain: float = 200.0):
        self.gain = gain

    def compute(self, missile: Body, target: Body, dt: float) -> tuple[float, float]:
        rel_pos = target.position - missile.position
        los_angle = np.arctan2(rel_pos[1], rel_pos[0])
        missile_heading = missile.heading_rad

        heading_error = los_angle - missile_heading
        # Wrap to [-π, π]
        heading_error = (heading_error + np.pi) % (2 * np.pi) - np.pi

        # Command lateral acceleration perpendicular to current velocity
        perp = missile_heading + np.pi / 2
        accel_mag = self.gain * heading_error
        return accel_mag * np.cos(perp), accel_mag * np.sin(perp)


class ProportionalNavigation(GuidanceLaw):
    """
    Proportional Navigation (True PN):
        a_cmd = N · V_c · ω_los

    where:
        N     = navigation constant (typically 3–5)
        V_c   = closing velocity
        ω_los = LOS angular rate
    """

    def __init__(self, N: float = 4.0):
        self.N = N
        self._prev_los_angle: float | None = None

    def compute(self, missile: Body, target: Body, dt: float) -> tuple[float, float]:
        rel_pos = target.position - missile.position
        rel_vel = target.velocity - missile.velocity

        los_angle = np.arctan2(rel_pos[1], rel_pos[0])
        range_ = np.linalg.norm(rel_pos)

        if range_ < 1.0:
            return 0.0, 0.0

        # LOS rate via cross-product
        los_rate = float(np.cross(rel_pos, rel_vel)) / (range_ ** 2)

        # Closing velocity (positive = closing)
        closing_vel = -float(np.dot(rel_pos / range_, rel_vel))

        accel_mag = self.N * closing_vel * los_rate

        # Perpendicular to LOS
        perp = los_angle + np.pi / 2
        return accel_mag * np.cos(perp), accel_mag * np.sin(perp)


class AugmentedPN(GuidanceLaw):
    """
    Augmented Proportional Navigation:
        a_cmd = N · V_c · ω_los + (N/2) · a_target⊥

    Adds target acceleration feedforward — better against maneuvering targets.
    """

    def __init__(self, N: float = 4.0):
        self.N = N
        self._pn = ProportionalNavigation(N=N)

    def compute(self, missile: Body, target: Body, dt: float) -> tuple[float, float]:
        ax_pn, ay_pn = self._pn.compute(missile, target, dt)

        rel_pos = target.position - missile.position
        los_angle = np.arctan2(rel_pos[1], rel_pos[0])

        # Target acceleration component perpendicular to LOS
        perp = los_angle + np.pi / 2
        perp_vec = np.array([np.cos(perp), np.sin(perp)])
        a_target = np.array([target.ax, target.ay])
        a_target_perp = float(np.dot(a_target, perp_vec))

        feedforward = (self.N / 2.0) * a_target_perp
        return (ax_pn + feedforward * np.cos(perp),
                ay_pn + feedforward * np.sin(perp))


class CLOS(GuidanceLaw):
    """
    Command Line-Of-Sight (CLOS) guidance.
    Keeps missile on the LOS from a reference point (e.g., launch point) to target.
    """

    def __init__(self, gain: float = 3.0, damping: float = 2.0):
        self.gain = gain
        self.damping = damping
        self._prev_los: float | None = None

    def compute(self, missile: Body, target: Body, dt: float) -> tuple[float, float]:
        origin = np.array([0.0, 0.0])   # reference point (launcher)

        los_to_target = target.position - origin
        los_to_missile = missile.position - origin

        los_angle_target  = np.arctan2(los_to_target[1], los_to_target[0])
        los_angle_missile = np.arctan2(los_to_missile[1], los_to_missile[0])

        angle_error = los_angle_target - los_angle_missile
        angle_error = (angle_error + np.pi) % (2 * np.pi) - np.pi

        los_rate = (angle_error / dt) if dt > 0 else 0.0

        accel_mag = self.gain * angle_error * np.linalg.norm(missile.velocity) + self.damping * los_rate
        perp = los_angle_missile + np.pi / 2
        return accel_mag * np.cos(perp), accel_mag * np.sin(perp)


ALL_LAWS = {
    "PP":    PurePursuit,
    "PN":    ProportionalNavigation,
    "APN":   AugmentedPN,
    "CLOS":  CLOS,
}
