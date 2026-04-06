"""
2D point-mass kinematics for missile and target.
State: [x, y, vx, vy]
"""

import numpy as np
from dataclasses import dataclass, field


@dataclass
class Body:
    """Generic 2D kinematic body."""
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    ax: float = 0.0
    ay: float = 0.0
    max_accel: float = 300.0   # m/s²  (airframe limit)

    # History
    _history: list = field(default_factory=list)

    def step(self, dt: float) -> None:
        """Euler integration."""
        amag = np.sqrt(self.ax**2 + self.ay**2)
        if amag > self.max_accel:
            scale = self.max_accel / amag
            self.ax *= scale
            self.ay *= scale

        self.vx += self.ax * dt
        self.vy += self.ay * dt
        self.x  += self.vx * dt
        self.y  += self.vy * dt
        self._history.append((self.x, self.y))

    @property
    def position(self) -> np.ndarray:
        return np.array([self.x, self.y])

    @property
    def velocity(self) -> np.ndarray:
        return np.array([self.vx, self.vy])

    @property
    def speed(self) -> float:
        return float(np.linalg.norm(self.velocity))

    @property
    def heading_rad(self) -> float:
        return float(np.arctan2(self.vy, self.vx))

    @property
    def history(self) -> np.ndarray:
        return np.array(self._history)


@dataclass
class Target(Body):
    """Maneuvering target."""
    turn_rate_deg_per_s: float = 0.0   # constant turn rate (0 = straight)

    def step(self, dt: float) -> None:
        if self.turn_rate_deg_per_s != 0.0:
            omega = np.deg2rad(self.turn_rate_deg_per_s)
            speed = self.speed
            heading = self.heading_rad + omega * dt
            self.vx = speed * np.cos(heading)
            self.vy = speed * np.sin(heading)
            centripetal = speed * omega
            perp = heading + np.pi / 2
            self.ax = centripetal * np.cos(perp)
            self.ay = centripetal * np.sin(perp)
        super().step(dt)
