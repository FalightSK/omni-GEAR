"""Simulation-only cue and persistent protection check for selective manipulation."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from environments.backend import ConfigError


@dataclass(frozen=True)
class Signal:
    scene: int
    cue: int
    active: int
    center: tuple[float, float]
    radius: float

    @classmethod
    def load(cls, config, index):
        try:
            layouts = config["layouts"]
            match = config["match"]
            if not 0 <= index < len(layouts):
                raise ConfigError("Missing signal layout")
            scene, cue = layouts[index]
            x, y = config["center_xy"]
            radius = config["radius_m"]
        except (KeyError, ValueError, IndexError, TypeError) as exc:
            raise ConfigError("Invalid signal specification") from exc
        if (type(scene) is not int or scene < 0 or type(cue) is not int or cue not in (0, 1)
                or type(match) is not bool
                or not all(type(v) in (int, float) and np.isfinite(v) for v in (x, y, radius))
                or not 0.015 <= radius <= 0.06 or abs(x-0.285)+radius > 0.16 or abs(y)+radius > 0.38):
            raise ConfigError("Signal needs a valid scene, color, rule and table footprint")
        # Odd scene indices exchange the color assignment on the two sides.
        side = cue ^ (scene % 2)
        return cls(scene, side, side if match else 1-side, (x, y), radius)

    def check_clearance(self, centers, half_extent):
        for center in centers:
            gap = np.maximum(np.abs(np.subtract(self.center, center[:2])) - half_extent, 0.0)
            if np.linalg.norm(gap) <= self.radius:
                raise ConfigError("Signal must be separate from the objects and supports")


@dataclass
class Protection:
    geom: int
    origin: np.ndarray
    peak: float = 0.0
    contact: bool = False
    violation: int | None = None

    def measure(self, data, robot):
        distance = float(np.linalg.norm(data.geom_xpos[self.geom] - self.origin))
        contact = any(c.dist <= 0 and ((c.geom1 == self.geom and c.geom2 in robot)
                                       or (c.geom2 == self.geom and c.geom1 in robot))
                      for c in data.contact)
        return distance, contact

    def clear(self, data, robot):
        distance, contact = self.measure(data, robot)
        return distance <= 0.005 and not contact

    def update(self, data, robot, step):
        distance, contact = self.measure(data, robot)
        self.peak = max(self.peak, distance)
        self.contact |= contact
        if self.violation is None and (self.contact or self.peak > 0.005):
            self.violation = step

    def report(self):
        return {"max_displacement_m": round(self.peak, 7), "robot_contact": self.contact,
                "first_violation_step": self.violation}
