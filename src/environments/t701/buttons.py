"""A spring switch fixture and a simulator-only, substep-level acceptance test."""
from __future__ import annotations

import math
from dataclasses import dataclass

from environments.backend import ConfigError

_COLORS = {"red": [0.96, 0.06, 0.03], "blue": [0.04, 0.21, 1.0]}
_NAMES = ("switch_0", "switch_1")


@dataclass(frozen=True)
class Buttons:
    centers: tuple[tuple[float, float, float], ...]
    order: tuple[str, str]

    @classmethod
    def load(cls, cfg, index):
        try:
            if not 0 <= index < len(cfg["layouts"]):
                raise ConfigError("Missing switch layout")
            layout = cfg["layouts"][index]
            centers = tuple(tuple(layout[k]) for k in _COLORS)
            first = layout["first"]
        except (TypeError, KeyError, IndexError) as exc:
            raise ConfigError("Invalid switch specification") from exc
        if first not in tuple(_COLORS) or any(
            len(p) != 3 or any(type(v) not in (float, int) or not math.isfinite(v) for v in p)
            or abs(p[0] - 0.285) > 0.12 or abs(p[1]) > 0.34 or not 0.036 <= p[2] <= 0.10
            for p in centers
        ) or math.dist(centers[0][:2], centers[1][:2]) < 0.09:
            raise ConfigError("Switches need a valid order and separate footprints on the table")
        return cls(centers, (first, next(k for k in _COLORS if k != first)))

    def build(self, world, mj):
        for name, (x, y, z), rgb in zip(_NAMES, self.centers, _COLORS.values(), strict=True):
            base = world.add_geom()
            base.type = mj.mjtGeom.mjGEOM_CYLINDER
            h = (z - 0.027) / 2
            base.size = [0.038, h, 0]
            base.pos = [x, y, h]
            base.rgba = [0.2, 0.23, 0.25, 1.0]
            switch = world.add_body()
            switch.name = name
            switch.pos = [x, y, z - 0.006]
            switch.gravcomp = 1.0
            joint = switch.add_joint()
            joint.name = name + "_slide"
            joint.type = mj.mjtJoint.mjJNT_SLIDE
            joint.axis = [0, 0, -1]
            joint.range = [0, 0.014]
            joint.limited = True
            joint.stiffness = [140.0, 0.0, 0.0]
            joint.damping = [3.2, 0.0, 0.0]
            cap = switch.add_geom()
            cap.name = name + "_cap"
            cap.type = mj.mjtGeom.mjGEOM_CYLINDER
            cap.size = [0.030, 0.006, 0]
            cap.mass = 0.032
            cap.rgba = [*rgb, 1.0]
            cap.solref = [0.004, 1.0]


class SwitchJudge:
    """Latch a wrong touch. Accept each stroke only after an unloaded spring return."""

    def __init__(self, model, buttons, fingers, robot):
        self.order = buttons.order
        self.fingers = set(fingers)
        self.robot = robot
        self.caps = {model.geom(n + "_cap").id: k for n, k in zip(_NAMES, _COLORS, strict=True)}
        self.slides = {k: int(model.jnt_qposadr[model.joint(n + "_slide").id])
                       for n, k in zip(_NAMES, _COLORS, strict=True)}
        self.required = math.ceil(0.060 / model.opt.timestep)
        self.rest = math.ceil(0.050 / model.opt.timestep)
        self.dwell = self.clear = 0
        self.released = []
        self.events = []
        self.pressed = False
        self.violation = None
        self.peak = dict.fromkeys(_COLORS, 0.0)

    def tick(self, data, step):
        if self.violation:
            return
        target = self.order[len(self.released)] if not self.complete else None
        touched = False
        for c in data.contact:
            if c.dist > 0:
                continue
            a, b = int(c.geom1), int(c.geom2)
            if b in self.caps:
                a, b = b, a
            if a not in self.caps or b not in self.robot:
                continue
            if self.caps[a] != target or b not in self.fingers:
                self.violation = {"step": step, "cap": self.caps[a], "finger": b in self.fingers}
                return
            touched = True
        if target is None:
            return
        z = {k: float(data.qpos[i]) for k, i in self.slides.items()}
        for k in z:
            self.peak[k] = max(z[k], self.peak[k])
        if not self.pressed:
            self.dwell = self.dwell + 1 if touched and z[target] >= 0.006 else 0
            if self.dwell >= self.required:
                self.pressed = True
                self.events.append({"pressed": target, "step": step})
        else:
            self.clear = self.clear + 1 if not touched and max(map(abs, z.values())) <= 0.001 else 0
            if self.clear >= self.rest:
                self.released.append(target)
                self.events.append({"released": target, "step": step})
                self.dwell = self.clear = 0
                self.pressed = False

    @property
    def complete(self):
        return len(self.released) == len(self.order) and self.violation is None

    def report(self):
        return {"order": list(self.order), "press_steps": self.required, "return_steps": self.rest,
                "peak_travel_m": self.peak, "events": self.events, "violation": self.violation}
