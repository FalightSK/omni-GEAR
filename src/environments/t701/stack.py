"""Private physical scoring for ordered stacking. Only the instruction reaches the policy."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from environments.backend import ConfigError


@dataclass(frozen=True)
class StackLayout:
    names: tuple[str, str]
    colors: np.ndarray
    base: int
    target: np.ndarray

    @classmethod
    def load(cls, config, index):
        try:
            colors = config["colors"]
            targets = config["targets"]
            layouts = config["layouts"]
            if not isinstance(colors, dict) or len(colors) != 2 or not layouts:
                raise ValueError
            for right, base, goal in layouts:
                if right not in colors or base not in colors or goal not in targets:
                    raise ValueError
            right, base, goal = layouts[index % len(layouts)]
            left, = (name for name in colors if name != right)
            rgb = np.asarray([colors[right], colors[left]], dtype=float)
            target = np.asarray(targets[goal], dtype=float)
            if (rgb.shape != (2, 3) or not np.all((0 <= rgb) & (rgb <= 1))
                    or np.array_equal(*rgb) or target.shape != (3,) or not np.isfinite(target).all()
                    or target[2] <= 0):
                raise ValueError
            return cls((right, left), rgb, int(base == left), target)
        except (KeyError, TypeError, ValueError) as exc:
            raise ConfigError("Invalid two-color stacking layout") from exc


class StackJudge:
    """Advance once per physics tick. Reading the verdict never advances either timer."""

    def __init__(self, model, layout, starts, robot_geoms):
        self.layout = layout
        self.pad = model.geom("stack_target").id
        self.robot_geoms = robot_geoms
        self.boxes = [model.geom(f"cube_{side}_geom").id for side in ("right", "left")]
        self.base = self.boxes[layout.base]
        self.top = self.boxes[1 - layout.base]
        self.starts = dict(zip(self.boxes, starts, strict=True))
        self.dofs = {g: model.jnt_dofadr[model.body_jntadr[model.geom_bodyid[g]]] for g in self.boxes}
        self.sizes = model.geom_size
        self.base_required = math.ceil(0.060 / model.opt.timestep)
        self.stack_required = math.ceil(0.120 / model.opt.timestep)
        self.base_steps = self.stack_steps = 0
        self.base_ready_at = self.top_lifted_at = None
        self.base_lifted = self.wrong_order = False

    def _resting(self, d, box, support, contacts):
        if tuple(sorted((box, support))) not in contacts:
            return False
        if any(self.robot_geoms.intersection(pair) for pair in contacts if box in pair):
            return False
        offset = d.geom_xpos[box] - d.geom_xpos[support]
        rotation = d.geom_xmat[box].reshape(3, 3)
        if offset[2] <= 0 or rotation[2, 2] < math.cos(math.radians(5)):
            return False
        if support == self.pad:
            # A partially overhanging base is not on the marked target.
            projection = np.abs(rotation[:2]) @ self.sizes[box]
            if np.any(np.abs(offset[:2]) + projection > self.sizes[support, :2]):
                return False
        else:
            # Equal-size boxes need substantial support, allowing small placement error.
            if np.linalg.norm(offset[:2]) > 0.5 * min(self.sizes[support, :2]):
                return False
        i = self.dofs[box]
        return (np.linalg.norm(d.qvel[i:i+3]) <= 0.03
                and np.linalg.norm(d.qvel[i+3:i+6]) <= 1.0)

    @staticmethod
    def _contacts(d):
        return {tuple(sorted((int(c.geom1), int(c.geom2)))) for c in d.contact if c.dist <= 0}

    def tick(self, d, opened, step):
        if self.wrong_order:
            return
        contacts = self._contacts(d)
        if self.base_ready_at is None:
            if (np.linalg.norm(d.geom_xpos[self.top] - self.starts[self.top]) > 0.005
                    or any(self.robot_geoms.intersection(p) for p in contacts if self.top in p)):
                self.wrong_order = True
                return
            if d.geom_xpos[self.base, 2] >= self.starts[self.base][2] + 0.025:
                self.base_lifted = True
            ready = (self.base_lifted and opened
                     and self._resting(d, self.base, self.pad, contacts))
            self.base_steps = self.base_steps + 1 if ready else 0
            if self.base_steps >= self.base_required:
                self.base_ready_at = step
            return
        if self.top_lifted_at is None and d.geom_xpos[self.top, 2] >= self.starts[self.top][2] + 0.025:
            self.top_lifted_at = step
        self.stack_steps = self.stack_steps + 1 if self.stable(d, opened, contacts) else 0

    def stable(self, d, opened, contacts=None):
        if self.wrong_order or self.top_lifted_at is None or not opened:
            return False
        if contacts is None:
            contacts = self._contacts(d)
        return (self._resting(d, self.base, self.pad, contacts)
                and self._resting(d, self.top, self.base, contacts))

    def result(self):
        return {
            "target_center": self.layout.target.tolist(),
            "right_color": self.layout.names[0], "left_color": self.layout.names[1],
            "base_color": self.layout.names[self.layout.base], "wrong_order": self.wrong_order,
            "base_lifted": self.base_lifted, "base_ready_at": self.base_ready_at,
            "cubes_lifted": int(self.base_lifted) + int(self.top_lifted_at is not None),
            "top_lifted_at": self.top_lifted_at, "base_required_steps": self.base_required,
            "supported_steps": self.stack_steps, "required_steps": self.stack_required,
        }
