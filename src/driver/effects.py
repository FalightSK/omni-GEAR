"""Evaluate a requested effect from paired depth measurements and measured arm motion."""

from __future__ import annotations

import base64
import io
import math
from collections import Counter
from dataclasses import dataclass, field

import numpy as np
from PIL import Image

from driver.grounding import xyz


def _wrist_tiles(encoded):
    """Normalize wrist RGB to an 8 by 8 grid of grayscale texture patches."""
    if not encoded:
        return None
    try:
        with Image.open(io.BytesIO(base64.b64decode(encoded, validate=True))) as image:
            if min(image.size) < 64:
                return None
            small = image.convert("RGB").resize((128, 128))
            pixels = np.asarray(small.convert("L"), dtype=float), np.asarray(small, dtype=float)
    except (ValueError, TypeError, OSError):
        return None
    return pixels


def _tiles(pixels):
    return pixels.reshape(8, 16, 8, 16).transpose(0, 2, 1, 3).reshape(8, 8, -1)


def _stable_silhouette(before, after):
    """A colored foreground between the jaws stays fixed against moving surroundings."""
    if before is None or after is None:
        return False
    a, b = before[56:96, 40:88], after[56:96, 40:88]
    masks = [np.ptp(p, axis=2) > 65 for p in (a, b)]
    common = masks[0] & masks[1]
    if not (250 <= common.sum() <= 1050 and common[20:, 18:30].any()):
        return False
    if common.sum() < 0.88 * (masks[0] | masks[1]).sum():
        return False
    sides = np.r_[0:36, 92:128]
    moving = np.abs(before[:96, sides] - after[:96, sides]).mean(axis=2) > 25
    return bool(moving.sum() > 300 and np.abs(a[common] - b[common]).mean() < 9)


def _wrist_supports_lift(before, after):
    """Require persistent texture near the grasp and parallax elsewhere.

    Exclude the bottom quarter occupied by the hand. Uniform backgrounds,
    frozen images and the arm's own motion cannot alone support a lift.
    """
    if before is None or after is None:
        return False
    changed = _tiles(np.abs(before - after)).mean(axis=2) > 20
    if changed[:3].sum() < 3:
        return False
    a = _tiles(before)[2:6, 1:7]
    a = a - a.mean(axis=2, keepdims=True)
    # Small shifts accommodate jaw settling. A rigid grasp needs one common
    # shift. For slight rotation require broader texture support across both axes.
    tracked = np.zeros(a.shape[:2], dtype=bool)
    for dy in range(-4, 5):
        for dx in range(-4, 5):
            b = _tiles(np.roll(after, (dy, dx), axis=(0, 1)))[2:6, 1:7]
            b = b - b.mean(axis=2, keepdims=True)
            contrast = np.sqrt((a * a).mean(axis=2) * (b * b).mean(axis=2))
            stable = (contrast > 15**2) & ((a * b).mean(axis=2) > 0.8 * contrast)
            tracked |= stable
            if (stable[:-1, :-1] & stable[1:, :-1] & stable[:-1, 1:] & stable[1:, 1:]).any():
                return True
    return bool(tracked.sum() >= 6 and tracked.any(0).sum() >= 3 and tracked.any(1).sum() >= 3)


def wrist_motion_match(before, after):
    """Wrist-relative texture or color persists against a moving background."""
    a, b = _wrist_tiles(before), _wrist_tiles(after)
    return bool(a and b and (_wrist_supports_lift(a[0], b[0]) or _stable_silhouette(a[1], b[1])))


def wrist_probe(encoded, *, prefer_texture=False):
    """Choose a wrist surface near the jaws for a paired before/after depth test."""
    tiles = _wrist_tiles(encoded)
    if tiles is None:
        return None
    gray = tiles[0]
    # Favor surface texture over a single high-contrast contour. Exclude the
    # bottom quarter where finger hardware commonly fills the field of view.
    patches = _tiles(gray)[3:6, 2:6].reshape(3, 4, 16, 16)
    texture = np.minimum(*(np.abs(np.diff(patches, axis=i)).mean(axis=(2, 3)) for i in (2, 3)))
    if prefer_texture:
        # A sliding edge has high contrast but mixes the carried surface and
        # background in a single depth patch. Seek texture in every quadrant.
        quarters = patches.reshape(3, 4, 2, 8, 2, 8)
        uniform = np.minimum(*(np.abs(np.diff(quarters, axis=i)).mean(axis=(3, 5)) for i in (3, 5)))
        texture = uniform.min(axis=(2, 3))
    y, x = np.unravel_index(texture.argmax(), texture.shape)
    if not prefer_texture and np.std(gray[:48]) >= 18:
        # A detailed background can outrank the held object. Probe between
        # the jaws, including smooth surfaces with no usable RGB texture.
        y, x = 1.5, 1.5
    elif texture[y, x] < 5:
        return None
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
        u = int((x + 2.5) * image.width / 8)
        v = int((y + 3.5) * image.height / 8)
    return dict(x0=u-5, y0=v-5, x1=u+5, y1=v+5)


def _wrist_surface(sample):
    if sample.get("center_on_robot") or sample.get("closest_on_robot"):
        return None
    center = xyz(sample.get("center_3d"))
    points = {tuple(point) for p in sample.get("points") or []
              if isinstance(p, dict) and (point := xyz(p.get("xyz")))}
    if not center or sum(math.dist(p, center) < 0.012 for p in points) < 6:
        return None
    return center


@dataclass
class EffectCheck:
    """A label is a model hypothesis. Motion agreement cannot establish semantic identity."""

    source: dict = field(default_factory=dict)
    start: list | None = None
    last: list | None = None
    arm: str | None = None
    intent: str = ""
    state: str = "unknown"
    evidence: Counter = field(default_factory=Counter)
    held: bool = False
    verified: bool = False
    generation: int = -1

    wrist_reference: tuple | None = field(default=None, repr=False, compare=False)
    lift_ratio: float | None = None

    @property
    def carry_supported(self):
        return self.verified or self.state == "lift_supported"

    def _observe_lift(self, cmd, pos, ratio, feedback):
        if self.state == "lift_supported":
            if not isinstance(ratio, (float, int)) or not abs(ratio - self.lift_ratio) <= 0.08:
                self.mark("uncertain")
            return
        if self.state != "awaiting_observation" or self.verified or cmd.get("gripper") != 1:
            return
        if not isinstance(ratio, (int, float)) or not 0 < ratio < 0.965:
            self.wrist_reference = None
            return
        images = (feedback.get("observation") or {}).get("cameras_b64") or {}
        tiles = _wrist_tiles(images.get(f"{self.arm}_eye_in_hand"))
        if pos[2] - self.start[2] < 0.01 and not any(cmd.get("delta_pos") or []):
            self.wrist_reference = (pos, ratio, tiles)
        elif self.wrist_reference:
            origin, aperture, previous = self.wrist_reference
            if (
                pos[2] - origin[2] >= 0.02
                and math.dist(pos[:2], origin[:2]) <= 0.015
                and abs(ratio - aperture) <= 0.05
                and previous is not None and tiles is not None
                and (_wrist_supports_lift(previous[0], tiles[0])
                     or _stable_silhouette(previous[1], tiles[1]))
            ):
                self.lift_ratio = ratio
                self.mark("lift_supported")

    def mark(self, state):
        if self.state != state:
            self.evidence[state] += 1
        self.state = state
        return state

    def can_resample_lift(self, ratio, sample, *, partial_rise=False):
        """A settling grasp can request a new wrist patch, never lateral travel."""
        if (self.state != "awaiting_observation" or not self.wrist_reference
                or not self.held or not self.last or not isinstance(ratio, (float, int))):
            return False
        origin, aperture, _ = self.wrist_reference
        surface_point = _wrist_surface(sample)
        change = ratio - aperture
        settling = 0.05 < change <= 0.15 or (partial_rise and -0.10 <= change < -0.05)
        return bool(surface_point and math.dist(surface_point, self.last) <= 0.10
                    and sample.get("camera") == f"{self.arm}_eye_in_hand"
                    and 0 < ratio < 0.965 and settling
                    and 0.02 <= self.last[2] - origin[2] <= 0.045
                    and math.dist(self.last[:2], origin[:2]) <= 0.015)

    def check_lift_depth(self, before, after, ratio, *, recheck=None, settling_rim=False):
        """A partial rise can justify another vertical check, never a carry."""
        if recheck is not None:
            if self.state != "uncertain" or self.lift_ratio is None:
                return None
            origin, aperture = recheck
        elif self.state == "awaiting_observation" and self.wrist_reference:
            origin, aperture, _ = self.wrist_reference
        else:
            return None
        if (not self.held or not origin or not isinstance(aperture, (int, float))
                or not self.last or not isinstance(ratio, (int, float))
                or before.get("camera") != f"{self.arm}_eye_in_hand"
                or before.get("camera") != after.get("camera") or not before.get("region")
                or before.get("region") != after.get("region")
                or not isinstance(before.get("step"), int) or not isinstance(after.get("step"), int)
                or before["step"] >= after["step"]):
            return None
        delta = np.subtract(self.last, origin)
        a, b = _wrist_surface(before), _wrist_surface(after)
        if (not a or not b or math.dist(a, origin) > 0.10 or math.dist(b, self.last) > 0.10
                or not 0 < ratio < 0.965
                or delta[2] < 0.02 or np.linalg.norm(delta[:2]) > 0.015):
            return None
        rise = b[2] - a[2]
        residual = np.subtract(b, a) - delta
        if abs(ratio - aperture) > 0.05:
            # A tilting rim can also wedge the fingers slightly farther apart.
            # Either direction needs a rising patch. Only another vertical
            # measurement can follow, never a carry or a resumed carry.
            change = ratio - aperture
            settling = 0.05 < change <= 0.15 or (settling_rim and -0.10 <= change < -0.05)
            if (recheck is None and settling
                    and 0.010 <= rise <= delta[2] + 0.010 and np.linalg.norm(residual[:2]) <= 0.010):
                return "partial"
            return None
        if rise < 0.6 * delta[2] or np.linalg.norm(residual) > 0.010:
            if (max(0.010, 0.33 * delta[2]) <= rise < delta[2]
                    and np.linalg.norm(residual[:2]) <= 0.010):
                return "partial"
            return None
        self.lift_ratio = ratio
        return self.mark("lift_supported")

    def select(self, intent, arm, point, ground):
        """Remember an intended source before approach. No labels from the simulator."""
        if intent not in ("transport", "push", "pull") or not isinstance(arm, str):
            return
        if self.held or arm not in ground.positions:
            return
        if not point.get("hypothesis") or point.get("agreement") == "conflict":
            self.source.clear()
            self.mark("uncertain")
            return
        self.verified = False
        self.wrist_reference = None
        self.lift_ratio = None
        self.source = dict(point)
        self.intent, self.arm = intent, arm
        self.start = None
        self.generation = ground.generation
        self.mark("localized")

    def motion(self, commands, before, feedback):
        """Capture measured travel from the beginning of contact or closing."""
        if not self.source or feedback.get("outcome") == "rejected":
            return
        arm = self.arm
        cmd = commands.get(arm) or {}
        fb = (feedback.get("arms") or {}).get(arm) or {}
        pos = xyz(fb.get("ee_pos"))
        if pos is None or arm not in before:
            self.verified = False
            self.mark("uncertain")
            return
        self.last = pos
        if self.intent == "transport":
            if self.start is not None and cmd.get("gripper") == 0:
                self.held = False
                self.start = None
                self.verified = False
                self.source.clear()
                self.mark("released_unverified")
                return
            if self.start is None and cmd.get("gripper") != 1:
                return
        elif self.start is None and not any(cmd.get("delta_pos") or []):
            return
        if self.start is None:
            self.start = list(before[arm])
            self.mark("awaiting_observation")
        if self.intent == "transport":
            contacts = (feedback.get("observation") or {}).get("proprio", {}).get("touching") or []
            if isinstance(contacts, dict):
                contacts = contacts.get(arm, [])
            ratio = fb.get("gripper_ratio")
            if isinstance(ratio, (int, float)) and ratio >= 0.965 and not contacts:
                carried = self.verified or (self.held and math.dist(self.start, pos) > 0.005)
                self.mark("slipped" if carried else "empty")
                self.verified = False
                self.held = False
            elif self.state not in ("empty", "slipped"):
                self.held = bool(contacts) or isinstance(ratio, (int, float))
                self._observe_lift(cmd, pos, ratio, feedback)
                if self.state == "motion_supported" and math.dist(before[arm], pos) > 0.001:
                    self.mark("awaiting_observation")

    def check(self, point, generation):
        if not self.source or self.start is None or self.last is None or generation <= self.generation:
            return self.state
        if self.state in ("empty", "slipped"):
            return self.state
        if point.get("hypothesis") != self.source.get("hypothesis"):
            return self.state
        if point.get("agreement") == "conflict":
            self.verified = False
            return self.mark("uncertain")
        shift = [x - y for x, y in zip(self.last, self.start, strict=True)]
        travel = math.hypot(*shift)
        origin = self.source["xyz"]
        predicted = [x + dx for x, dx in zip(origin, shift, strict=True)]
        moved = math.dist(point["xyz"], origin)
        residual = math.dist(point["xyz"], predicted)
        uncertainty = max(0.002, self.source["radius_m"] + point["radius_m"])
        if travel <= 2 * uncertainty:
            self.verified = False
            return self.mark("uncertain")
        if moved <= uncertainty:
            self.verified = False
            return self.mark("source_stationary")
        if self.intent != "transport":
            return self.mark("source_displaced")
        if self.held and residual <= uncertainty and point.get("agreement") == "overlap":
            self.verified = True
            return self.mark("motion_supported")
        self.verified = False
        return self.mark("uncertain")

    def summary(self):
        return {
            "state": self.state,
            "intent": self.intent,
            "arm": self.arm,
            "label": self.source.get("hypothesis"),
            "carry_supported": self.carry_supported,
            "source_motion_verified": self.verified,
        }
