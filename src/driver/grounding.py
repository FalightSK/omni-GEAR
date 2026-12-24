"""Bounded, observation-only evidence for driver decisions. No simulator imports."""

from __future__ import annotations

import base64
import io
import math
from dataclasses import dataclass, field

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from control.pose import is_unit_quat, quat_to_rotmat


def xyz(value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        return None
    if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in value):
        return None
    return list(value)


def local_rim(sample, floor_z):
    """Does a measured hollow surface sit above the base plane at this aim?"""
    ring = sample.get("raised_ring") or {}
    p, high = xyz(sample.get("center_3d")), xyz(sample.get("closest_3d"))
    xy, r = ring.get("center_xy"), ring.get("radius_m")
    base, top = sample.get("full_min_z"), ring.get("top_z")
    if (floor_z is None or not p or not high or not xy or len(xy) != 2 or not r or r <= 0
            or sample.get("center_on_robot") or sample.get("closest_on_robot")
            or base is None or top is None):
        return False
    return (base - floor_z >= 0.06 and 0.025 <= top - base < 0.10
            and top - p[2] >= 0.020 and abs(top - high[2]) < 0.005
            and math.dist(p[:2], xy) < 0.9 * r)


def inset_patches(box):
    """Two distinct smaller depth windows, without shifting the user's aim."""
    width = min(box[axis + "1"] - box[axis + "0"] for axis in "xy")
    if not 16 <= width <= 31:
        return []
    x, y = ((box[a+"0"] + box[a+"1"]) // 2 for a in "xy")
    return [dict(x0=x-r, x1=x+r, y0=y-r, y1=y+r) for r in (3*width//8, 3*width//10)]


def edge_survey_direction(sample, ee, floor_z, step):
    """Clear a partially occluded elevated surface without moving the hand over it."""
    center = xyz(sample.get("center_3d"))
    if (step is None or sample.get("step") != step or sample.get("camera") != "birdview"
            or sample.get("outcome") != "completed" or not sample.get("closest_on_robot")
            or sample.get("center_on_robot") or not center or not xyz(ee) or floor_z is None
            or not floor_z + 0.012 <= center[2] < ee[2]):
        return None
    return "-Y" if center[1] > ee[1] else "+Y"


def matching_rims(original, outer, inner, floor_z):
    """The same raised rim must bound the original aim at both scales."""
    p, high = xyz(original.get("center_3d")), xyz(original.get("closest_3d"))
    if (not p or not high or original.get("center_on_robot") or original.get("closest_on_robot")
            or not isinstance(original.get("step"), int)):
        return False
    for sample in (outer, inner):
        if (sample.get("step") != original["step"] or not local_rim(sample, floor_z)
                or sample.get("camera") != "birdview"):
            return False
        ring = sample["raised_ring"]
        if (math.dist(p[:2], ring["center_xy"]) >= 0.9 * ring["radius_m"]
                or abs(ring["top_z"] - high[2]) > 0.005):
            return False
    a, b = outer["raised_ring"], inner["raised_ring"]
    r = min(a["radius_m"], b["radius_m"])
    return (math.dist(a["center_xy"], b["center_xy"]) <= 0.25 * r
            and abs(a["radius_m"] - b["radius_m"]) <= 0.2 * r)


def recessed_contact(original, wider, floor_z, travel, ratio):
    """Require the same inner wall at two scales and space for both jaws."""
    if (not xyz([floor_z, travel, ratio]) or travel <= 0 or not 0 <= ratio < 0.8
            or not isinstance(original.get("step"), int) or original is wider):
        return None
    tilted = bool(original.get("tilted_ring"))
    key = "tilted_ring" if tilted else "recessed_ring"
    for sample in (original, wider):
        ring = sample.get(key)
        p = xyz(sample.get("center_3d"))
        if (not isinstance(ring, dict) or not p or sample.get("camera") != "birdview"
                or sample.get("step") != original["step"] or sample.get("outcome") != "completed"
                or sample.get("center_on_robot") or sample.get("closest_on_robot")
                or not xyz([ring.get("base_z"), ring.get("top_z"), ring.get("radius_m")])
                or any(not isinstance(ring.get(k), (list, tuple)) or len(ring[k]) != 2
                       or not xyz([*ring[k], 0]) for k in ("observed_y_m", "center_xy"))
                or ring["base_z"] - floor_z < (0.02 if tilted else 0.06)
                or ring["top_z"] - p[2] < 0.02
                or not 0.025 <= ring["top_z"] - ring["base_z"] < 0.10
                or math.dist(p[:2], ring["center_xy"]) > 0.4 * ring["radius_m"]):
            return None
    a, b = original[key], wider[key]
    r = a["radius_m"]
    if (not 0.025 <= r <= 0.10 or math.dist(a["center_xy"], b["center_xy"]) > 0.2 * r
            or abs(r - b["radius_m"]) > 0.15 * r or abs(a["top_z"] - b["top_z"]) > 0.004
            or abs(a["base_z"] - b["base_z"]) > 0.006):
        return None
    # Proprioception gives current slide separation and normalized closure.
    half_open = travel / (2 * (1 - ratio))
    reach = b["observed_y_m"]
    sign = 1 if reach[1] >= reach[0] else -1
    # Leave space for the finger body and residual servo error. A deep
    # descent can also put the palm against the surrounding high edge.
    offset = min(0.62 * r, max(reach) - half_open - 0.020)
    if (offset < 0.40 * r or half_open - offset + 0.020 > min(reach)
            or half_open + offset < r + 0.008):
        return None
    x, y = a["center_xy"]
    span = a["top_z"] - a["base_z"]
    contact_z = a["top_z"] - 0.020
    if tilted:
        for fit in (a, b):
            slope = fit.get("slope_xy")
            if (not isinstance(slope, (tuple, list)) or len(slope) != 2
                    or not xyz([*slope, fit.get("level_z")])
                    or not 0.095 <= math.hypot(*slope) <= 0.505
                    or not fit["base_z"] + 0.02 <= fit["level_z"] < fit["top_z"]):
                return None
        if (math.dist(a["slope_xy"], b["slope_xy"]) > 0.06
                or abs(a["level_z"] - b["level_z"]) > 0.004):
            return None
        wall_z = a["level_z"] + sign * r * a["slope_xy"][1]
        if wall_z < a["top_z"] - 0.025:
            return None
        contact_z = max(a["top_z"] - 0.035, wall_z - 0.020)
    return {
        "height_span_m": round(span, 4), "pinch_z": round(a["top_z"] - 0.02, 4),
        "concave_rim": True, "rim_offset_xy_m": r,
        "contact_xyz": [x, round(y + sign * offset, 4),
                        round(max(a["base_z"] + 0.015, contact_z), 4)],
    }


def crop_image(encoded, region):
    """Show the measured region plus a small context margin at the native resolution."""
    if not encoded:
        return None
    try:
        with Image.open(io.BytesIO(base64.b64decode(encoded, validate=True))) as image:
            x, y, right, bottom = (region[k] for k in ("x0", "y0", "x1", "y1"))
            if not (0 <= x <= right < image.width and 0 <= y <= bottom < image.height):
                return None
            margin = max(right - x + 1, bottom - y + 1) // 2
            patch = image.crop(
                (
                    max(0, x - margin),
                    max(0, y - margin),
                    min(image.width, right + 1 + margin),
                    min(image.height, bottom + 1 + margin),
                )
            )
            patch = patch.convert("RGB")
            patch.thumbnail((256, 256))
            canvas = Image.new("RGB", (256, 256))
            scale = 256 / max(patch.size)
            size = tuple(max(1, round(dim * scale)) for dim in patch.size)
            canvas.paste(patch.resize(size), ((256 - size[0]) // 2, (256 - size[1]) // 2))
            buf = io.BytesIO()
            canvas.save(buf, format="PNG")
            return base64.b64encode(buf.getvalue()).decode()
    except (OSError, ValueError, TypeError, KeyError):
        return None


def surface(payload):
    """Estimate the visible patch around the selected depth, excluding separated layers."""
    if payload.get("center_on_robot") or payload.get("closest_on_robot"):
        return {"state": "occluded"}
    center = xyz(payload.get("fg_center_3d")) or xyz(payload.get("center_3d"))
    if center is None:
        return {"state": "missing_depth"}
    points = [
        p
        for sample in payload.get("points") or []
        if isinstance(sample, dict)
        if (p := xyz(sample.get("xyz"))) is not None
    ]
    if len(points) < 4:
        return {"state": "sparse", "xyz": center}
    cloud = np.asarray(points)
    distances = np.linalg.norm(cloud - center, axis=1)
    # Use a local patch, not the width of a whole object inferred from a partial view.
    radius = float(np.quantile(distances, 0.5))
    patch = cloud[distances <= radius]
    if len(patch) < 3 or radius < 1e-6:
        return {"state": "sparse", "xyz": center}
    lo, hi = np.quantile(patch, [0.1, 0.9], axis=0)
    # Extreme observed samples are alternatives for visual review. Never infer
    # that the far side is clear or that a patch spans an entire object.
    axis = int(np.argmax(hi - lo))
    contacts = [
        patch[np.argmin(abs(patch[:, axis] - edge))].round(5).tolist() for edge in (lo[axis], hi[axis])
    ]
    return {
        "surface_samples": contacts,
        "state": "measured",
        "xyz": center,
        "span_m": (hi - lo).round(4).tolist(),
        "radius_m": round(radius, 5),
        "samples": len(patch),
    }


@dataclass(frozen=True)
class Pinch:
    """Observed contact locations in one hand's frame, without object labels."""

    arm: str
    step: int
    position: tuple
    closure: float
    points: tuple

    def consistent(self, other):
        if (not other or self.arm != other.arm or self.step >= other.step
                or abs(self.closure - other.closure) > .025):
            return False
        # Check both directions so new contacts and lost patches both interrupt.
        return all(any(part == label and math.dist(p, q) <= .004 for label, q in target)
                   for source, target in ((self.points, other.points), (other.points, self.points))
                   for part, p in source)


@dataclass
class Grounding:
    limits: dict = field(default_factory=dict)
    positions: dict = field(default_factory=dict)
    orientations: dict = field(default_factory=dict)
    heights: dict = field(default_factory=dict)
    grip: dict = field(default_factory=dict)
    tracks: dict = field(default_factory=dict)
    cache: dict = field(default_factory=dict)
    images: dict = field(default_factory=dict)
    step: int | None = None
    generation: int = 0
    cache_limit: int = 8
    contacts: list | None = None
    openings: dict = field(default_factory=dict)
    pinch: Pinch | None = None
    moving_pinch: bool = False

    def _pinch(self, touching):
        # Unscoped finger labels cannot be attributed across multiple hands.
        if (len(self.grip) != 1 or len(self.limits) > 1 or not isinstance(touching, list)
                or type(self.step) is not int):
            return None
        arm, closure = next(iter(self.grip.items()))
        pose, q = self.positions.get(arm), self.orientations.get(arm)
        fingers = {"left_finger", "right_finger"}
        if (not pose or not isinstance(q, (list, tuple)) or not all(type(v) in (int, float) for v in q)
                or not is_unit_quat(q) or type(closure) not in (float, int) or not .15 < closure < .94
                or not isinstance(self.contacts, list) or not all(isinstance(p, str) for p in self.contacts)
                or set(self.contacts) != fingers):
            return None
        rotation = quat_to_rotmat(q)
        points = []
        for item in touching:
            if (not isinstance(item, dict) or not isinstance(item.get("part"), str)
                    or item["part"] not in fingers):
                return None
            point = xyz(item.get("point"))
            if not point:
                return None
            points.append((item["part"], tuple(rotation.T @ np.subtract(point, pose))))
        if {label for label, _ in points} == fingers:
            return Pinch(arm, self.step, tuple(pose), closure, tuple(points))
        return None

    def snapshot(self, obs, images, *, moved=False):
        if moved or obs.get("step") != self.step:
            self.cache.clear()
            self.generation += 1
        self.step = obs.get("step")
        self.images = images or {}
        arms = obs.get("proprio", {}).get("arms", {})
        self.contacts = obs.get("proprio", {}).get("contact_parts_during_action")
        self.openings = {arm: a["jaw_travel_m"] for arm, a in arms.items()
                         if type(a.get("jaw_travel_m")) in (float, int)
                         and math.isfinite(a["jaw_travel_m"]) and a["jaw_travel_m"] >= 0}
        self.grip = {key: value.get("gripper_ratio") for key, value in arms.items()}
        self.orientations = {key: value.get("ee_quat_wxyz") for key, value in arms.items()}
        self.positions = {
            arm: pos
            for arm, data in arms.items()
            if (pos := xyz(data.get("ee_pos"))) is not None
        }
        # Use only the current arm feedback. A missing calibration is unknown,
        # including after transitions between workspaces with different origins.
        prior = self.pinch
        self.pinch = self._pinch(obs.get("proprio", {}).get("touching"))
        self.moving_pinch = bool(moved and prior and prior.consistent(self.pinch)
                                 and math.dist(prior.position, self.pinch.position) >= .005)
        self.heights = {}
        for arm, pos in self.positions.items():
            height = arms[arm].get("ee_z_above_floor_m")
            if type(height) in (int, float) and math.isfinite(height):
                self.heights[arm] = {
                    "ee_z_world_m": round(pos[2], 4),
                    "floor_z_world_m": round(pos[2] - height, 4),
                    "ee_z_above_floor_m": round(height, 4),
                }

    def measure(self, label, camera, payload):
        evidence = surface(payload)
        if evidence["state"] != "measured":
            return evidence
        point = evidence["xyz"]
        approaches = {}
        for arm, pos in self.positions.items():
            bounds = xyz(self.limits.get(arm, {}).get("max_delta_pos_m"))
            if not bounds or min(bounds) <= 0:
                continue
            delta = np.subtract(point, pos)
            steps = max(1, math.ceil(max(abs(delta) / bounds)))
            approaches[arm] = {"min_translation_steps": steps, "first_delta_m": (delta / steps).tolist()}
        evidence["approach_estimates"] = approaches
        if not isinstance(label, str) or not label.strip():
            return evidence
        key = label.strip().casefold()[:64]
        track = self.tracks.pop(key, None)
        if not track or track["generation"] != self.generation:
            track = {"generation": self.generation, "views": {}}
        self.tracks[key] = track
        if len(self.tracks) > 6:
            self.tracks.pop(next(iter(self.tracks)))
        track["views"][camera] = (point, evidence["radius_m"])
        evidence["hypothesis"] = key
        views = track["views"]
        evidence["views"] = list(views)
        consistent = all(math.dist(point, p) <= radius + evidence["radius_m"] for p, radius in views.values())
        evidence["agreement"] = "single_view" if len(views) == 1 else "overlap" if consistent else "conflict"
        return evidence


def _indexed_scene(rgb, regions, sheet):
    """Keep spatial relations visible beside the crops without relabeling any regions."""
    scale = 416 / max(rgb.size)
    view = rgb.resize((round(rgb.width * scale), round(rgb.height * scale)))
    panel = Image.new("RGB", (view.width + 32 + sheet.width, max(sheet.height, view.height + 32)), "#181818")
    panel.paste(view, (16, 16))
    panel.paste(sheet, (view.width + 32, 0))
    draw = ImageDraw.Draw(panel)
    centers = {
        k: (16 + (r["x0"] + r["x1"]) * scale / 2, 16 + (r["y0"] + r["y1"]) * scale / 2,
            (r["x1"] - r["x0"]) * scale / 2)
        for k, r in regions.items()
    }
    occupied = list(centers.values())
    directions = [(0,-1), (1,0), (0,1), (-1,0), (1,-1), (-1,-1), (1,1), (-1,1)]
    for tag, (x, y, radius) in centers.items():
        # Allow labels on all sides. Prefer the nearest free space outside each patch.
        def clearance(p, x=x, y=y):
            a, b = p
            gap = min(math.hypot(a-u, b-v) - r for u, v, r in occupied)
            return min(gap, 13) - 0.1 * math.hypot(a-x, b-y)

        options = [(round(x + dx*d), round(y + dy*d))
                   for d in (radius + 14, radius + 26) for dx, dy in directions
                   if 11 <= x + dx*d <= view.width + 21 and 11 <= y + dy*d <= view.height + 21]
        a, b = max(options, key=clearance)
        occupied.append((a, b, 11))
        tip = (x + 0.28*(a-x), y + 0.28*(b-y))
        draw.line((tip, (a, b)), fill="#101010", width=4)
        draw.line((tip, (a, b)), fill="#ffe46a", width=2)
        draw.ellipse((a-10, b-10, a+10, b+10), fill="#101010", outline="#ffe46a", width=2)
        draw.text((a, b), tag, fill="white", anchor="mm", stroke_width=1)
    return panel


def _split_outline(rows, cols):
    """Separate two compact lobes joined by a narrow neck, in any image direction."""
    if len(rows) < 44:
        return []
    pixels = np.column_stack((cols, rows))
    centered = pixels - pixels.mean(axis=0)
    # Measure widths perpendicular to the long axis. Edge density alone
    # would cut a single hollow or thinly textured object down the middle.
    _, axes = np.linalg.eigh(centered.T @ centered)
    across, along = (centered @ axes).T
    along -= along.min()
    extent = float(along.max())
    if extent < max(18, 1.45 * np.ptp(across)):
        return []
    widths = []
    for k in range(round(extent) + 1):
        stripe = across[np.abs(along - k) <= 1.0]
        widths.append(float(np.ptp(stripe)) + 1 if len(stripe) else 0)
    middle = range(len(widths) // 3, 2 * len(widths) // 3)
    cut = min(middle, key=lambda j: widths[j] + abs(j - extent / 2) * 0.35)
    if widths[cut] > 0.7 * min(max(widths[:cut]), max(widths[cut+1:])):
        return []
    pieces = []
    for group in (pixels[along <= cut], pixels[along > cut]):
        if len(group) < 22:
            return []
        edges = np.ptp(group, axis=0) + 1
        if edges.min() < 7 or edges.max() > 1.65 * edges.min():
            return []
        x, y = (group.min(axis=0) + group.max(axis=0) + 2) // 2
        pieces.append((len(group), int(x), int(y), int(edges.max())))
    a, b = pieces
    if math.dist(a[1:3], b[1:3]) < 0.4 * (a[3] + b[3]):
        return []
    return pieces


def _textured_peer(gray, chosen):
    """Recover a repeated pattern whose outline merged with its background.

    Only add a visual alternative. A match cannot authorize grasping or
    establish that either region is the requested object.
    """
    from numpy.lib.stride_tricks import sliding_window_view

    # The overview has a normalized 256-pixel long edge. Reject smooth
    # patches and one-directional edges before scoring any template.
    if min(gray.shape) < 13 or not any(14 <= s <= 30 for _, _, s in chosen):
        return None
    gray = np.asarray(gray, dtype=float)
    a = gray[:-1, :-1]
    detail = np.minimum(np.abs(gray[1:, :-1] - a), np.abs(gray[:-1, 1:] - a)) > 12
    count = sliding_window_view(detail, (12, 12)).sum(axis=(-2, -1))
    v, u = np.nonzero(count >= 48)
    if not len(u) or len(u) > 4096:
        return None
    templates = [(x, y, s) for x, y, s in chosen if 14 <= s <= 30
                 and 6 <= y < gray.shape[0]-6 and 6 <= x < gray.shape[1]-6
                 and count[y-6, x-6] >= 48]
    if not templates:
        return None
    keep = np.ones(len(u), dtype=bool)
    for x, y, s in chosen:
        keep &= (u+6-x)**2 + (v+6-y)**2 > max(13, s*0.7)**2
    u, v = u[keep], v[keep]
    if not len(u):
        return None

    def score(frame):
        windows = sliding_window_view(frame, (13, 13))
        patches = windows[v, u].reshape(len(u), -1).astype(float)
        tiles = np.array([windows[y-6, x-6].ravel() for x, y, _ in templates], dtype=float)
        for matrix in (patches, tiles):
            matrix -= matrix.mean(axis=1, keepdims=True)
            matrix /= np.maximum(np.linalg.norm(matrix, axis=1, keepdims=True), 1e-9)
        return tiles @ patches.T

    raw = score(gray)
    if raw.max() > 0.73:
        match = raw
    elif raw.max() > 0.55:
        # Perspective shifts fine markings by a pixel. Require both local
        # texture agreement and a stronger match after light smoothing.
        smooth = Image.fromarray(gray.astype(np.uint8)).filter(ImageFilter.GaussianBlur(1))
        match = np.where(raw > 0.55, score(np.asarray(smooth)), 0)
        if match.max() <= 0.82:
            return None
    else:
        return None
    j, i = np.unravel_index(match.argmax(), match.shape)
    return int(u[i]+6), int(v[i]+6), templates[j][2]


def _index_pixels(encoded):
    if not encoded:
        return None
    try:
        with Image.open(io.BytesIO(base64.b64decode(encoded, validate=True))) as raw:
            rgb = raw.convert("RGB")
    except (OSError, ValueError, TypeError):
        return None
    w, h = rgb.size
    if min(w, h) < 96:
        return None
    scale = max(w, h) / 256
    pixels = np.asarray(rgb.resize((round(w / scale), round(h / scale))), dtype=float)
    return rgb, scale, pixels


def has_textured_peer(encoded, region):
    """Require a second similar patch before moving to compare obscured alternatives."""
    frame = _index_pixels(encoded)
    if frame is None:
        return False
    _, scale, pixels = frame
    u = round((region["x0"] + region["x1"]) / (2 * scale))
    v = round((region["y0"] + region["y1"]) / (2 * scale))
    size = round((region["x1"] - region["x0"]) / scale)
    return _textured_peer(pixels.mean(axis=2), [(u, v, size)]) is not None


def visual_index(encoded, *, threshold=23, limit=9, additional=()):
    """Return overhead context, detail crops and native pixel boxes from RGB edges only."""
    frame = _index_pixels(encoded)
    if frame is None:
        return None
    rgb, scale, pixels = frame
    w, h = rgb.size
    edge = (
        np.maximum(
            np.abs(pixels[1:, 1:] - pixels[1:, :-1]).max(axis=2),
            np.abs(pixels[1:, 1:] - pixels[:-1, 1:]).max(axis=2),
        )
        > threshold
    )
    if threshold == 23:
        # Surface interiors can differ mainly in saturation. Bridge weak
        # outlines using a scene-relative chroma mask.
        chroma = np.ptp(pixels[1:, 1:], axis=2)
        edge |= chroma > max(50, np.median(chroma) + 25)
    height, width = edge.shape
    boxes = []
    split_limits = {}
    for row, col in zip(*np.nonzero(edge), strict=True):
        if not edge[row, col]:
            continue
        stack = [(int(row), int(col))]
        edge[row, col] = False
        rows, cols = [], []
        while stack:
            y, x = stack.pop()
            rows.append(y)
            cols.append(x)
            for v in range(max(y - 1, 0), min(y + 2, height)):
                for u in range(max(x - 1, 0), min(x + 2, width)):
                    if edge[v, u]:
                        edge[v, u] = False
                        stack.append((v, u))
        left, right, top, bottom = min(cols), max(cols), min(rows), max(rows)
        dx, dy = right - left + 1, bottom - top + 1
        if min(dx, dy) < 4 or max(dx, dy) > 64 or len(rows) < 12 or max(dx, dy) > 3 * min(dx, dy):
            continue
        # Touching outlines can join two adjacent objects. Split at a narrow neck.
        long, short = (rows, cols) if dy >= dx else (cols, rows)
        extent = max(dx, dy)
        if extent >= 1.55 * min(dx, dy) and extent >= 20:
            counts = np.bincount(np.asarray(long) - min(long))
            k = min(range(extent // 3, 2 * extent // 3), key=lambda j: counts[j] + abs(j - extent / 2) * 0.65)
            if counts[k] <= 0.55 * min(max(counts[:k]), max(counts[k + 1 :])):
                coord = np.asarray(long)
                for side in (coord <= min(long) + k, coord > min(long) + k):
                    a, b = coord[side], np.asarray(short)[side]
                    if len(a) < 22 or min(np.ptp(a), np.ptp(b)) < 6:
                        continue
                    u, v = (a.min() + a.max() + 2) // 2, (b.min() + b.max() + 2) // 2
                    x, y = (v, u) if dy >= dx else (u, v)
                    boxes.append((len(a), int(x), int(y), int(max(np.ptp(a), np.ptp(b))) + 1))
                continue
        if threshold == 23 and max(dx, dy) >= 18 and (pieces := _split_outline(rows, cols)):
            boxes.extend(pieces)
            # Keep all four depth-window corners on this side of the
            # perpendicular bisector. A taller neighbor can otherwise
            # attract the foreground estimate even after RGB separation.
            a, b = pieces
            du, dv = abs(a[1] - b[1]), abs(a[2] - b[2])
            radius = (du**2 + dv**2) / (2 * (du + dv))
            for _, u, v, _ in pieces:
                split_limits[u, v] = max(3, math.floor(radius * scale))
            continue
        boxes.append((len(rows), (left + right + 2) // 2, (top + bottom + 2) // 2, max(dx, dy)))
    # Thin vertical items have small, dark silhouettes that can merge with
    # nearby outlines. Find isolated high-contrast cores at the native scale.
    if threshold == 23:
        gray = pixels.mean(axis=2)
        for y, x in zip(*np.nonzero(gray < 38), strict=True):
            if y < 6 or x < 6 or y >= height - 6 or x >= width - 6:
                continue
            window = gray[y - 6 : y + 7, x - 6 : x + 7]
            if (window[4:9, 4:9] < 55).sum() < 10 or (window < 60).sum() > 55:
                continue
            border = np.concatenate([window[0], window[-1], window[:, 0], window[:, -1]])
            if border.mean() < 135 or border.std() > 36:
                continue
            yy, xx = np.nonzero(window[2:-2, 2:-2] < 55)
            boxes.append((60, int(round(x + xx.mean() - 4)), int(round(y + yy.mean() - 4)), 7))
    chosen = []
    for _, x, y, size in sorted(
        boxes, key=lambda b: (0.30 * height < b[2] < 0.78 * height, b[0]), reverse=True
    ):
        if all(math.hypot(x - u, y - v) > min(size, s) * 0.65 for u, v, s in chosen):
            chosen.append((x, y, size))
        if len(chosen) == limit:
            break
    if threshold == 23 and (split_limits or sum(
        s >= 16 and 0.4 * height < y < 0.75 * height for x, y, s in chosen
    ) < 3):
        # Busy backgrounds can connect otherwise distinct outlines. Keep
        # the small lower-contrast components as well as the strong edges.
        strong = visual_index(encoded, threshold=55)
        if strong:
            for region in strong[0].values():
                x = round((region["x0"] + region["x1"]) / (2 * scale))
                y = round((region["y0"] + region["y1"]) / (2 * scale))
                size = round((region["x1"] - region["x0"]) / scale) - 2
                if size >= 16:
                    chosen = [
                        (u, v, s)
                        for u, v, s in chosen
                        if s >= 0.5 * size or math.hypot(x - u, y - v) > size / 2
                    ]
                if len(chosen) < limit and all(
                    math.hypot(x - u, y - v) > min(size, s) * 0.65 for u, v, s in chosen
                ):
                    chosen.append((x, y, size))
    # A small edge feature embedded in a larger region is not a separate
    # placement target. Preserve isolated small items and adjacent peers.
    chosen = [
        (x,y,size) for x,y,size in chosen
        if not any(s >= 24 and size <= s/3 and max(abs(x-u),abs(y-v)) <= s/2
                   for u,v,s in chosen)
    ]
    if not chosen:
        return None
    if threshold == 23 and len(chosen) < limit:
        peer = _textured_peer(gray, chosen)
        if peer:
            chosen.append(peer)
    count = len(chosen) + len(additional)
    sheet = Image.new("RGB", (256, max(256, 85*((count+2)//3))), "#181818")
    draw = ImageDraw.Draw(sheet)
    regions = {}

    def tile(i, tag, x, y, margin):
        crop = rgb.crop((x - margin, y - margin, x + margin, y + margin))
        a, b = 85 * (i % 3), 85 * (i // 3)
        sheet.paste(crop.resize((70, 70)), (a + 7, b))
        draw.text((a + 7, b + 71), f"{tag}  {x},{y}", fill="#ffe46a")

    for i, (u, v, size) in enumerate(sorted(chosen, key=lambda p: (p[1], p[0]))):
        x, y = round(u * scale), round(v * scale)
        half = min(15, max(3, round((size / 2 + 1) * scale)))
        half = min(half, split_limits.get((u, v), half))
        # Avoid sampling a taller neighbor through the corner of a small box.
        if size <= 12:
            spacing = min(
                (max(abs(u - u2), abs(v - v2)) for u2, v2, _ in chosen if (u, v) != (u2, v2)), default=64
            )
            half = min(half, max(3, int(spacing * scale / 2) - 1), max(4, round(size * 0.42 * scale)))
        tag = chr(65 + i)
        regions[tag] = {
            "x0": max(0, x - half),
            "y0": max(0, y - half),
            "x1": min(w - 1, x + half),
            "y1": min(h - 1, y + half),
        }
        tile(i, tag, x, y, round(max(10, size * 0.7) * scale))
    for i, patch in enumerate(additional, start=len(regions)):
        tag = chr(65 + i)
        regions[tag] = patch
        tile(i, tag, (patch["x0"] + patch["x1"])//2, (patch["y0"] + patch["y1"])//2,
             round(max(10*scale, (patch["x1"] - patch["x0"]) * 0.7)))
    if threshold == 23:
        sheet = _indexed_scene(rgb, regions, sheet)
    buf = io.BytesIO()
    sheet.save(buf, format="PNG")
    return regions, base64.b64encode(buf.getvalue()).decode()


def between_candidates(regions):
    """Nearest bracketing pairs in image space, independent of object categories."""
    centers = {k: np.array([r["x0"] + r["x1"], r["y0"] + r["y1"]]) / 2 for k, r in regions.items()}
    matches = {}
    for k, p in centers.items():
        options = []
        for a, u in centers.items():
            for b, v in centers.items():
                if a >= b or k in (a, b):
                    continue
                axis = v - u
                d2 = float(axis @ axis)
                if d2 == 0:
                    continue
                t = float((p - u) @ axis) / d2
                error = np.linalg.norm(p - u - t * axis)
                if 0.25 <= t <= 0.75 and error < 0.15 * math.sqrt(d2):
                    options.append((error + 0.1 * math.sqrt(d2), a, b))
        if options:
            _, a, b = min(options)
            matches[k] = [a, b]
    return matches


def front_projections(size, pose, centers):
    """Project same-step centers, retaining only positive camera depth."""
    if not pose or not all(k in pose for k in ("pos", "quat_wxyz", "fovy_deg")):
        return {}
    w, h = size
    axes = quat_to_rotmat(pose["quat_wxyz"])
    focal = 0.5 * h / math.tan(math.radians(pose["fovy_deg"]) / 2)
    boxes = {}
    for tag, point in centers.items():
        x, y, z = axes.T @ (np.asarray(point) - pose["pos"])
        if z >= -0.001:
            continue
        u = round((w-1)/2 - x*focal/z)
        v = round((h-1)/2 + y*focal/z)
        if 0 <= u < w and 0 <= v < h:
            boxes[tag] = (u, v)
    return boxes


def sweep_windows(size, pose, start, end, radius, z):
    """Cover the per-axis servo path with up to four overlapping depth windows."""
    if not pose or not pose.get("quat_wxyz") or quat_to_rotmat(pose["quat_wxyz"])[2, 2] < 0.999:
        return []
    origin = np.asarray(start[:2])
    delta = np.subtract(end[:2], origin)
    length = float(max(abs(delta)))
    if radius <= 0 or not math.isfinite(length):
        return []
    # The shorter axis reaches its destination first. Checking the entire
    # start-to-end rectangle would include unrelated obstructions off the path.
    for count in range(1, 5):
        boxes = []
        a = origin
        for step in range(1, count+1):
            b = origin + np.sign(delta) * np.minimum(abs(delta), length * step/count)
            lo, hi = np.minimum(a, b)-radius, np.maximum(a, b)+radius
            corners = {(x, y): (x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])}
            pixels = front_projections(size, pose, corners)
            if len(pixels) != 4:
                return []
            u, v = zip(*pixels.values(), strict=True)
            if max(max(u)-min(u), max(v)-min(v)) >= 32:
                break
            boxes.append(dict(x0=min(u), x1=max(u), y0=min(v), y1=max(v)))
            a = b
        else:
            return boxes
    return []


def front_visibility(tag, boxes, size, expected, sample, step):
    """Reject missing, clipped, overlapping or depth-inconsistent front views."""
    if tag not in boxes:
        return "outside"
    w, h = size
    u, v = boxes[tag]
    if min(u, w-1-u) < w//16 or min(v, h-1-v) < h//12:
        return "clipped"
    if any(key != tag and abs(x-u) < w/24 and abs(y-v) < h/18 for key, (x, y) in boxes.items()):
        return "overlap"
    measured = xyz(sample.get("center_3d"))
    if step is None or sample.get("step") != step or measured is None:
        return "unverified"
    if sample.get("center_on_robot") or sample.get("closest_on_robot"):
        return "occluded"
    # The center ray returns the visible surface, offset from the grasp axis.
    if math.dist(expected, measured) > 0.05:
        return "depth_conflict"
    return "visible"


def front_sheet(encoded, pose, centers):
    """Build front crops for the supplied candidate centers."""
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as raw:
        rgb = raw.convert("RGB")
    w, h = rgb.size
    boxes = front_projections(rgb.size, pose, centers)
    if not boxes:
        return None
    sheet = Image.new("RGB", (128*min(4, len(boxes)), 180*((len(boxes)+3)//4)), "#181818")
    draw = ImageDraw.Draw(sheet)
    for i, (tag, (u, v)) in enumerate(boxes.items()):
        x, y = 128*(i%4), 180*(i//4)
        crop = rgb.crop((u-w//16, v-h//12, u+w//16, v+h//12))
        sheet.paste(crop.resize((126, 162)), (x, y))
        draw.text((x+5, y+163), tag, fill="white")
    buf = io.BytesIO()
    sheet.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()


def front_context(encoded, pixels):
    """Retain the full front image and magnify the base of up to three visible objects."""
    if not pixels or not encoded:
        return encoded
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as source:
        rgb = source.convert("RGB")
    w, h = rgb.size
    cell = w // 3
    if cell < 32 or h < 32:
        return encoded
    result = Image.new("RGB", (w, h + cell + 20), "#181818")
    result.paste(rgb)
    draw = ImageDraw.Draw(result)
    for i, (tag, (u, v)) in enumerate(list(pixels.items())[:3]):
        # Show more below the center so a thin support remains visible.
        # Pillow pads outside pixels instead of shifting the aim at a border.
        span = min(w, h) // 4
        left, top = u - span // 2, v - 3 * span // 8
        crop = rgb.crop((left, top, left + span, top + span))
        result.paste(crop.resize((cell - 2, cell - 2)), (i * cell + 1, h + 20))
        draw.text((i * cell + cell // 2, h + 10), tag, anchor="mm", fill="#FFE275")
    buf = io.BytesIO()
    result.save(buf, "PNG")
    return base64.b64encode(buf.getvalue()).decode()


def comparison_sheet(images, regions, front_pixels, visibility):
    """Pair the full live index with only depth-consistent front projections."""
    if not regions or not images.get("birdview"):
        return None
    overhead = Image.open(io.BytesIO(base64.b64decode(images["birdview"]))).convert("RGB")
    front = (Image.open(io.BytesIO(base64.b64decode(images["agentview"]))).convert("RGB")
             if images.get("agentview") else None)
    cols = min(3, len(regions))
    sheet = Image.new("RGB", (cols * 192, 136 * math.ceil(len(regions) / cols)), "#181818")
    draw = ImageDraw.Draw(sheet)
    for index, (tag, box) in enumerate(regions.items()):
        x, y = (index % cols) * 192, (index // cols) * 136
        patch = overhead.crop((box["x0"], box["y0"], box["x1"]+1, box["y1"]+1))
        sheet.paste(patch.resize((84, 84)), (x+2, y+16))
        if front and visibility.get(tag) == "visible" and tag in front_pixels:
            u, v = front_pixels[tag]
            dx, dy = front.width//16, front.height//12
            patch = front.crop((u-dx, v-dy, u+dx, v+dy))
            sheet.paste(patch.resize((94, 116)), (x+90, y))
        draw.text((x+4, y+116), tag, fill="white")
    buf = io.BytesIO()
    sheet.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()
