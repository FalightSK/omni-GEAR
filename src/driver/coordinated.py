"""Observation-based two-arm transfers for separated, top-down grasps.

The driver proposes image regions. The model assigns them to arms and goals.
No backend, task configuration or object identities enter this module.
"""

from __future__ import annotations

import base64
import io
import math
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw

from driver.grounding import xyz


@dataclass(frozen=True)
class Region:
    camera: str
    box: tuple[int, int, int, int]
    hue: int

    def patch(self, part=0.5):
        """Pick a small depth window along the region's longer axis."""
        x, y, w, h = self.box
        u = round(x + (w - 1) * (part if w >= h else 0.5))
        v = round(y + (h - 1) * (part if h > w else 0.5))
        return dict(x0=u-3, y0=v-3, x1=u+3, y1=v+3)


def _rgb(encoded):
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as frame:
        return frame.convert("RGB")


def _colors(frame):
    """Small hue map. Discard near-neutral surfaces and poorly lit pixels."""
    frame = frame.resize((128, 128))
    hue, saturation, value = np.asarray(frame.convert("HSV"), dtype=int).transpose(2, 0, 1)
    return hue, (saturation >= 100) & (value >= 65)


def _hue_gap(a, b):
    return abs((a - b + 128) % 256 - 128)


def regions(camera, frame):
    """Locate compact, connected patches of any hue. Ignore partial edge views."""
    hue, remaining = _colors(frame)
    found = []
    for row, col in zip(*remaining.nonzero(), strict=True):
        if not remaining[row, col]:
            continue
        color = int(hue[row, col])
        stack = [(int(row), int(col))]
        remaining[row, col] = False
        ys, xs = [], []
        while stack:
            y, x = stack.pop()
            ys.append(y)
            xs.append(x)
            for v, u in ((y-1, x), (y+1, x), (y, x-1), (y, x+1)):
                if (0 <= v < 128 and 0 <= u < 128 and remaining[v, u]
                        and _hue_gap(hue[v, u], color) <= 14):
                    remaining[v, u] = False
                    stack.append((v, u))
        left, top = min(xs), min(ys)
        w, h = max(xs) - left + 1, max(ys) - top + 1
        if (min(w, h) < 6 or len(xs) < 0.52*w*h or max(w, h) > 5*min(w, h)
                or min(left, top, 128-left-w, 128-top-h) < 1):
            continue
        box = tuple(round(val*size/128) for val, size in zip((left, top, w, h), frame.size*2, strict=True))
        if min(box[2:]) >= 16:
            found.append(Region(camera, box, color))
    return sorted(found, key=lambda r: r.box[2]*r.box[3], reverse=True)[:5]


def index_views(images, arms):
    """Use wrist views for occluded objects, overhead for planar supports."""
    cameras = ["birdview", *(f"{arm}_eye_in_hand" for arm in arms)]
    if len(arms) != 2 or not all(images.get(cam) for cam in cameras):
        return {}, []
    index = {}
    blocks = []
    for camera in cameras:
        frame = _rgb(images[camera])
        boxes = regions(camera, frame)
        if not boxes:
            return {}, []
        panel = frame.resize((256, 256))
        draw = ImageDraw.Draw(panel)
        for region in boxes:
            tag = chr(ord("A") + len(index))
            index[tag] = region
            x, y, w, h = region.box
            a, b = int(x*256/frame.width), int(y*256/frame.height)
            draw.rectangle((a, b, (x+w)*256/frame.width, (y+h)*256/frame.height), outline="white")
            ty = max(0, b-15)
            draw.rectangle((a, ty, a+14, ty+14), fill="black")
            draw.text((a+3, ty), tag, fill="white")
        buffer = io.BytesIO()
        panel.save(buffer, format="PNG")
        encoded = base64.b64encode(buffer.getvalue()).decode("ascii")
        blocks.extend([{"type": "text", "text": f"camera: {camera}"},
                       {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{encoded}"}}])
    return index, blocks


def supported_lift(image, hue):
    """Check whether the selected appearance still fills the center of the closing hand."""
    if not image:
        return False
    hues, vivid = _colors(_rgb(image))
    return bool(np.mean((vivid & (_hue_gap(hues, hue) < 16))[44:84, 44:84]) > 0.55)


def assignment(moves, arms, index):
    if not isinstance(moves, list) or len(moves) != 2 or len(arms) != 2:
        return None
    pairs = {}
    for move in moves:
        if not isinstance(move, dict):
            return None
        arm = move.get("arm")
        src = index.get(str(move.get("source", "")).strip().upper())
        dest = index.get(str(move.get("destination", "")).strip().upper())
        if (not isinstance(arm, str) or arm not in arms or arm in pairs or not src or not dest
                or src.camera != f"{arm}_eye_in_hand" or dest.camera != "birdview"):
            return None
        pairs[arm] = (src, dest)
    return pairs


def measured_point(data, step):
    point = xyz(data.get("center_3d"))
    if (step is None or data.get("step") != step or data.get("outcome") != "completed"
            or data.get("center_on_robot") or data.get("closest_on_robot") or not point):
        return None
    surface = [xyz(p.get("xyz")) for p in data.get("points", []) if isinstance(p, dict)]
    if len(surface) < 4 or any(not p or abs(p[2] - point[2]) > 0.008 for p in surface):
        return None
    return point


def separate(first, second):
    """Closest planar distance of two synchronously interpolated paths."""
    a, b = (np.subtract(p[:2], q[:2]) for p, q in zip(first, second, strict=True))
    velocity = b - a
    t = np.clip(-(a @ velocity) / max(1e-12, velocity @ velocity), 0, 1)
    return float(np.linalg.norm(a + t * velocity))


def bounded_commands(positions, targets, limits, grip, step, previous=None):
    """Proportional correction with velocity damping, respecting each arm's advertised limits."""
    commands = {}
    for arm, target in targets.items():
        bounds = np.minimum(step, limits[arm]["max_delta_pos_m"])
        error = np.subtract(target, positions[arm])
        travel = np.subtract(positions[arm], previous[arm]) if previous else np.zeros(3)
        delta = np.clip(error - 0.4*travel, -bounds, bounds)
        commands[arm] = {"delta_pos": delta.tolist(), "gripper": grip}
    return {"arms": commands}


def schema(arms):
    """The proposal is a driver helper, never a new MCP control mode."""
    item = {
        "type": "object",
        "properties": {
            "arm": {"type": "string", "enum": list(arms)},
            "source": {"type": "string", "description": "Letter on this arm's wrist image"},
            "destination": {"type": "string", "description": "Letter on the overhead image"},
        },
        "required": ["arm", "source", "destination"],
    }
    return {"type": "function", "function": {
        "name": "coordinated_transfer",
        "description": "Two simultaneous top-down pick and place moves, one per arm. "
                       "A broad shared support can receive both objects. Call alone.",
        "parameters": {"type": "object", "required": ["moves"], "properties": {
            "moves": {"type": "array", "items": item, "minItems": 2, "maxItems": 2},
        }},
    }}


async def plan(pairs, proprio, read):
    """Measure the selected regions using only same-frame RGB-D and proprioception."""
    starts, picks, goals, heights = {}, {}, {}, {}
    a, b = pairs
    shared = pairs[a][1] == pairs[b][1]
    for arm, (src, dest) in pairs.items():
        state = proprio.get(arm) or {}
        pos = xyz(state.get("ee_pos"))
        if (not pos or state.get("tilt_deg", 90) > 10 or state.get("gripper_ratio", 1) > 0.15
                or not isinstance(state.get("ee_z_above_floor_m"), (float, int))):
            return None, "need open downward-facing hands and measured floor"
        starts[arm] = pos
        floor = pos[2] - state["ee_z_above_floor_m"]
        point = await read(src, 0.5)
        if not point or not 0.015 <= point[2] - floor <= 0.075:
            return None, "source depth or height unsupported"
        if math.dist(pos[:2], point[:2]) > 0.12:
            return None, "source outside local wrist workspace"
        height = point[2] - floor
        heights[arm] = height
        picks[arm] = [*point[:2], floor + height * 0.55]
        # Two separated interior points on a common support. Assign by travel
        # distance in world coordinates, independent of camera handedness.
        part = (0.19 if arm == a else 0.81) if shared else 0.5
        support = await read(dest, part)
        if not support or not -0.005 <= support[2] - floor <= 0.025:
            return None, "destination must be a measured low support"
        goals[arm] = support
    if shared and (math.dist(picks[a], goals[b]) + math.dist(picks[b], goals[a])
                   < math.dist(picks[a], goals[a]) + math.dist(picks[b], goals[b])):
        goals[a], goals[b] = goals[b], goals[a]
    for arm in pairs:
        if math.dist(picks[arm][:2], goals[arm][:2]) > 0.25:
            return None, "destination outside local transfer workspace"
        goals[arm][2] += heights[arm] * 0.55 + 0.009
    for start, end in ((starts, picks), (picks, goals)):
        if separate((start[a], end[a]), (start[b], end[b])) < 0.14:
            return None, "crossing or closely spaced paths"
    clearance = max(max(picks[k][2], goals[k][2]) + heights[k] + 0.035 for k in pairs)
    above = {arm: [*p[:2], clearance] for arm, p in picks.items()}
    carry = {arm: [*p[:2], clearance] for arm, p in goals.items()}
    return {"align": above, "descend": picks, "lift": above, "transport": carry, "lower": goals}, None


async def execute(pairs, waypoints, ground, act, log):
    """Stop both hands together on rejection, loss of grip, stall or termination."""
    arms = tuple(pairs)
    closed = {}

    async def travel(phase, grip, step):
        targets = waypoints[phase]
        previous = None
        for _ in range(13):
            positions = ground.positions
            if not all(arm in positions for arm in arms):
                return "missing pose"
            error = max(max(abs(x-y) for x, y in zip(positions[k], targets[k], strict=True))
                        for k in arms)
            if error <= 0.008:
                return None
            commands = bounded_commands(positions, targets, ground.limits, grip, step, previous)
            previous = positions
            result, done = await act(commands, phase)
            if done or result["outcome"] == "rejected":
                return "interrupted"
            if grip:
                for arm in arms:
                    ratio = result["arms"][arm].get("gripper_ratio")
                    if ratio is None or abs(ratio - closed[arm]) > 0.10:
                        return "unstable grip"
        return "waypoint did not converge"

    for phase, step in (("align", 0.04), ("descend", 0.03)):
        if issue := await travel(phase, 0.0, step):
            return f"{phase}: {issue}"
    for _ in range(3):
        result, done = await act({"arms": {arm: {"gripper": 1.0} for arm in arms}}, "close")
        if done or result["outcome"] == "rejected":
            return "close interrupted"
    for arm in arms:
        ratio = result["arms"][arm].get("gripper_ratio")
        if ratio is None or not 0.12 < ratio < 0.94:
            return "empty or blocked grasp"
        closed[arm] = ratio
    origin = ground.positions
    if issue := await travel("lift", 1.0, 0.04):
        return f"lift: {issue}"
    checks = {}
    for arm, (src, _) in pairs.items():
        checks[arm] = {
            "lift_m": round(ground.positions[arm][2] - origin[arm][2], 4),
            "wrist_match": supported_lift(ground.images.get(src.camera), src.hue),
            "closure": closed[arm],
        }
    log(checks)
    if any(c["lift_m"] < 0.025 or not c["wrist_match"] for c in checks.values()):
        return "lift unconfirmed"
    for phase, step in (("transport", 0.04), ("lower", 0.03)):
        if issue := await travel(phase, 1.0, step):
            return f"{phase}: {issue}"
    def both_open(feedback):
        for arm in arms:
            ratio = feedback.get("arms", {}).get(arm, {}).get("gripper_ratio")
            if not isinstance(ratio, (int, float)) or isinstance(ratio, bool) or not 0 <= ratio <= 0.15:
                return False
        return True

    for _ in range(2):
        result, done = await act({"arms": {arm: {"gripper": 0.0} for arm in arms}}, "release")
        if result["outcome"] == "rejected":
            return "release rejected"
        if both_open(result):
            # A falling object can take several control periods to reach its support.
            # Hold the current pose and preserve the open command. Never act after termination.
            for _ in range(4):
                if done:
                    break
                result, done = await act({"arms": {arm: {} for arm in arms}}, "settle")
                if result["outcome"] == "rejected":
                    return "settling interrupted"
                if not both_open(result):
                    return "release unconfirmed"
            return "hands opened" if done else "placement unconfirmed"
        if done:
            break
    return "release unconfirmed"
