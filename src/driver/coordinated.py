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
from PIL import Image, ImageDraw, ImageFilter

from driver.grounding import xyz
from driver.skills import Halt, Skills


@dataclass(frozen=True)
class Region:
    camera: str
    box: tuple[int, int, int, int]
    hue: int
    radius: int = 3

    def patch(self, part=0.5):
        """Pick a small depth window along the region's longer axis."""
        x, y, w, h = self.box
        u = round(x + (w - 1) * (part if w >= h else 0.5))
        v = round(y + (h - 1) * (part if h > w else 0.5))
        r = self.radius
        return dict(x0=u-r, y0=v-r, x1=u+r, y1=v+r)


def _rgb(encoded):
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as frame:
        return frame.convert("RGB")


def _colors(frame, grid=128):
    """Small hue map. Discard near-neutral surfaces and poorly lit pixels."""
    frame = frame.resize((grid, grid))
    hue, saturation, value = np.asarray(frame.convert("HSV"), dtype=int).transpose(2, 0, 1)
    return hue, (saturation >= 100) & (value >= 65)


def _hue_gap(a, b):
    return abs((a - b + 128) % 256 - 128)


def regions(camera, frame, *, grid=128):
    """Locate compact, connected patches of any hue. Ignore partial edge views."""
    hue, remaining = _colors(frame, grid)
    found = []
    owner = np.full(hue.shape, -1, dtype=int)
    for row, col in zip(*remaining.nonzero(), strict=True):
        if not remaining[row, col]:
            continue
        color = int(hue[row, col])
        stack = [(int(row), int(col))]
        remaining[row, col] = False
        ys, xs = [], []
        adjacent = set()
        while stack:
            y, x = stack.pop()
            ys.append(y)
            xs.append(x)
            for v, u in ((y-1, x), (y+1, x), (y, x-1), (y, x+1)):
                if not (0 <= v < grid and 0 <= u < grid):
                    continue
                if owner[v, u] >= 0:
                    adjacent.add(owner[v, u])
                elif remaining[v, u] and _hue_gap(hue[v, u], color) <= 14:
                    remaining[v, u] = False
                    stack.append((v, u))
        left, top = min(xs), min(ys)
        w, h = max(xs) - left + 1, max(ys) - top + 1
        if (min(w, h) < 6 or len(xs) < 0.52*w*h or max(w, h) > 5*min(w, h)
                or min(left, top, grid-left-w, grid-top-h) < 1):
            continue
        box = tuple(round(val*size/grid) for val, size in zip((left, top, w, h), frame.size*2, strict=True))
        if min(box[2:]) >= 16:
            # The first pixel can be a blend with the background. Unwrap around
            # the seed so the median also works for red across the hue boundary.
            offsets = (hue[ys, xs] - color + 128) % 256 - 128
            shade = (color + round(float(np.median(offsets)))) % 256
            # A tinted first pixel can split off a shadow. Suppress a second
            # label only inside a touching region of the same median color.
            for i in adjacent:
                x, y, w, h = found[i].box
                if (_hue_gap(shade, found[i].hue) <= 10 and x <= box[0] and y <= box[1]
                        and box[0]+box[2] <= x+w and box[1]+box[3] <= y+h):
                    owner[ys, xs] = i
                    break
            else:
                owner[ys, xs] = len(found)
                found.append(Region(camera, box, shade))
    return sorted(found, key=lambda r: r.box[2]*r.box[3], reverse=True)[:5]


def index_views(images, arms, *, allow_empty_wrist=False, supports_only=False):
    """Use wrist views for occluded objects, overhead for planar supports."""
    cameras = ["birdview", *(f"{arm}_eye_in_hand" for arm in arms)]
    if len(arms) != 2 or not all(images.get(cam) for cam in cameras):
        return {}, []
    index = {}
    blocks = []
    for camera in cameras:
        frame = _rgb(images[camera])
        # A held load still needs a visible wrist image, but it is no longer
        # a pick candidate. Only label the current support choices on recovery.
        label = camera == "birdview" or not supports_only
        boxes = regions(camera, frame) if label else []
        if label and not boxes and (camera == "birdview" or not allow_empty_wrist):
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


def wrist_patch(image, source):
    """Find a solid interior patch of the selected color near the grasp axis."""
    if not image:
        return None
    frame = _rgb(image)
    hues, vivid = _colors(frame)
    matches = vivid & (_hue_gap(hues, source.hue) < 16)
    interior = Image.fromarray(matches.astype(np.uint8)).filter(ImageFilter.MinFilter(9))
    rows, cols = np.nonzero(np.asarray(interior))
    if not len(rows):
        return None
    radius = np.hypot(rows + 0.5 - 64, cols + 0.5 - 64)
    i = int(np.argmin(radius))
    if radius[i] > 32:
        return None
    u = int((cols[i] + 0.5) * frame.width / 128)
    v = int((rows[i] + 0.5) * frame.height / 128)
    return Region(source.camera, (u, v, 1, 1), source.hue)


def supported_lift(before, after, start, end):
    """The measured surface must rise with the hand, remaining near its fingers."""
    if not before or not after:
        return False
    return (math.dist(before, start) <= 0.055 and math.dist(after, end) <= 0.055
            and after[2] - before[2] >= 0.025
            and math.dist(np.subtract(after, before), np.subtract(end, start)) <= 0.015)


async def wrist_surface(source, ground, read):
    patch = wrist_patch(ground.images.get(source.camera), source)
    return await read(patch, 0.5) if patch else None


def closure(result, arm):
    ratio = result.get("arms", {}).get(arm, {}).get("gripper_ratio")
    if (isinstance(ratio, (int, float)) and not isinstance(ratio, bool)
            and 0.12 < ratio < 0.94):
        return ratio
    return None


def both_open(feedback, arms):
    for arm in arms:
        ratio = feedback.get("arms", {}).get(arm, {}).get("gripper_ratio")
        if not isinstance(ratio, (int, float)) or isinstance(ratio, bool) or not 0 <= ratio <= 0.15:
            return False
    return True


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
        "description": "Two top-down transfers, one per arm. For a stack, set arrangement=stack, "
                       "list the base first and the top second, both with the same overhead marker. "
                       "Otherwise place separately, on shared or separate supports. Call alone.",
        "parameters": {"type": "object", "required": ["moves"], "properties": {
            "arrangement": {"type": "string", "enum": ["separate", "stack"],
                            "description": "Default separate. Stack moves the base before the top."},
            "moves": {"type": "array", "items": item, "minItems": 2, "maxItems": 2},
        }},
    }}


@dataclass(frozen=True)
class Pick:
    start: list
    point: list
    floor: float
    height: float


async def measure_pick(state, src, read):
    pos = xyz(state.get("ee_pos"))
    readings = [state.get(key) for key in ("tilt_deg", "gripper_ratio", "ee_z_above_floor_m")]
    if (not pos or not all(type(x) in (float, int) and math.isfinite(x) for x in readings)
            or not 0 <= readings[0] <= 10 or not 0 <= readings[1] <= 0.15):
        return None, "need open downward-facing hands and measured floor"
    floor = pos[2] - state["ee_z_above_floor_m"]
    point = await read(src, 0.5)
    if not point or not 0.015 <= point[2] - floor <= 0.075:
        return None, "source depth or height unsupported"
    if math.dist(pos[:2], point[:2]) > 0.12:
        return None, "source outside local wrist workspace"
    height = point[2] - floor
    return Pick(pos, [*point[:2], floor + 0.55 * height], floor, height), None


async def plan(pairs, proprio, read, *, explain=False):
    """Measure the selected regions using only same-frame RGB-D and proprioception."""
    starts, picks, goals, heights = {}, {}, {}, {}
    a = next(iter(pairs))
    b = next(reversed(pairs))
    shared = a != b and pairs[a][1] == pairs[b][1]
    for arm, (src, dest) in pairs.items():
        measured, error = await measure_pick(proprio.get(arm) or {}, src, read)
        if error:
            return None, error
        starts[arm], picks[arm] = measured.start, measured.point
        floor, heights[arm] = measured.floor, measured.height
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
        distance = math.dist(picks[arm][:2], goals[arm][:2])
        if distance > 0.25:
            detail = (f" for {arm}. Measured XY travel {distance:.3f} m exceeds 0.250 m."
                      if explain else "")
            return None, "destination outside local transfer workspace" + detail
        goals[arm][2] += heights[arm] * 0.55 + 0.009
    for start, end in ((starts, picks), (picks, goals)):
        if a != b and separate((start[a], end[a]), (start[b], end[b])) < 0.14:
            return None, "crossing or closely spaced paths"
        if a == b:
            for arm, state in proprio.items():
                if arm == a:
                    continue
                idle = xyz(state.get("ee_pos"))
                if not idle or separate((start[a], end[a]), (idle, idle)) < 0.14:
                    return None, "insufficient idle arm clearance"
    clearance = max(max(picks[k][2], goals[k][2]) + heights[k] + 0.035 for k in pairs)
    above = {arm: [*p[:2], clearance] for arm, p in picks.items()}
    carry = {arm: [*p[:2], clearance] for arm, p in goals.items()}
    return {"align": above, "descend": picks, "lift": above, "transport": carry, "lower": goals}, None


def stalled_approach(pos, target, previous, tolerance):
    """An open hand near pinch height is hardly moving despite a large lateral error."""
    return (abs(pos[2] - target[2]) <= tolerance
            and math.dist(pos[:2], target[:2]) > 2 * tolerance
            and math.dist(pos, previous) < tolerance / 2)


async def execute(pairs, waypoints, ground, act, log, read, *, schedule=None, path_heights=None,
                  confirm=None, carrying=None):
    """Stop both hands together on rejection, loss of grip, stall or termination."""
    arms = tuple(pairs)
    if path_heights:
        for phase in ("lift", "transport"):
            waypoints[phase] = {k: [*p[:2], max(p[2], path_heights.get(k, p[2]))]
                                for k, p in waypoints[phase].items()}
    closed = dict(carrying or {})

    async def travel(phase, grip, step):
        targets = waypoints[phase]
        previous = None
        tolerance = 0.008
        # Inspect the final observation too, without issuing a fourteenth command.
        for attempt in range(14):
            positions = ground.positions
            if not all(arm in positions for arm in arms):
                return "missing pose"
            error = max(max(abs(x-y) for x, y in zip(positions[k], targets[k], strict=True))
                        for k in arms)
            # Lateral momentum can move the load during opening even when
            # the fingers are already inside the destination tolerance.
            braking = phase == "lower" and previous and any(
                math.dist(positions[k][:2], previous[k][:2]) > tolerance for k in arms
            )
            if error <= tolerance and not braking:
                return None
            if attempt == 13:
                if braking and error <= tolerance:
                    return "lateral motion still above release tolerance"
                residual = {
                    arm: [round(t - p, 5) for t, p in zip(targets[arm], positions[arm], strict=True)]
                    for arm in arms
                }
                return f"waypoint did not converge. Remaining world XYZ offsets (m) {residual}"
            commands = bounded_commands(positions, targets, ground.limits, grip, step, previous)
            if previous and phase == "descend":
                for arm, target in targets.items():
                    if stalled_approach(positions[arm], target, previous[arm], tolerance):
                        # Unload the fingertips before trying to descend again.
                        commands["arms"][arm]["delta_pos"][2] = min(
                            tolerance, ground.limits[arm]["max_delta_pos_m"][2]
                        )
            previous = positions
            result, done = await act(commands, phase)
            if done or result["outcome"] == "rejected":
                return "interrupted"
            if grip:
                for arm in arms:
                    ratio = closure(result, arm)
                    if ratio is None or abs(ratio - closed[arm]) > 0.10:
                        return "unstable grip"

    async def surfaces():
        return {arm: await wrist_surface(src, ground, read) for arm, (src, _) in pairs.items()}

    tick = 0
    done = False

    async def approach(group):
        if group != arms:
            raise Halt("invalid hand group")
        for phase, step in (("align", 0.04), ("descend", 0.03)):
            if issue := await travel(phase, 0.0, step):
                raise Halt(f"{phase}: {issue}")

    async def close(group):
        nonlocal closed, tick
        for tick in range(1, 10):
            result, ended = await act({"arms": {arm: {"gripper": 1.0} for arm in group}}, "close")
            if ended or result["outcome"] == "rejected":
                raise Halt("close interrupted")
            previous, closed = closed, {arm: closure(result, arm) for arm in group}
            if tick >= 3 and None in closed.values():
                raise Halt("empty or blocked grasp")
            if tick >= 3 and all(previous[k] is not None and abs(closed[k] - previous[k]) <= 0.01
                                 for k in group):
                return
        raise Halt("grip did not settle")

    async def lift(group):
        origin = ground.positions
        before = await surfaces()
        if not all(before.values()):
            raise Halt("grasp unconfirmed")
        if issue := await travel("lift", 1.0, 0.04):
            raise Halt(f"lift: {issue}")
        after = await surfaces()
        checks = {}
        for arm in group:
            checks[arm] = {
                "lift_m": round(ground.positions[arm][2] - origin[arm][2], 4),
                "surface_lift_m": round(after[arm][2] - before[arm][2], 4) if after[arm] else None,
                "wrist_match": supported_lift(before[arm], after[arm], origin[arm], ground.positions[arm]),
                "closure": closed[arm],
                "close_actions": tick,
            }
        log(checks)
        if any(c["lift_m"] < 0.025 or not c["wrist_match"] for c in checks.values()):
            raise Halt("lift unconfirmed")

    async def carry(group):
        if issue := await travel("transport", 1.0, 0.04):
            raise Halt(f"transport: {issue}")

    async def lower(group):
        if issue := await travel("lower", 1.0, 0.03):
            raise Halt(f"lower: {issue}")

    async def release(group):
        nonlocal done
        for _ in range(2):
            result, done = await act({"arms": {arm: {"gripper": 0.0} for arm in group}}, "release")
            if result["outcome"] == "rejected":
                raise Halt("release rejected")
            if both_open(result, group):
                return
            if done:
                break
        raise Halt("release unconfirmed")

    async def settle(group):
        nonlocal done
        for _ in range(4):
            if done:
                break
            if confirm:
                await confirm(group)
            result, done = await act({"arms": {arm: {} for arm in group}}, "settle")
            if result["outcome"] == "rejected":
                raise Halt("settling interrupted")
            if not both_open(result, group):
                raise Halt("release unconfirmed")

    motions = Skills(approach, close, lift, carry, lower, release, settle)
    try:
        await motions.perform(schedule if schedule is not None else (("pick", arms), ("place", arms)),
                              carrying=tuple(closed))
    except Halt as error:
        return str(error)
    return "hands opened" if done else "placement unconfirmed"
