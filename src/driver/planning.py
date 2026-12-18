"""Short-horizon planning from public RGB-D, Cartesian limits and arm feedback.

All coordinates are in the workspace frame. The projected corridor certifies only
the swept tool path visible to the camera, never the entire robot or scene.
"""
from __future__ import annotations

import base64
import io
import math
from dataclasses import dataclass

import numpy as np
from PIL import Image

from control.pose import is_unit_quat, quat_angle_rad, quat_from_rotmat, quat_to_rotmat
from driver.coordinated import separate
from driver.grounding import front_projections, xyz


@dataclass(frozen=True)
class Survey:
    peak: float | None
    windows: int
    reason: str = ""


def windows(size, pose, start, end, half_width, z, *, axis_first=False):
    """Tile the projected sweep with inclusive, at most 32x32 pixel, queries."""
    if (not pose or not xyz(pose.get("pos")) or type(pose.get("fovy_deg")) not in (int, float)
            or not 0 < pose["fovy_deg"] < 180):
        return []
    if not pose.get("quat_wxyz"):
        right, up = xyz(pose.get("image_right_world")), xyz(pose.get("image_up_world"))
        if not right or not up or abs(np.dot(right, up)) > 0.002 or np.cross(right, up)[2] < 0.999:
            return []
        frame = np.column_stack((right, up, np.cross(right, up)))
        pose = {**pose, "quat_wxyz": quat_from_rotmat(frame).tolist()}
    q = pose["quat_wxyz"]
    if (not isinstance(q, (list, tuple)) or len(q) != 4
            or not all(type(x) in (float, int) and math.isfinite(x) for x in q)
            or abs(math.hypot(*q)-1) > 0.001 or quat_to_rotmat(q)[2, 2] < 0.999):
        return []
    a = np.array(start[:2], dtype=float)
    b = np.array(end[:2], dtype=float)
    delta = b-a
    if not math.isfinite(half_width) or half_width <= 0 or not np.isfinite(delta).all():
        return []
    # The single-arm servo saturates each axis, so cover the corner too.
    corners = [a, b]
    if axis_first and min(abs(delta)) > 0.001 and abs(abs(delta[0])-abs(delta[1])) > 0.005:
        corners.insert(1, a + np.sign(delta)*min(abs(delta)))
    boxes = []
    for p, q in zip(corners[:-1], corners[1:], strict=True):
        lo, hi = np.minimum(p, q)-half_width, np.maximum(p, q)+half_width
        points = {(x, y): [x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])}
        pixels = front_projections(size, pose, points)
        if len(pixels) != 4:
            return []
        u, v = zip(*pixels.values(), strict=True)
        for x in range(min(u), max(u)+1, 32):
            for y in range(min(v), max(v)+1, 32):
                boxes.append(dict(x0=x, y0=y, x1=min(max(u), x+31), y1=min(max(v), y+31)))
    return boxes


def camera(ground, name="birdview"):
    return next((v["camera_pose"] for (cam, _), v in ground.cache.items()
                 if cam == name and v.get("camera_pose")), None)


async def survey(ctx, sample, start, end, *, radius, plane, reserve=0, axis_first=False):
    """Never fill a missing window with a floor estimate."""
    ground = ctx.grounding
    image = ground.images.get("birdview")
    if not image or sample is None or "read_depth" not in ctx.tool_names:
        return Survey(None, 0, "no overhead depth")
    with Image.open(io.BytesIO(base64.b64decode(image))) as im:
        size = im.size
    step = ground.step
    pose = camera(ground)
    if not pose and (ctx.recovery.depth_left or 0) > reserve:
        u, v = [n//2 for n in size]
        info = await sample(ctx, "birdview", dict(x0=u, y0=v, x1=u, y1=v))
        if info and info.get("step") == step:
            pose = info.get("camera_pose")
    boxes = windows(size, pose, start, end, radius, plane, axis_first=axis_first)
    if not boxes:
        return Survey(None, 0, "path outside calibrated view")
    if len(boxes) + reserve > (ctx.recovery.depth_left or 0):
        return Survey(None, 0, "insufficient depth budget")
    peak = -math.inf
    for i, box in enumerate(boxes, 1):
        data = await sample(ctx, "birdview", box)
        if (not data or step is None or data.get("step") != step or ground.step != step
                or data.get("outcome") != "completed" or data.get("camera_pose") != pose):
            return Survey(None, i, "missing or stale depth")
        if data.get("center_on_robot") or data.get("closest_on_robot"):
            return Survey(None, i, "occluded path")
        point = xyz(data.get("closest_3d"))
        if point is None or point[2] < plane - 0.012:
            return Survey(None, i, "outside support")
        # For the calibrated overhead view this is world Z. z_summary
        # is a distance along the optical axis and has a different origin.
        peak = max(peak, point[2])
    return Survey(peak, len(boxes))


def side_entry(ground, contact, clearance, opening, width):
    """Adjust the empty-hand waypoint when one flank of a tilted entry is crowded.

    Enter along the open fingers' center line and finish at the original
    measured pinch. Depth extrema are hints about nearby obstacles, never
    proof of collision-free motion.
    """
    x, y, z = contact
    nominal = (x - 0.055, y, z)
    if (not xyz([clearance, opening, width]) or width <= 0 or clearance <= 0
            or opening - width <= 0.020 or ground.step is None):
        return nominal
    sides = set()
    for (cam, _), data in ground.cache.items():
        if (cam != "birdview" or data.get("step") != ground.step
                or data.get("outcome") != "completed"
                or data.get("center_on_robot") or data.get("closest_on_robot")):
            continue
        for key in ("center_3d", "closest_3d"):
            p = xyz(data.get(key))
            if not p or p[2] < z or not clearance < x-p[0] <= 2*opening:
                continue
            if opening / 2 < abs(p[1]-y) <= 2*opening:
                sides.add(math.copysign(1, y-p[1]))
    if len(sides) != 1:
        return nominal
    # Rotate the direction of tilt about the vertical. A lateral shift by
    # itself still sweeps the palm through the original obstacle.
    angle = sides.pop() * math.radians(30)
    # Stage only the measured clearance plus one positioning tolerance
    # before the pinch, to avoid driving the tilted wrist out of reach.
    radius = clearance + 0.008
    return x - radius*math.cos(angle), y + radius*math.sin(angle), z


def entry_yaw(staging, pinch):
    return math.atan2(pinch[1]-staging[1], pinch[0]-staging[0])


def conflict(ground, commands):
    """Check each requested Cartesian step, including idle arms."""
    if commands.keys() - ground.limits.keys():
        return "unknown arm"
    paths = []
    for arm, profile in ground.limits.items():
        current = xyz(ground.positions.get(arm))
        floor = ground.heights.get(arm, {}).get("floor_z_world_m")
        bounds = xyz(profile.get("max_delta_pos_m"))
        if (not current or not bounds or min(bounds) <= 0 or floor is None or not math.isfinite(floor)):
            return "missing calibration"
        spec = commands.get(arm, {})
        if spec.keys() - {"gripper", "delta_quat", "delta_pos"}:
            return "unknown command"
        rotation = spec.get("delta_quat")
        if rotation is not None:
            maximum = profile.get("max_delta_rot_rad")
            if (profile.get("orientation_lock") or not isinstance(rotation, (list, tuple))
                    or len(rotation) != 4 or any(type(x) not in (int, float) for x in rotation)
                    or not is_unit_quat(rotation) or type(maximum) not in (int, float)
                    or quat_angle_rad(rotation) > maximum+1e-9):
                return "rotation bound"
        ratio = spec.get("gripper")
        if ratio is not None and (type(ratio) not in (int, float) or not 0 <= ratio <= 1):
            return "gripper bound"
        delta = xyz(spec.get("delta_pos", [0.0]*3))
        if not delta or any(type(d) is bool or abs(d) > b for d, b in zip(delta, bounds, strict=True)):
            return "translation bound"
        end = [p+d for p, d in zip(current, delta, strict=True)]
        if end[2] < floor - 0.001:
            return "below floor"
        for other in paths:
            if separate(other, (current, end)) < 0.14:
                return "arm separation"
        paths.append((current, end))
    return None


def bounded(current, target, bounds):
    scale = max(1.0, *(abs(x-y)/b for x, y, b in zip(target, current, bounds, strict=True)))
    return [min(b, max(-b, (x-y)/scale)) for x, y, b in zip(target, current, bounds, strict=True)]


def options(current, target, pitch):
    """Offer both lateral bypasses as well as a straight movement and a climb."""
    d = np.subtract(target, current)
    length = math.hypot(*d[:2])
    yield "direct", list(target)
    if length < 0.004:
        return
    for sign, name in ((1, "left"), (-1, "right")):
        normal = np.array([-d[1], d[0]]) * (sign*pitch/length)
        yield name, [*(current[:2]+normal+d[:2]*(0.25*min(1, pitch/length))), current[2]]
    yield "climb", [*current[:2], current[2]+pitch]


async def steer(ground, arm, target, remaining, clearance, history, *, carrying):
    """Choose one action only. Every subsequent choice uses the new observation."""
    cur = ground.positions[arm]
    limits = ground.limits[arm]["max_delta_pos_m"]
    pitch = min(limits)
    candidates, rejected = [], {}
    distance = math.dist(cur, target)
    for name, point in options(cur, target, pitch):
        delta = bounded(cur, point, limits)
        end = [p+d for p, d in zip(cur, delta, strict=True)]
        if issue := conflict(ground, {arm: {"delta_pos": delta}}):
            rejected[name] = issue
            continue
        if any(math.dist(end, p) < 0.005 for p in history):
            rejected[name] = "return to prior pose"
            continue
        if any(abs(x-y) > b*(remaining-1)+0.004 for x, y, b in zip(target, end, limits, strict=True)):
            rejected[name] = "out of reach before expiry"
            continue
        free = delta[2] > 0 and math.hypot(*delta[:2]) < 0.004
        margin = 0.0
        if not free:
            seen = await clearance(cur, end)
            if seen.peak is None:
                rejected[name] = seen.reason or "unknown"
                continue
            margin = min(cur[2], end[2]) - seen.peak - (0.04 if carrying else 0.012)
            if margin < 0:
                rejected[name] = "obstruction"
                continue
        if name == "climb" and not any(v == "obstruction" for v in rejected.values()):
            rejected[name] = "no observed reason to climb"
            continue
        cost = math.hypot(*delta)
        progress = distance - math.dist(end, target)
        score = progress + 0.12*min(margin, 0.04) - 0.1*cost
        candidates.append((score, name, delta))
        if name == "direct" and progress >= cost-0.0001 and (free or margin >= 0.04):
            # Straight, full progress, maximum clearance score.
            break
    if not candidates:
        return None, {"rejected": rejected}
    score, name, delta = max(candidates)
    return delta, {"selected": name, "score": round(score, 5), "rejected": rejected}


def rim_reach(ring, hint):
    """Estimate how far the opposite wall can swing below an off-center pinch."""
    if not ring or not hint.get("concave_rim"):
        return None
    hand, center = xyz(hint.get("contact_xyz")), ring.get("center_xy")
    radius, span = ring.get("radius_m"), hint.get("height_span_m")
    if (not hand or not isinstance(center, (list, tuple)) or len(center) != 2
            or not xyz([*center, radius]) or not xyz([span, radius, ring.get("top_z")])
            or min(radius, span) <= 0):
        return None
    offset = math.dist(hand[:2], center)
    depth = ring["top_z"] - hand[2]
    if offset > radius or not 0 <= depth <= span:
        return None
    return math.hypot(offset + radius, max(depth, span-depth))


def height(ground, start, end, preferred, peak, load, remaining, step):
    """Choose the shortest transit height consistent with the swept depth and grip."""
    if peak is None:
        return None, {"rejected": {"all": "unknown clearance"}}
    needed = peak + load + 0.008
    raised = max(preferred, needed)
    alternatives = {"nominal": preferred, "over": raised, "high": raised+step}
    rejected, accepted = {}, []
    for name, z in alternatives.items():
        if z < needed - 1e-6:
            rejected[name] = "visible obstruction"
            continue
        travel = abs(start[2]-z) + abs(end[2]-z) + math.dist(start[:2], end[:2])
        steps = sum(math.ceil(max(0, v-0.008)/step) for v in (
            abs(start[2]-z), abs(end[2]-z), max(abs(end[i]-start[i]) for i in (0, 1))))
        if steps > remaining:
            rejected[name] = "action allowance"
            continue
        if not ground.limits or not all(k in ground.positions for k in ground.limits):
            rejected[name] = "missing pose"
            continue
        score = round(0.1*min(z-needed, 0.02) - travel - 0.005*steps, 6)
        accepted.append((score, name == "nominal", name, z))
    if not accepted:
        return None, {"rejected": rejected}
    score, _, name, z = max(accepted)
    return z, {"selected": name, "height_m": round(z, 5), "score": score, "rejected": rejected}


async def wrist_survey(ctx, sample, camera_name, start, end, floor):
    """Probe the approach gap hidden by the hand from the overhead view."""
    ground = ctx.grounding
    pose = camera(ground, camera_name)
    image = ground.images.get(camera_name)
    if not pose or not image or not xyz(pose.get("pos")):
        return Survey(None, 0, "missing wrist calibration")
    # A wrist-camera ray gives a local height sample. Check that its
    # measured surface is actually near the intended segment.
    point = [*(np.add(start[:2], end[:2])*0.5), floor]
    patch = projected(ground, camera_name, point, 15)
    if not patch:
        return Survey(None, 0, "gap outside wrist view")
    hit = await sample(ctx, camera_name, patch)
    if (not hit or hit.get("outcome") != "completed" or hit.get("step") != ground.step
            or hit.get("center_on_robot") or hit.get("closest_on_robot")):
        return Survey(None, 1, "obscured pickup gap")
    values = [xyz(hit.get(k)) for k in ("closest_3d", "center_3d")]
    if not all(values) or values[1][2] < floor-0.012:
        return Survey(None, 1, "uncertain pickup gap")
    return Survey(max(p[2] for p in values), 1)


def projected(ground, name, point, radius):
    """Return a bounded patch for a world point in the current calibrated view."""
    pose = camera(ground, name)
    image = ground.images.get(name)
    if not pose or not image or not xyz(pose.get("pos")):
        return None
    if not pose.get("quat_wxyz"):
        right, up = xyz(pose.get("image_right_world")), xyz(pose.get("image_up_world"))
        if not right or not up or abs(np.dot(right, up)) > 0.002:
            return None
        frame = np.column_stack((right, up, np.cross(right, up)))
        pose = {**pose, "quat_wxyz": quat_from_rotmat(frame).tolist()}
    with Image.open(io.BytesIO(base64.b64decode(image))) as im:
        size = im.size
    center = front_projections(size, pose, {0: point}).get(0)
    if not center or any(c < radius or c+radius >= n for c, n in zip(center, size, strict=True)):
        return None
    u, v = center
    return dict(x0=u-radius, x1=u+radius, y0=v-radius, y1=v+radius)
