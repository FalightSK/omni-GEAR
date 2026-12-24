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
    uncertain_roi: tuple | None = None
    optical_shortfall_m: float | None = None
    foreground_xyz_m: tuple | None = None


def unseen(camera, box, count, reason, shortfall=None, foreground=None):
    roi = (camera, *(box[k] for k in ("x0", "y0", "x1", "y1")))
    return Survey(None, count, reason, roi, shortfall, foreground)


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


async def survey(ctx, sample, start, end, *, radius, plane, reserve=0, axis_first=False, hints=None):
    """Never fill a missing window with a floor estimate."""
    ground = ctx.grounding
    image = ground.images.get("birdview")
    if not image or sample is None or "read_depth" not in ctx.tool_names:
        return Survey(None, 0, "no overhead depth")
    with Image.open(io.BytesIO(base64.b64decode(image))) as im:
        size = im.size
    step = ground.step
    pose = camera(ground) or (hints or {}).get("birdview")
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
            if hints is not None:
                hints.pop("birdview", None)
            return Survey(None, i, "missing or stale depth")
        if hints is not None:
            # Only a projection guess. The next query must return the same pose and fresh depth.
            hints["birdview"] = dict(pose)
        if data.get("center_on_robot") or data.get("closest_on_robot"):
            return unseen("birdview", box, i, "occluded path")
        point = xyz(data.get("closest_3d"))
        if point is None or point[2] < plane - 0.012:
            return Survey(None, i, "outside support")
        # For the calibrated overhead view this is world Z. z_summary
        # is a distance along the optical axis and has a different origin.
        peak = max(peak, point[2])
    return Survey(peak, len(boxes))


def projection_pose(pose):
    """Normalize a pinhole camera for projection only. Keep raw extrinsics for freshness checks."""
    if (not isinstance(pose, dict) or not xyz(pose.get("pos"))
            or type(pose.get("fovy_deg")) not in (float, int) or not 0 < pose["fovy_deg"] < 180):
        return None
    if "quat_wxyz" in pose:
        q = pose["quat_wxyz"]
        if (not isinstance(q, (tuple, list)) or not all(type(x) in (int, float) for x in q)
                or not is_unit_quat(q)):
            return None
        return pose
    right, up = xyz(pose.get("image_right_world")), xyz(pose.get("image_up_world"))
    # Some sensors publish the image axes rounded to three decimals.
    if (not right or not up or abs(np.dot(right, up)) > 0.002
            or any(abs(math.hypot(*axis)-1) > 0.002 for axis in (right, up))):
        return None
    x = np.array(right)/math.hypot(*right)
    z = np.cross(x, up)
    z /= np.linalg.norm(z)
    frame = np.column_stack((x, np.cross(z, x), z))
    return {**pose, "quat_wxyz": quat_from_rotmat(frame).tolist()}


def _tiles(values):
    """Balance inclusive windows without increasing the number of depth reads."""
    lo, hi = min(values), max(values)
    width = hi-lo+1
    stride = math.ceil(width / math.ceil(width/32))
    return [(x, min(x+stride-1, hi)) for x in range(lo, hi+1, stride)]


def _tile_limit(size, projection, bottom, box, limit):
    """Upper bound on optical depth to the corridor plane over a whole tile."""
    dz = projection["pos"][2] - bottom
    if dz <= 0:
        return limit
    w, h = size
    focal = .5*h/math.tan(math.radians(projection["fovy_deg"])/2)
    right, up, back = quat_to_rotmat(projection["quat_wxyz"])[2]
    # The downward component of each unnormalized pixel ray is affine. Its
    # minimum over the tile is at a corner, including the outer half pixels.
    down = min(back - right*(x-(w-1)/2)/focal - up*((h-1)/2-y)/focal
               for x in (box["x0"]-.5, box["x1"]+.5)
               for y in (box["y0"]-.5, box["y1"]+.5))
    if down <= 0:
        return limit
    return min(limit, float(dz/down))


async def alternate_view(ctx, sample, start, end, *, radius, margin, calibration, name="agentview"):
    """Check the underside of a proposed step against calibrated optical free space."""
    ground = ctx.grounding
    image = ground.images.get(name)
    if not image or ground.step is None or sample is None or "read_depth" not in ctx.tool_names:
        return Survey(None, 0, "missing alternate view")
    if (ctx.recovery.depth_left or 0) < 1:
        return Survey(None, 0, "insufficient depth budget")
    with Image.open(io.BytesIO(base64.b64decode(image))) as im:
        size = im.size
    step = ground.step
    pose = camera(ground, name) or calibration.get(name)
    if not pose:
        info = await sample(ctx, name, dict(x0=0, x1=0, y0=0, y1=0))
        if info and info.get("outcome") == "completed" and info.get("step") == step and ground.step == step:
            pose = info.get("camera_pose")
    projection = projection_pose(pose)
    if projection is None:
        return Survey(None, 0, "missing calibration")
    axis = -quat_to_rotmat(projection["quat_wxyz"])[:, 2]
    bottom = min(start[2], end[2])-margin
    points = [[p[0]+dx, p[1]+dy, bottom] for p in (start, end)
              for dx in (-radius, radius) for dy in (-radius, radius)]
    projected = front_projections(size, projection, dict(enumerate(points)))
    if len(projected) != len(points):
        return Survey(None, 0, "outside alternate view")
    u, v = zip(*projected.values(), strict=True)
    limit = max(float(np.dot(np.subtract(p, pose["pos"]), axis)) for p in points)
    xs, ys = _tiles(u), _tiles(v)
    if len(xs)*len(ys) > (ctx.recovery.depth_left or 0):
        return Survey(None, 0, "insufficient depth budget")
    count = 0
    for x0, x1 in xs:
        for y0, y1 in ys:
            if not ctx.recovery.depth_left:
                return Survey(None, count, "insufficient depth budget")
            box = dict(x0=x0, x1=x1, y0=y0, y1=y1)
            data = await sample(ctx, name, box)
            count += 1
            if (not data or data.get("step") != step or ground.step != step
                    or data.get("outcome") != "completed" or data.get("camera_pose") != pose):
                calibration.pop(name, None)
                return Survey(None, count, "missing or stale alternate depth")
            if data.get("center_on_robot") or data.get("closest_on_robot"):
                return unseen(name, box, count, "alternate view occluded by robot")
            depth = (data.get("depth_stats") or data.get("z_summary") or {}).get("min_m")
            if type(depth) not in (float, int) or not math.isfinite(depth):
                return Survey(None, count, "missing alternate minimum depth")
            required = _tile_limit(size, projection, bottom, box, limit)+0.003
            if depth < required:
                point = xyz(data.get("closest_3d"))
                foreground = tuple(point) if point and not any(type(v) is bool for v in point) else None
                return unseen(name, box, count, "insufficient visible free space", required-depth,
                              foreground)
    calibration[name] = pose
    return Survey(bottom, count)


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


async def segment(ctx, arm, target, ik, sample):
    """Screen a single proposed tool corridor. No trajectory is executed or authorized."""
    ground = ctx.grounding
    start = xyz(ground.positions.get(arm))
    bounds = xyz(ground.limits[arm].get("max_delta_pos_m"))
    plane = ground.heights.get(arm, {}).get("floor_z_world_m")
    if (not start or not bounds or min(bounds) <= 0 or plane is None
            or math.dist(ik["start_xyz"], start) > .005):
        return {"status": "unknown", "reason": "missing or inconsistent calibration"}
    count = max(math.ceil(abs(b-a)/limit) for a, b, limit in zip(start, target, bounds, strict=True))
    info = {"min_actions": count}
    if min(start[2], target[2]) < plane-.001:
        return {**info, "status": "blocked", "reason": "below floor"}
    for other in ground.limits:
        if other == arm:
            continue
        idle = xyz(ground.positions.get(other))
        if not idle:
            return {**info, "status": "unknown", "reason": "missing other hand pose"}
        if separate((start, target), (idle, idle)) < .14:
            return {**info, "status": "blocked", "reason": "arm separation"}
    if ik["first_unconfirmed_xyz"] is not None:
        return {**info, "status": "unknown", "reason": "IK not confirmed along segment"}
    if count > (ctx.recovery.remaining or 0):
        return {**info, "status": "blocked", "reason": "action budget"}
    seen = await survey(ctx, sample, start, target, radius=.012, plane=plane, reserve=2)
    if seen.peak is None or seen.reason:
        return {**info, "status": "unknown", "reason": seen.reason or "missing depth",
                **({"uncertain_roi": seen.uncertain_roi} if seen.uncertain_roi else {})}
    grip = ground.grip.get(arm)
    margin = .046 if grip is None or grip > .15 else .018
    gap = min(start[2], target[2])-seen.peak
    return {**info, "status": "visible_clearance" if gap >= margin else "insufficient_clearance",
            "vertical_gap_m": round(gap, 5), "margin_m": margin}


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


async def steer(ground, arm, target, remaining, clearance, history, *, carrying, direct_first=False,
                direct_only=False):
    """Choose one action only. Every subsequent choice uses the new observation."""
    cur = ground.positions[arm]
    limits = ground.limits[arm]["max_delta_pos_m"]
    pitch = min(limits)
    candidates, rejected, uncertain = [], {}, {}
    blocked = {}
    distance = math.dist(cur, target)

    def candidates_from_pose():
        proposals = options(cur, target, pitch)
        yield next(proposals)
        if direct_only:
            return
        # An upward request may drift laterally. An occluded correction does
        # not authorize sideways travel. Preserve the original XYZ endpoint.
        if (rejected.get("direct") == "occluded path"
                and not carrying and history and remaining > 0
                and math.dist(history[0][:2], target[:2]) < 1e-6
                and history[0][2] < cur[2] < target[2] - 0.004
                and math.dist(cur[:2], target[:2]) <= min(pitch, target[2] - cur[2])):
            yield "vertical", [*cur[:2], target[2]]
        yield from proposals

    for name, point in candidates_from_pose():
        delta = bounded(cur, point, limits)
        end = [p+d for p, d in zip(cur, delta, strict=True)]
        if issue := conflict(ground, {arm: {"delta_pos": delta}}):
            rejected[name] = issue
            continue
        if any(math.dist(end, p) < 0.005 for p in history):
            rejected[name] = "return to prior pose"
            continue
        # On a vertical-only fallback the requested height can still be reached.
        # The caller checks the full pose and reports any residual drift on expiry.
        axes = (2,) if name == "vertical" else range(3)
        if any(abs(target[i]-end[i]) > limits[i]*(remaining-1)+0.004 for i in axes):
            rejected[name] = "out of reach before expiry"
            continue
        free = delta[2] > 0 and math.hypot(*delta[:2]) < 0.004
        margin = 0.0
        if not free:
            seen = await clearance(cur, end)
            step = {"delta_xyz_m": [round(float(d), 6) for d in delta]}
            if seen.peak is None:
                rejected[name] = seen.reason or "unknown"
                if seen.optical_shortfall_m is not None:
                    step["optical_shortfall_m"] = round(seen.optical_shortfall_m, 6)
                if seen.foreground_xyz_m:
                    step["nearest_sample_xyz_m"] = seen.foreground_xyz_m
                    step["hand_z_minus_sample_m"] = round(cur[2] - seen.foreground_xyz_m[2], 6)
                blocked[name] = step
                if seen.uncertain_roi:
                    uncertain[name] = seen.uncertain_roi
                continue
            margin = min(cur[2], end[2]) - seen.peak - (0.04 if carrying else 0.012)
            if margin < 0:
                rejected[name] = "obstruction"
                blocked[name] = dict(step, vertical_margin_m=round(margin, 6))
                continue
        if name == "climb" and not any(v == "obstruction" for v in rejected.values()):
            rejected[name] = "no observed reason to climb"
            continue
        cost = math.hypot(*delta)
        progress = distance - math.dist(end, target)
        score = progress + 0.12*min(margin, 0.04) - 0.1*cost
        candidates.append((score, name, delta))
        if name == "vertical":
            break
        if name == "direct" and (direct_first or (progress >= cost-0.0001 and (free or margin >= 0.04))):
            # Straight, full progress, maximum clearance score.
            break
    if not candidates:
        return None, {"rejected": rejected, **({"uncertain_roi": uncertain} if uncertain else {}),
                      **({"blocked_steps": blocked} if blocked else {})}
    score, name, delta = max(candidates)
    return delta, {"selected": name, "score": round(score, 5), "rejected": rejected}


def matching_rim(original, sample):
    """Accept a second fit only within the same measured ridge."""
    other = sample.get("raised_ring")
    radius = original["radius_m"]
    return bool(other and not sample.get("closest_on_robot")
                and abs(other["top_z"] - original["top_z"]) <= 0.007
                and abs(other["radius_m"] - radius) <= 0.25 * radius
                and np.linalg.norm(np.subtract(other["center_xy"], original["center_xy"]))
                <= 0.35 * radius)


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
