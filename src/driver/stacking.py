"""Sequential transfers onto a movable support, using only MCP observations."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from control.pose import quat_mul, quat_normalize, quat_to_rotmat
from driver import coordinated as pair
from driver.skills import Halt, Skills


@dataclass(frozen=True)
class Plan:
    picks: dict[str, pair.Pick]
    marker: list[float]
    half_span: float | None


async def plan(pairs, proprio, read):
    base, top = pairs
    if pairs[base][1] != pairs[top][1]:
        return None, "stack needs one shared destination"
    marker = await read(pairs[base][1], 0.5)
    picks = {}
    for arm, (src, _) in pairs.items():
        pick, error = await pair.measure_pick(proprio.get(arm) or {}, src, read)
        if error:
            return None, error
        if not marker or not -0.005 <= marker[2] - pick.floor <= 0.025:
            return None, "need a measured low support"
        if (math.dist(pick.point[:2], marker[:2]) > 0.25
                or math.dist(pick.start[:2], marker[:2]) < 0.05):
            return None, "destination outside local transfer workspace"
        picks[arm] = pick
    a, b = picks[base], picks[top]
    for first, second in (((a.start, a.point), (b.start, b.point)),
                          ((a.point, marker), (b.point, b.point)),
                          ((a.start, a.start), (b.point, marker))):
        if pair.separate(first, second) < 0.14:
            return None, "insufficient clearance for staged transfer"
    return Plan(picks, marker, await measure_half_span(pairs[top][0], b, read)), None


async def measure_half_span(source, pick, read):
    """Use the visible top and near face to estimate span along the open fingers."""
    x, y, w, h = source.box
    u = x + w // 2
    far = await read(pair.Region(source.camera, (u, y+round(0.10*h), 1, 1), source.hue), 0.5)
    # The exposed vertical face can be just a few image rows deep. Keep the
    # probe on that face rather than mixing its depth with the top or floor.
    edge_probe = pair.Region(source.camera, (u, y+round(0.93*h), 1, 1), source.hue, radius=1)
    near = await read(edge_probe, 0.5)
    if far and near:
        # Extrapolate from the 50% and 10% samples to the far rim at 0%.
        edge = far[0] + 0.25 * (far[0] - pick.point[0])
        if (abs(far[2] - pick.floor - pick.height) < 0.005 and near[2] > pick.floor + 0.003
                and 0.015 < near[0] - edge < 0.090):
            return (near[0] - edge) / 2
    return None


async def grasp_offset(src, image, read, pinch, orientation, half_span):
    """Measure the visible near face in hand coordinates, independent of object identity."""
    if half_span is None or not image:
        return None
    frame = pair._rgb(image)
    hue, vivid = pair._colors(frame)
    rows = np.flatnonzero(vivid[:, 64] & (pair._hue_gap(hue[:, 64], src.hue) < 16))
    if len(rows) < 10 or rows[-1] >= 127:
        return None
    v = round((rows[-1]-3) * frame.height / 128)
    patch = pair.Region(src.camera, (frame.width//2, v, 1, 1), src.hue)
    edge = await read(patch, 0.5)
    if edge is None:
        return None
    forward = quat_to_rotmat(orientation)[:, 0]
    offset = float(np.dot(np.subtract(edge, pinch), forward) - half_span)
    return offset if abs(offset) < half_span else None


async def locate_support(source, marker, height, ground, read):
    """Localize the moved object again once the releasing hand clears the view."""
    image = ground.images.get("birdview")
    if not image:
        return None
    # A single sample of the downscaled overview can shift a small support
    # by several millimeters. Localize again at the camera's resolution.
    frame = pair._rgb(image)
    candidates = [r for r in pair.regions("birdview", frame, grid=max(frame.size))
                  if pair._hue_gap(r.hue, source.hue) < 16]
    if len(candidates) != 1:
        return None
    point = await read(candidates[0], 0.5)
    if (point and abs(point[2] - marker[2] - height) <= 0.008
            and math.dist(point[:2], marker[:2]) <= 0.025):
        return point
    return None


def travel_frame(start, target, opposite):
    """Face the transfer, leaning slightly into the reach beyond the hands' midline."""
    x, y = np.subtract(target[:2], start[:2])
    yaw = math.atan2(y, x)
    desired = [math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
    if opposite is not None:
        axis = np.subtract(opposite[:2], start[:2])
        reach = np.linalg.norm(axis)
        beyond = np.dot([x, y], axis) / reach - reach / 2
        lean = min(math.radians(10), math.atan2(max(0, beyond), math.hypot(x, y)))
        desired = quat_mul(desired, [math.cos(lean/2), 0, -math.sin(lean/2), 0])
    return desired


def contact_offset(grip_height, frame, shift, half_span):
    """Project the bottom center and the lowest leading/trailing edge at release."""
    rotation = quat_to_rotmat(frame)
    bottom = rotation @ [shift, 0.0, -grip_height]
    bottom[2] -= abs(rotation[2, 0]) * half_span
    return bottom


def face_travel(current, start, target, limit, opposite=None):
    return bounded_rotation(current, travel_frame(start, target, opposite), limit)


def bounded_rotation(current, desired, limit):
    """Select the shortest world-frame turn, capped at the per-action wrist limit."""
    delta = quat_normalize(quat_mul(desired, np.multiply(current, [1, -1, -1, -1])))
    if delta[0] < 0:
        delta = -delta
    sine = np.linalg.norm(delta[1:])
    if sine <= math.sin(limit/2):
        return delta.tolist()
    return [math.cos(limit/2), *(delta[1:] * (math.sin(limit/2) / sine)).tolist()]


def arrived(target, position, previous, tolerance, brake):
    """A hand crossing the requested pose can still knock the support away."""
    if position is None or max(abs(np.subtract(target, position))) > tolerance:
        return False
    # Keep a tighter horizontal margin on a movable support. Depth noise
    # permits a little extra vertical clearance while the hand slows down.
    return not brake or (previous is not None and math.dist(position, previous) <= tolerance
                         and math.dist(position[:2], target[:2]) <= tolerance / 2)


async def execute(pairs, waypoints, ground, act, log, read, *, schedule=None, path_heights=None):
    base, top = pairs
    picks = waypoints.picks
    marker = waypoints.marker
    checks, held = {}, {}
    previous = ground.positions
    last = {}
    for arm in pairs:
        limits = ground.limits[arm]
        angular = limits.get("max_delta_rot_rad")
        if (limits.get("orientation_lock") or type(angular) not in (int, float)
                or not math.isfinite(angular) or angular <= 0):
            return "stack requires bounded wrist rotation"

    def orientation(arm):
        q = last.get("arms", {}).get(arm, {}).get("ee_quat_wxyz")
        if (not isinstance(q, (tuple, list)) or len(q) != 4
                or not all(type(x) in (int, float) and math.isfinite(x) for x in q)
                or not math.isclose(math.hypot(*q), 1, abs_tol=0.001)):
            raise Halt("missing wrist orientation")
        return q

    async def step(phase, targets=None, grip=None, limit=0.05):
        nonlocal previous, last
        targets = dict(targets or {})
        if phase in ("retract", "approach"):
            targets[top] = picks[top].point
        if phase == "close" and top in (grip or {}):
            targets[base] = np.add(picks[base].start, 0.05 * np.subtract(
                picks[base].start, picks[top].start
            ))
        grip = grip or {}
        pos = ground.positions
        if not all(arm in pos for arm in pairs):
            raise Halt("missing pose")
        commands = {arm: {} for arm in pairs}
        for arm, target in targets.items():
            delta = pair.bounded_commands(pos, {arm: target}, ground.limits, 0, limit, previous)
            commands[arm]["delta_pos"] = delta["arms"][arm]["delta_pos"]
            if phase in ("descend", "lower"):
                # Compensate the inward arc of the pinch as the wrist drops.
                forward = np.subtract(marker[:2], picks[arm].start[:2])
                direction = forward / np.linalg.norm(forward) if phase == "lower" else np.array([1, 0])
                d = np.array(commands[arm]["delta_pos"])
                d[:2] -= (0.65 if phase == "descend" else 0.35) * min(d[2], 0) * direction
                bounds = np.minimum(limit, ground.limits[arm]["max_delta_pos_m"])
                commands[arm]["delta_pos"] = np.clip(d, -bounds, bounds).tolist()
            if last and phase not in ("approach", "settle") and not (arm == base and top in grip):
                turning = phase in ("lift", "transport", "lower") or (phase == "retract" and arm == base)
                bounds = ground.limits[arm]
                commands[arm]["delta_quat"] = face_travel(
                    orientation(arm), picks[arm].start, marker if turning else picks[arm].start,
                    min(0.33, bounds["max_delta_rot_rad"]),
                    picks[top if arm == base else base].start,
                )
        for arm, ratio in {**dict.fromkeys(held, 1.0), **grip}.items():
            commands[arm]["gripper"] = ratio
        paths = [(pos[arm], np.add(pos[arm], cmd.get("delta_pos", [0]*3)))
                 for arm, cmd in commands.items()]
        if pair.separate(*paths) < 0.14:
            raise Halt(f"{phase}: insufficient arm separation")
        previous = pos
        last, done = await act({"arms": commands}, phase)
        if last["outcome"] == "rejected":
            raise Halt(f"{phase}: rejected")
        if done:
            if phase in ("release", "settle") and pair.both_open(last, pairs):
                raise Halt("hands opened")
            raise Halt(f"{phase}: interrupted")
        if not all(arm in ground.positions for arm in pairs):
            raise Halt("missing pose")
        for arm, baseline in held.items():
            value = pair.closure(last, arm)
            if value is None or abs(value - baseline) > 0.10:
                raise Halt(f"{phase}: unstable grip")

    async def move(phase, targets, tolerance=0.008, limit=0.05, brake=False):
        for _ in range(13):
            if all(arrived(p, ground.positions.get(arm), previous.get(arm), tolerance, brake)
                   for arm, p in targets.items()):
                return
            await step(phase, targets, limit=limit)
        raise Halt(f"{phase}: waypoint did not converge")

    supports = {base: marker}
    destinations = {}
    close_ticks = {}

    async def approach(group):
        arm, = group
        if arm == base:
            # Stage both open hands. No contact with the waiting object is intended.
            await move("descend", {a: p.point for a, p in picks.items()}, tolerance=0.011, limit=0.04)
        else:
            support = await locate_support(pairs[base][0], marker, picks[base].height, ground, read)
            if not support:
                raise Halt("moved support unconfirmed")
            supports[arm] = support

    async def close(group):
        arm, = group
        pick = picks[arm]
        prior = None
        for tick in range(1, 10):
            await step("close", {arm: pick.point}, grip={arm: 1.0})
            value = pair.closure(last, arm)
            if tick >= 3 and value is None:
                raise Halt("empty or blocked grasp")
            if value is not None and prior is not None and abs(value - prior) <= 0.01:
                held[arm] = value
                break
            prior = value
        else:
            raise Halt("grip did not settle")
        close_ticks[arm] = tick

    async def lift(group):
        arm, = group
        support = supports[arm]
        pick = picks[arm]
        src = pairs[arm][0]
        origin = ground.positions[arm]
        before = await pair.wrist_surface(src, ground, read)
        if not before:
            raise Halt("grasp unconfirmed")
        drop = support[2] + pick.point[2] - pick.floor + (0.009 if arm == base else 0.003)
        clearance = max(origin[2] + 0.050, drop + 0.030, (path_heights or {}).get(arm, -math.inf))
        for _ in range(6):
            if ground.positions[arm][2] >= max(origin[2]+0.028, clearance-0.030):
                break
            await step("lift", {arm: [*pick.point[:2], clearance]})
        end = ground.positions[arm]
        after = await pair.wrist_surface(src, ground, read)
        checks[arm] = {
            "lift_m": round(end[2] - origin[2], 4),
            "surface_lift_m": round(after[2] - before[2], 4) if after else None,
            "wrist_match": pair.supported_lift(before, after, origin, end),
            "close_actions": close_ticks[arm], "closure": held[arm],
        }
        if not checks[arm]["wrist_match"] or end[2] - origin[2] < 0.025:
            log(dict(checks))
            raise Halt("lift unconfirmed")
        # The load rotates around the measured pinch.
        offset = pick.point[0] - origin[0]
        if arm == top:
            measured = await grasp_offset(src, ground.images.get(src.camera), read, end,
                                          orientation(arm), waypoints.half_span)
            checks[arm]["measured_offset_m"] = measured
            if measured is not None:
                offset = measured
        log(dict(checks))
        if arm == base:
            # Favor the reachable interior of the shared support.
            direction = np.subtract(support[:2], pick.start[:2])
            center = support[:2] - direction / np.linalg.norm(direction) * offset
            middle = np.mean([p.start[:2] for p in picks.values()], axis=0)
            center += np.clip(0.25 * (middle - support[:2]), -0.008, 0.008)
        else:
            frame = travel_frame(pick.start, marker, picks[base].start)
            # The jaws may have stopped above or below the requested pinch.
            height = origin[2] - pick.floor
            span = waypoints.half_span if waypoints.half_span is not None else pick.height / 2
            bottom = contact_offset(height, frame, offset, span)
            center = support[:2] - bottom[:2]
            drop = support[2] - bottom[2] + 0.003
        destinations[arm] = ([*center, clearance], [*center, drop])

    async def carry(group):
        arm, = group
        await move("transport", {arm: destinations[arm][0]}, tolerance=0.03 if arm == base else 0.010)

    async def lower(group):
        arm, = group
        await move("lower", {arm: destinations[arm][1]}, tolerance=0.008 if arm == base else 0.004,
                   limit=0.04 if arm == base else 0.020, brake=arm == top)

    async def release(group):
        arm, = group
        held.pop(arm)
        for _ in range(2):
            await step("release", grip={arm: 0.0})
            if pair.both_open(last, pairs):
                return
        raise Halt("release unconfirmed")

    async def withdraw(group):
        arm, = group
        if arm == base:
            clear = [*ground.positions[arm][:2], marker[2] + picks[arm].height + 0.06]
            await move("retract", {arm: clear}, tolerance=0.038)
            await move("approach", {arm: picks[arm].start}, tolerance=0.090)
            if not pair.both_open(last, pairs):
                raise Halt("release unconfirmed")
            return
        rise = ground.positions[top].copy()
        rise[2] += 0.055
        for _ in range(9):
            away = [*picks[top].start[:2], rise[2]]
            target = rise if ground.positions[top][2] < rise[2] - 0.022 else away
            await step("settle", {top: target})
            if not pair.both_open(last, pairs):
                raise Halt("release unconfirmed")

    motions = Skills(approach, close, lift, carry, lower, release, withdraw)
    if schedule is None:
        schedule = tuple((op, (arm,)) for arm in pairs for op in ("pick", "place"))
    try:
        await motions.perform(schedule)
        return "placement unconfirmed"
    except Halt as error:
        return str(error)
