"""Optional local interaction and geometry tools for the model-led policy."""
import copy
import math

import numpy as np

from control.pose import is_unit_quat, quat_angle_rad, quat_mul
from driver import adaptive, coordinated, planning, stacking
from driver.grounding import surface, xyz

MODES = ("align", "lift", "push", "pull", "rotate", "close", "release", "withdraw")


def schemas(arm, depth):
    fields = dict(frame=adaptive.FRAME, arm=arm, mode={"type": "string", "enum": list(MODES)},
                  delta=adaptive.OFFSET, max_actions={"type": "integer", "minimum": 1, "maximum": 6})
    tools = [adaptive.schema(
        "operate", "One local interaction. World delta in meters (max 6 cm), upward only for lift. "
        "Rotate uses world rotation vector in radians (max 0.6). Close/release use [0,0,0]. "
        "Withdraw moves an open, contact-free hand vertically [0,0,rise] up to 12 cm "
        "in clear overhead space. Allow two extra actions within max_actions for drift checks. "
        "Other modes preserve grip. Use position for approach.", fields, fields)]
    if depth:
        patch = dict(frame=adaptive.FRAME, camera={"type": "string"},
                     window={"type": "array", "minItems": 4, "maxItems": 4, "items": {"type": "integer"}},
                     project_to={"type": "string"})
        tools.append(adaptive.schema(
            "inspect_patch", "Measure XYZ, hand offsets, local plane and visible extent. "
            "Jaw gap minus visible XY span is not proof of fit. Hidden geometry unknown. "
            "Inclusive pixel [x0,y0,x1,y1] up to 32x32. Optional project_to camera for estimated "
            "center pixel (visibility unknown).", patch, ("frame", "camera", "window")))
        fields = dict(frame=adaptive.FRAME, windows={
            "type": "array", "minItems": 1, "maxItems": 6,
            "items": {"type": "object", "additionalProperties": False,
                      "properties": {key: patch[key] for key in ("camera", "window")},
                      "required": ["camera", "window"]}})
        tools.append(adaptive.schema(
            "measure_windows", "Measure several visible world XYZ centers in one turn, in order. "
            "Choose camera and inclusive [x0,y0,x1,y1] up to 32x32 per window. Costs one depth "
            "query each. Obstructed centers are unknown. Spans describe visible samples only, "
            "not whole objects or guaranteed grasp clearance. No motion.", fields, fields))
    return tools


def geometry(data, positions):
    center = xyz(data.get("center_3d"))
    if (not center or any(isinstance(x, bool) for x in center)
            or data.get("center_on_robot") or data.get("closest_on_robot")
            or data.get("outcome") != "completed"):
        raise adaptive.Interrupted("No unobstructed center. Choose another window or view.")
    pts = [p for item in data.get("points", []) if (p := xyz(item.get("xyz")))]
    result = dict(center_m=center, samples_m=pts[:16],
                  distance_m={a: round(math.dist(p, center), 4) for a, p in positions.items() if xyz(p)})
    if len(pts) >= 6:
        cloud = np.asarray(pts)
        result["visible_span_m"] = np.ptp(cloud, axis=0).round(5).tolist()
        centroid = cloud.mean(axis=0)
        _, values, axes = np.linalg.svd(cloud-centroid, full_matrices=False)
        normal = axes[-1]
        residual = max(abs((cloud-centroid) @ normal))
        if (values[1] > 0.003 and values[2] < 0.15*values[1] and residual <= 0.003
                and abs((center-centroid) @ normal) <= 0.003):
            result["normal_world"] = (normal if normal[2] >= 0 else -normal).round(4).tolist()
            result["max_error_m"] = round(float(residual), 5)
    return result


def spatial_evidence(ground, data):
    """One observation only. Sample spans are not object bounds or safe trajectories."""
    if ground.step is None or data.get("step") != ground.step or data.get("outcome") != "completed":
        return {"visibility": "unknown"}
    if data.get("center_on_robot") or data.get("closest_on_robot"):
        return {"visibility": "robot_occlusion"}
    center = xyz(data.get("center_3d"))
    if not center or any(isinstance(x, bool) for x in center):
        return {"visibility": "missing_depth"}
    local = surface(data)
    span = xyz(local.get("span_m"))
    evidence = {"visibility": local["state"], "local_span_m": span, "hands": {}}
    for arm, point in ground.positions.items():
        if not xyz(point):
            continue
        height = ground.heights.get(arm, {})
        gap = ground.openings.get(arm)
        hand = {"delta_to_center_m": [round(c-p, 5) for c, p in zip(center, point, strict=True)],
                "above_floor_m": height.get("ee_z_above_floor_m"),
                "closure": ground.grip.get(arm), "jaw_gap_m": gap}
        floor = height.get("floor_z_world_m")
        if type(floor) in (int, float) and math.isfinite(floor):
            hand["point_above_floor_m"] = round(center[2]-floor, 5)
        if gap is not None and span:
            hand["jaw_minus_local_xy_m"] = [round(gap-s, 5) for s in span[:2]]
        evidence["hands"][arm] = hand
    evidence["last_contact_parts"] = ground.contacts
    return evidence


def depth_reading(ground, data):
    """Only expose current, visible center coordinates and calibrated relative measurements."""
    evidence = spatial_evidence(ground, data)
    center = xyz(data.get("center_3d")) if "hands" in evidence else None
    return dict(world_xyz_m=center, **evidence)


def _window(ground, args):
    camera, box = args.get("camera"), args.get("window")
    if (args.keys() - {"frame", "camera", "window", "project_to"}
            or not all(isinstance(c, str) and ground.images.get(c) and not c.endswith("_depth")
                       for c in (camera, args.get("project_to", camera)))
            or not isinstance(box, list) or len(box) != 4 or not all(type(v) is int for v in box)):
        raise adaptive.Interrupted("Choose current RGB cameras and a four-integer window.")
    size = coordinated._rgb(ground.images[camera]).size
    if not all(0 <= a <= b < n and b-a < 32 for a, b, n in zip(box[:2], box[2:], size, strict=True)):
        raise adaptive.Interrupted("Window must fit the image and be at most 32 pixels per axis.")
    return camera, dict(zip(("x0", "y0", "x1", "y1"), box, strict=True))


async def measure_windows(ctx, args, read):
    windows = args.get("windows")
    if (set(args) != {"frame", "windows"} or not isinstance(windows, list)
            or not 1 <= len(windows) <= min(6, ctx.recovery.depth_left or 0)
            or any(not isinstance(w, dict) or set(w) != {"camera", "window"} for w in windows)):
        raise adaptive.Interrupted("Choose 1–6 windows within the remaining depth allowance.")
    ground = ctx.grounding
    step = ground.step
    requests = [_window(ground, w) for w in windows]
    centers, evidence = [], []
    for camera, patch in requests:
        if step is None or ground.step != step:
            raise adaptive.Interrupted("Camera frame changed.")
        data = await read(ctx, camera, patch)
        if not data or data.get("step") != step or ground.step != step:
            raise adaptive.Interrupted("No matching depth in this frame.")
        try:
            centers.append(geometry(data, ground.positions)["center_m"])
        except adaptive.Interrupted:
            centers.append(None)
        evidence.append(spatial_evidence(ground, data))
    return {"centers_m": centers, "evidence": evidence, "depth_left": ctx.recovery.depth_left}


async def inspect_patch(ctx, args, read):
    ground = ctx.grounding
    camera, patch = _window(ground, args)
    other = args.get("project_to")
    step = ground.step
    data = await read(ctx, camera, patch)
    if not data or step is None or data.get("step") != step or ground.step != step:
        raise adaptive.Interrupted("No matching depth in this frame.")
    evidence = spatial_evidence(ground, data)
    if evidence["visibility"] in ("robot_occlusion", "missing_depth", "unknown"):
        return {**evidence, "depth_left": ctx.recovery.depth_left}
    result = geometry(data, ground.positions)
    if other:
        if not planning.camera(ground, other) and (ctx.recovery.depth_left or 0) > 0:
            w, h = coordinated._rgb(ground.images[other]).size
            await read(ctx, other, dict(x0=w//2, x1=w//2, y0=h//2, y1=h//2))
        if ground.step != step:
            raise adaptive.Interrupted("Camera frame changed.")
        roi = planning.projected(ground, other, result["center_m"], 0)
        result["projection"] = {other: [roi["x0"], roi["y0"]] if roi else None}
    return {**result, **evidence, "depth_left": ctx.recovery.depth_left}


def pose_schema(arms, *, path=False):
    def vector(n):
        return dict(type="array", items={"type": "number"}, minItems=n, maxItems=n)

    target = dict(type="object", additionalProperties=False, required=["xyz"],
                  properties={"xyz": vector(3), "quat_wxyz": vector(4),
                              "gripper": {"type": "number", "minimum": 0, "maximum": 1}})
    fields = dict(frame=adaptive.FRAME, ticks={"type": "integer", "minimum": 1, "maximum": 6},
                  targets=dict(type="object", additionalProperties=False,
                               properties={arm: target for arm in arms}))
    if path:
        del target["properties"]["gripper"]
        segment = dict(type="object", additionalProperties=False, required=["ticks", "targets"],
                       properties={"ticks": fields["ticks"], "targets": fields["targets"]})
        route = dict(frame=adaptive.FRAME, segments=dict(type="array", minItems=2, maxItems=3,
                                                         items=segment))
        return adaptive.schema(
            "servo_path", "Follow 2-3 model-chosen world XYZ waypoints, optional quaternion wxyz, "
            "same arms and unchanged grip. Up to 10 ticks total. Pauses on tracking errors. "
            "Choose clear segments yourself. No full scene collision test.", route, route)
    return adaptive.schema(
        "servo_pose", "Direct synchronized control for 1-6 actions. Track one absolute world pose "
        "per selected arm for the requested ticks, including settling. xyz in meters, optional unit "
        "quaternion wxyz and gripper 0 open to 1 closed. Omitted arms hold. Choose clear short "
        "segments yourself. Checks floor and hand spacing, not scene clearance or task completion.",
        fields, fields)


def pose_commands(ground, targets, ticks):
    """Close the loop on one model-defined setpoint. Never infer a waypoint or arm."""
    if not isinstance(targets, dict) or not targets or targets.keys() - ground.limits.keys():
        raise adaptive.Interrupted("Specify targets for known arms.")
    commands = {arm: {} for arm in ground.limits}
    for arm, goal in targets.items():
        if not isinstance(goal, dict) or goal.keys() - {"xyz", "quat_wxyz", "gripper"}:
            raise adaptive.Interrupted("Invalid pose fields.")
        point = xyz(goal.get("xyz"))
        origin = xyz(ground.positions.get(arm))
        bounds = xyz(ground.limits[arm].get("max_delta_pos_m"))
        floor = ground.heights.get(arm, {}).get("floor_z_world_m")
        if (not point or any(isinstance(v, bool) for v in point) or not origin or not bounds
                or min(bounds) <= 0 or floor is None or point[2] < floor):
            raise adaptive.Interrupted("Invalid pose or missing calibration.")
        if ticks and any(abs(x-y) > n*ticks+.001 for x,y,n in zip(point,origin,bounds,strict=True)):
            raise adaptive.Interrupted("Target exceeds requested action span.")
        command = commands[arm]
        command["delta_pos"] = np.clip(np.subtract(point, origin), -np.array(bounds), bounds).tolist()
        if "gripper" in goal:
            grip = goal["gripper"]
            if type(grip) not in (int, float) or not 0 <= grip <= 1:
                raise adaptive.Interrupted("Invalid gripper command.")
            command["gripper"] = grip
        if "quat_wxyz" in goal:
            q, target = ground.orientations.get(arm), goal["quat_wxyz"]
            cap = ground.limits[arm].get("max_delta_rot_rad")
            if (not cap or not q or not is_unit_quat(q) or not isinstance(target, list)
                    or len(target) != 4 or any(type(v) not in (float, int) for v in target)
                    or not is_unit_quat(target)):
                raise adaptive.Interrupted("Invalid or unsupported wrist rotation.")
            command["delta_quat"] = stacking.bounded_rotation(q, target, cap)
    if reason := planning.conflict(ground, commands):
        raise adaptive.Interrupted(reason)
    return commands


async def servo_path(ctx, args, act):
    """Validate the entire request before motion, then recheck each measured start."""
    segments = args.get("segments")
    if (set(args) != {"frame", "segments"} or not isinstance(segments, list)
            or not 2 <= len(segments) <= 3):
        raise adaptive.Interrupted("Specify two or three waypoints.")
    preview = copy.copy(ctx.grounding)
    preview.positions = dict(preview.positions)
    arms = None
    total = 0
    for segment in segments:
        if (not isinstance(segment, dict) or set(segment) != {"ticks", "targets"}
                or type(segment["ticks"]) is not int or not 1 <= segment["ticks"] <= 6
                or not isinstance(segment["targets"], dict)):
            raise adaptive.Interrupted("Invalid waypoint or tick count.")
        targets = segment["targets"]
        total += segment["ticks"]
        if (total > 10 or (arms is not None and targets.keys() != arms)
                or any(not isinstance(t, dict) or "gripper" in t for t in targets.values())):
            raise adaptive.Interrupted("Keep the same arms and grip within ten ticks.")
        arms = targets.keys()
        pose_commands(preview, targets, segment["ticks"])
        preview.positions.update({a: t["xyz"] for a, t in targets.items()})
    ctx.adaptive.begin(ctx, args["frame"], total)
    if ctx.adaptive.monitor.loads or ctx.adaptive.monitor.blocked:
        raise adaptive.Interrupted("Resolve the monitored load first.")
    initial = dict(ctx.grounding.grip)
    reports = []
    for i, segment in enumerate(segments):
        report, done = await _track_pose(ctx, segment["targets"], segment["ticks"], act, initial)
        if done or not isinstance(report, dict):
            return report, done
        reports.append(report["position_error_m"])
        for arm, goal in segment["targets"].items():
            miss = math.dist(ctx.grounding.positions[arm], goal["xyz"]) > .02
            if "quat_wxyz" in goal:
                q = ctx.grounding.orientations.get(arm)
                if not q or not is_unit_quat(q):
                    raise adaptive.Interrupted("Missing wrist feedback.")
                rotation = quat_mul(goal["quat_wxyz"], [q[0], -q[1], -q[2], -q[3]])
                miss |= quat_angle_rad(rotation) > .15
            if miss:
                raise adaptive.Interrupted(f"Waypoint {i+1} tracking error. Inspect the current pose.")
    return {"ticks": total, "position_errors_m": reports}, False


async def servo_pose(ctx, args, act):
    ticks = args.get("ticks")
    if (set(args) != {"frame", "targets", "ticks"} or type(ticks) is not int or not 1 <= ticks <= 6):
        raise adaptive.Interrupted("Specify a current frame, targets and 1-6 ticks.")
    ctx.adaptive.begin(ctx, args["frame"], ticks)
    if ctx.adaptive.monitor.loads or ctx.adaptive.monitor.blocked:
        raise adaptive.Interrupted("Resolve the monitored load first.")
    return await _track_pose(ctx, args["targets"], ticks, act, dict(ctx.grounding.grip))


async def _track_pose(ctx, targets, ticks, act, initial):
    ground = ctx.grounding
    for i in range(ticks):
        commands = pose_commands(ground, targets, ticks if not i else None)
        if any(initial.get(a) is None or not 0 <= initial[a] <= 1 for a in commands):
            raise adaptive.Interrupted("Missing grip feedback.")
        feedback, done = await act(ctx, {"arms": commands}, phase="motion")
        if done or feedback.get("outcome") == "rejected":
            return "episode ended" if done else "rejected", done
        proprio = (ctx.last_act_observation or {}).get("proprio", {})
        parts = set(proprio.get("contact_parts_during_action") or [])
        parts.update(t.get("part", "") for t in proprio.get("touching", []) if isinstance(t, dict))
        if any("finger" not in part.lower() for part in parts):
            raise adaptive.Interrupted("Non-finger contact. Inspect before moving.")
        for arm, command in commands.items():
            ratio = ground.grip.get(arm)
            if ratio is None or not 0 <= ratio <= 1 or not xyz(ground.positions.get(arm)):
                raise adaptive.Interrupted("Missing pose or grip feedback.")
            expected = command.get("gripper")
            if .15 < initial[arm] < .965 and ratio >= .965 and expected == 1:
                raise adaptive.Interrupted("Fingers fully closed. Check load before continuing.")
            if abs(ratio-initial[arm]) > .10 and (
                expected is None or (expected-initial[arm]) * (ratio-initial[arm]) <= 0
            ):
                raise adaptive.Interrupted("Unexpected grip change. Check load.")
    errors = {a: round(math.dist(ground.positions[a], p["xyz"]), 5) for a,p in targets.items()}
    return {"ticks": ticks, "position_error_m": errors, "closure": ground.grip}, False


async def operate(ctx, args, act):
    ground, policy = ctx.grounding, ctx.adaptive
    arm, mode, delta = args.get("arm"), args.get("mode"), xyz(args.get("delta"))
    count = args.get("max_actions")
    if (set(args) != {"frame", "arm", "mode", "delta", "max_actions"}
            or not isinstance(arm, str) or arm not in ground.limits or mode not in MODES
            or type(count) is not int or not 1 <= count <= 6
            or not delta or any(isinstance(v, bool) for v in delta)):
        raise adaptive.Interrupted("Invalid arm, mode, delta or action limit.")
    policy.begin(ctx, args["frame"], count)
    if policy.monitor.loads or policy.monitor.blocked:
        raise adaptive.Interrupted("Resolve monitored load before local interaction.")
    spec = ground.limits[arm]
    origin = xyz(ground.positions.get(arm))
    start_ratio = ground.grip.get(arm)
    length = math.hypot(*delta)
    jaw = mode in ("close", "release")
    if not origin or start_ratio is None:
        raise adaptive.Interrupted("Missing pose or grip feedback.")
    if jaw:
        if length:
            raise adaptive.Interrupted("Jaw motion requires zero delta.")
    elif mode == "withdraw":
        if delta[:2] != [0, 0] or not 0 < delta[2] <= .12:
            raise adaptive.Interrupted("Withdraw requires upward Z only, at most 12 cm.")
        if not 0 <= start_ratio <= .15 or ground.contacts != []:
            raise adaptive.Interrupted("Verify open hand and no contact before withdrawing.")
    elif mode == "rotate":
        q, cap = ground.orientations.get(arm), spec.get("max_delta_rot_rad")
        if (not q or not is_unit_quat(q) or spec.get("orientation_lock") or not cap
                or not 0 < length <= 0.6):
            raise adaptive.Interrupted("Rotation unavailable or outside bounds.")
        turn = [math.cos(length/2), *(np.asarray(delta)*math.sin(length/2)/length)]
        desired = quat_mul(turn, q)
    elif not 0 < length <= 0.06 or (mode == "lift" and (delta[:2] != [0, 0] or delta[2] <= 0)):
        raise adaptive.Interrupted("Use up to 6 cm. Lift requires an upward Z displacement only.")
    reason, done, parts = "action limit", False, None
    observed, missing, holds, ticks = set(), False, 0, 0
    last_motion = None
    previous = start_ratio
    for i in range(count):
        cmd = {}
        before = list(ground.positions[arm])
        if jaw:
            cmd["gripper"] = float(mode == "close")
        elif mode == "withdraw":
            remaining = origin[2] + delta[2] - before[2]
            if remaining > .004:
                holds = 0
                cmd["delta_pos"] = [0., 0., min(remaining, spec["max_delta_pos_m"][2])]
        elif mode == "rotate":
            q = ground.orientations.get(arm)
            if not q or not is_unit_quat(q):
                raise adaptive.Interrupted("Missing orientation.")
            cmd["delta_quat"] = stacking.bounded_rotation(q, desired, min(cap, 0.16))
            if quat_angle_rad(cmd["delta_quat"]) < 0.015:
                reason = "angle reached"
                break
        else:
            error = np.asarray(origin) + delta - ground.positions[arm]
            distance = np.linalg.norm(error)
            if distance < 0.003:
                reason = "position reached"
                break
            scale = min(1.0, min(0.012, *spec["max_delta_pos_m"])/distance)
            cmd["delta_pos"] = (scale*error).tolist()
        commands = {a: cmd if a == arm else {} for a in ground.limits}
        feedback, done = await act(ctx, {"arms": commands}, phase=mode)
        ticks += 1
        parts = (feedback.get("proprio") or {}).get("contact_parts_during_action")
        missing |= parts is None
        observed.update(parts or [])
        ratio = ground.grip.get(arm)
        if done or feedback.get("outcome") == "rejected":
            reason = "episode ended" if done else "rejected"
            break
        if ratio is None or not xyz(ground.positions.get(arm)):
            reason = "missing feedback"
            break
        last_motion = math.dist(before, ground.positions[arm])
        if any("finger" not in p.lower() for p in parts or []):
            reason = "non-finger contact"
            break
        if mode == "withdraw":
            if parts is None or parts or not 0 <= ratio <= .15:
                reason = "missing contact feedback" if parts is None else "contact or closure"
                break
            end = ground.positions[arm]
            if math.dist(origin[:2], end[:2]) > .05 or end[2] < before[2] - .004:
                reason = "withdrawal drift"
                break
            if not cmd and last_motion <= .004 and end[2] >= origin[2] + delta[2] - .004:
                holds += 1
                if holds == 2:
                    reason = "hand settled"
                    break
            else:
                holds = 0
        elif jaw:
            if mode == "release" and ratio <= 0.15:
                reason = "opened"
                break
            if mode == "close" and (ratio >= 0.965 or (i >= 2 and abs(previous-ratio) < 0.01)):
                reason = "fully closed" if ratio >= 0.965 else "aperture settled"
                break
        elif abs(ratio-start_ratio) > 0.10:
            reason = "grip changed"
            break
        elif parts and mode == "align":
            reason = "contact"
            break
        previous = ratio
    end = xyz(ground.positions.get(arm))
    return dict(mode=mode, stop=reason, ticks=ticks, start_m=origin, end_m=end,
                travel_m=[round(b-a, 6) for a, b in zip(origin, end, strict=True)] if end else None,
                last_motion_m=last_motion, settled_samples=holds if mode == "withdraw" else None,
                initial_closure=start_ratio, closure=ground.grip.get(arm), contact_parts=parts,
                contacts_seen=sorted(observed), contact_history_complete=bool(ticks and not missing)), done
