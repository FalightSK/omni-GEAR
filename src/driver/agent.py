"""Model-selected interactions in camera coordinates. No semantic proposal stage."""

import base64
import io
import json
import math

from PIL import Image

from driver import adaptive, contact_view, coordinated, operations, stroke
from driver.grounding import xyz


def command_message(current, previous=None):
    """Keep one active user request across observation and history changes."""
    if not previous:
        return {"role": "user", "content": current}
    return {"role": "user", "content": json.dumps(
        {"prior_request_for_reference_only": previous[:1500], "current_request": current},
        ensure_ascii=False,
    )}


ATOMIC_TOKEN_LIMIT = 100_000
ATOMIC_POLICIES = ("principles", "raw", "gear")
GEAR_MODEL = "luna-sol"
GEAR_TOOLS = {"act", "observe", "read_depth", "finish"}


def arm_limits(arms):
    limits = {name: {k: spec[k] for k in ("max_delta_pos_m", "max_delta_rot_rad") if k in spec}
              for name, spec in arms.items()}
    return (" Per-act absolute XYZ limits per axis and rotation limit in radians: "
            + json.dumps(limits, separators=(",", ":")) + ".")


def gear_request(arms, command):
    """The planner sees a goal and hardware limits, never sensor images or tools."""
    return [{"role": "system", "content": (
        "Give the vision controller an advisory strategy in at most 120 words. "
        "You cannot see the scene. Do not invent positions or command motion. "
        "Identify the physical goal, constraints, useful evidence, failure alternatives and "
        "completion checks. The controller sees RGB and can query numeric depth. "
        "It moves with bounded world-frame deltas. "
        + arm_limits(arms))}, command]
ATOMIC_TOOLS = frozenset({
    "observe", "finish", "read_depth", "inspect_patch", "measure_windows", "track_patches",
    "check_reachability", "plan_motion", "position", "operate", "servo_pose", "act",
})


def atomic_prompt(arms, policy):
    """Hold the interface contract constant across the prompt ablation."""
    if policy not in ATOMIC_POLICIES:
        raise ValueError(policy)
    contract = (
        f"Arms: {', '.join(arms)}. Follow the current user request. Call one tool per turn. "
        "Use finish to report the outcome or ask for clarification. Use the current frame. "
        "Pixels are camera-local [x,y] from top left, right and down. World XYZ in meters, "
        "+Z up. Gripper 0 open, 1 closed. Respect safety limits and user restrictions."
    )
    if isinstance(arms, dict):
        contract += arm_limits(arms)
    if policy == "gear":
        return contract.replace("Call one tool per turn.", "Call one tool or batch up to four "
                                "read_depth calls in one turn.") + (
            " You own vision, grounding, motion and correction. The text plan is advisory. "
            "Name useful points with reference. Reuse still-valid geometry. Sense to resolve a "
            "specific uncertainty. If evidence repeats, consider a different view, a safe reversible "
            "motion or reporting blockage. Reserve time for completion and verification. "
            "Use current RGB and numeric depth. Inspect the measured effect of each bounded act. "
            "Only report success supported by observations.")
    if policy == "raw":
        return contract
    return contract + (
        " Choose your own strategy. Judge progress by the requested physical outcome. "
        "Distinguish visible evidence from assumptions about identity, geometry and support. "
        "A hidden region is unknown. A different viewpoint or a small safe change in hand pose "
        "can reveal missing evidence. IK alone does not prove clearance. "
        "Choose motions whose effects you can check. Compare measured motion, contact and "
        "object movement with what you intended. Reconsider stale measurements after movement. "
        "A failed approach rules out that proposal only. Change the assumption responsible "
        "for failure when a safe alternative exists. Reserve time to verify the outcome. "
        "Report uncertainty honestly."
    )


def atomic_tools(base, arms):
    result = []
    for item in tools(base, arms):
        fn = item["function"]
        if fn["name"] not in ATOMIC_TOOLS:
            continue
        if fn["name"] == "read_depth":
            params = fn["parameters"]
            props = dict(params["properties"], reference={
                "type": "string", "minLength": 1, "maxLength": 32,
                "description": "Optional name for one of four recent points. Stale after motion."})
            item = dict(item, function=dict(fn, parameters=dict(params, properties=props), description=(
                "Measure current RGB camera region {x0,y0,x1,y1}, inclusive pixels up to 32x32. "
                "Equal endpoints select one pixel. Returns center world_xyz_m [x,y,z], "
                "per-arm offsets and point height above calibrated floor. Null if unavailable. "
                "A measurement is not a clearance check or a grasp target.")))
        if fn["name"] == "track_patches":
            item = dict(item, function=dict(fn, description=(
                "Measure compact vivid patches using your camera, hue intervals in degrees "
                "(wrap allowed) and inclusive bounding box area limits in pixels. "
                "Patch labels apply only to this observation.")))
        result.append(item)
    return result


def prompt(arms):
    return (
        f"Arms: {', '.join(arms)}. Decide the strategy and call one tool per turn. "
        "The first user message gives the command. Follow only the current request. Use a prior "
        "request to resolve references, never as evidence of success. Corrections override it. "
        "Use the current scene to identify the intended object, destination and any restrictions. "
        "For a clear, feasible action, act. A missing choice of arm or method is yours to make. "
        "A politely phrased action request still asks for action. For information-only questions "
        "or a request to stay still, answer without moving. If the intended outcome "
        "remains ambiguous, use finish to ask a specific question before moving. "
        "For an infeasible request, explain the constraint. "
        "Finish reports are unverified. Distinguish observations from assumptions. For placement, "
        "verify release, hand withdrawal and stable support. An expired withdrawal is unconfirmed. "
        "For open-hand vertical retreat in clear space prefer operate withdraw with room for "
        "two stationary samples. Hand settling alone cannot prove object support. "
        "Report any remaining uncertainty. "
        "The latest images are already supplied. observe without movement repeats the same view. "
        "Pixel [x,y] starts at the upper left, x right, y down. "
        "World offsets are meters, +Z up. Use current frame numbers. You may measure depth, "
        "reach with position, directly control with act, or choose a guarded contact. "
        "Gripper 0 is open and 1 is closed. Check measured closure and contact before lifting. "
        "For horizontal pushes specify the center of a visible raised straight segment and "
        "a short pixel vector from its center along its length (not the direction of travel). "
        "Specify the push direction separately in birdview. If blocked, inspect the evidence, "
        "change point or approach, or stop safely. Never repeat a rejected command unchanged. "
        f"Per-axis act limits (m): { {a: s.get('max_delta_pos_m') for a, s in arms.items()} }."
    )


def remember_point(policy, name, camera, region, reading):
    """Names come from the model. Only store observed coordinates, never a motion goal."""
    policy.measurements.pop(name, None)
    if reading["world_xyz_m"] is None:
        return
    policy.measurements[name] = (policy.generation, {
        "camera": camera, "region": [region[k] for k in ("x0", "y0", "x1", "y1")],
        "frame": policy.frame, "world_xyz_m": reading["world_xyz_m"],
    })
    if len(policy.measurements) > 4:
        policy.measurements.pop(next(iter(policy.measurements)))


def sensing_feedback(policy, actions, calls):
    """Count model decisions since the last accepted act, without selecting tools."""
    if actions != policy.sensing_actions:
        policy.sensing_actions = actions
        policy.sensing_turns = policy.repeated_regions = 0
        policy.sensing_regions.clear()
    if calls and all(name in ("observe", "read_depth") for name, _ in calls):
        policy.sensing_turns += 1
        for name, args in calls:
            if name == "read_depth":
                key = json.dumps([args.get("camera"), args.get("region")], sort_keys=True)
                policy.repeated_regions += int(key in policy.sensing_regions)
                policy.sensing_regions.add(key)


def recovery_context(messages, policy, *, seconds_left=None, depth_left=None):
    """Retain a bounded correction across inspection turns without prescribing a motion."""
    if getattr(policy, "atomic", False):
        facts = {"rejections": policy.failures, "last_error": policy.last_correction,
                 "pose_checks": list(policy.feasibility.values())}
        facts = {k: v for k, v in facts.items() if v}
        if getattr(policy, "sensing_turns", 0):
            facts.update(sensing_turns_since_act=policy.sensing_turns,
                         distinct_depth_requests=len(policy.sensing_regions),
                         repeated_regions=policy.repeated_regions)
        if seconds_left is not None:
            facts.update(seconds_left=max(0, int(seconds_left)), tokens_left=policy.tokens,
                         depth_left=depth_left)
        if policy.measurements:
            facts["measured_points"] = {
                k: dict(point, stale=generation != policy.generation)
                for k, (generation, point) in policy.measurements.items()}
        if not facts:
            return messages
        return [*messages, {"role": "user", "content": "Controller data "
                            + json.dumps(facts, separators=(",", ":"))}]
    if getattr(policy, "rejected_requests", None):
        messages = [messages[0], {"role": "user", "content": (
            "Earlier unsuccessful requests in this observation. Tracked regions are camera and "
            "pixel XYWH. Changing a label alone does not change geometry. Reconsider the plan.\n"
            + "\n".join(policy.rejected_requests))}, *messages[1:]]
    if getattr(policy, "feasibility", None):
        note = json.dumps(list(policy.feasibility.values()), separators=(",", ":"))
        messages = [messages[0], {"role": "user", "content": (
            "Current fixed-orientation IK estimates only. Null is inconclusive. "
            "No collision guarantee. " + note)}, *messages[1:]]
    if not policy.last_correction:
        return messages
    reason = policy.last_correction
    if not policy.failures:
        if reason.startswith("Grip changed during motion"):
            return [*messages, {"role": "user", "content": reason}]
        return messages
    if "outside local transfer workspace" in reason or "crossing or closely spaced" in reason:
        hint = ("Only this proposed transfer was rejected. The limit applies to each transfer. "
                "The overall goal is still unresolved. Consider other plans and test uncertain poses "
                "with check_reachability or plan_motion. Preserve the requested goal and all limits.")
    elif "No clear route" in reason or "occlu" in reason or "probe_hit_robot" in reason:
        hint = ("Distinguish missing visibility from a physical obstruction. For overhead occlusion "
                "position accepts fallback_camera and optionally second_camera if the first view "
                "is also masked. A nearest sample may be the load or another surface. Compare "
                "its world height with the hand and visible load extent when considering a "
                "different waypoint. A single sample never proves clearance. Check budgets. "
                "Do not force an unverified route.")
    elif "grasp" in reason.lower() or "rim" in reason.lower():
        hint = ("Inspect a different contact surface or approach. For a custom grasp use measured "
                "clearance, position and operate with feedback. Verify contact before lifting.")
    else:
        hint = "Use a different supported approach or inspect the missing evidence."
    return [*messages, {"role": "user", "content": (
        f"Controller feedback ({max(0, 3-policy.failures)} remaining before rejection stop): "
        f"{reason[:260]} {hint} Never force unsafe motion. Finish if no safe plan exists."
    )}]


def remember_query(policy, arm, target, result):
    """Bound memory by unique arm and endpoint. Repeated checks replace older estimates."""
    key = arm, tuple(target)
    prior = policy.feasibility.pop(key, {})
    item = dict(arm=arm, xyz=target, reachable=result["reachable"], error_m=result["position_error_m"])
    if "segment" in result:
        item["segment"] = result["segment"]["status"]
    elif "segment" in prior:
        item["segment"] = prior["segment"]
    policy.feasibility[key] = item
    if len(policy.feasibility) > 6:
        del policy.feasibility[next(iter(policy.feasibility))]


def tools(base, arms):
    offered = [t for t in base if t["function"]["name"] in {"act", "observe", "finish", "read_depth"}]
    names = {t["function"]["name"] for t in offered}
    if "act" not in names:
        return offered
    arm = {"type": "string", "enum": list(arms)}
    if any(t["function"]["name"] == "check_reachability" for t in base):
        query = dict(frame=adaptive.FRAME, arm=arm, target_xyz={
            "type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3})
        offered.append(adaptive.schema(
            "check_reachability", "Read-only local IK at current orientation for absolute world XYZ "
            "in meters. Null means unconfirmed. No collision check. 24 queries shared with plan_motion.",
            query, query))
        if "read_depth" in names:
            offered.append(adaptive.schema(
                "plan_motion", "Read-only straight segment from current pinch to absolute world XYZ "
                "in meters. Checks sampled IK, hand spacing, floor and visible tool corridor. Costs depth "
                "queries. Not a full collision test. No execution.", query, query))
    offered.extend(operations.schemas(arm, "read_depth" in names))
    if len(arms) > 1:
        offered.append(operations.pose_schema(arms))
        offered.append(operations.pose_schema(arms, path=True))
    reach = dict(frame=adaptive.FRAME, arm=arm, offset=adaptive.OFFSET,
                 max_actions={"type": "integer", "minimum": 1, "maximum": 8})
    properties = dict(reach)
    properties["direct_only"] = {
        "type": "boolean", "description": "Check only steps toward the target. Stop before "
        "searching detours to save depth reads. Optical depth shortfall means unverified "
        "clearance, not a required lift distance.",
    }
    if "read_depth" in names:
        properties["fallback_camera"] = {
            "type": "string", "description": "Optional visible camera name for occluded overhead steps.",
        }
        if any(t["function"]["name"] == "check_reachability" for t in offered):
            properties["second_camera"] = {
                "type": "string", "description": "Optional different RGB view if fallback_camera is "
                "robot-masked or out of frame. Checks fixed-orientation IK per step. Stable finger "
                "contacts moving with one hand can persist. Changed or uncertain contact stops motion.",
            }
    offered.append(adaptive.schema("position", "Reach by world offset from current pinch, preserve grip.",
                                   properties, reach))
    if "read_depth" in names:
        pair = {"type": "array", "items": {"type": "integer"}, "minItems": 2, "maxItems": 2}
        fields = dict(frame=adaptive.FRAME, arm=arm, camera={"type": "string"}, pixel=pair)
        offered.append(adaptive.schema("press_at", "Press downward at pixel and withdraw on release.",
                                       fields, fields))
        push = dict(**fields, along=pair,
                    toward={"type": "string", "enum": ["left", "right", "up", "down"]})
        offered.append(adaptive.schema("push_at", "Align to a measured bar and push across it. "
                                       "along is an offset in pixels. toward is in birdview.", push, push))
        if len(arms) == 2:
            from driver.program import plan_tools

            band = {"type": "array", "items": {"type": "integer", "minimum": 0, "maximum": 359},
                    "minItems": 2, "maxItems": 2}
            filters = dict(frame=adaptive.FRAME,
                           cameras={"type": "array", "items": {"type": "string"}, "minItems": 1},
                           hue_ranges={"type": "array", "items": band, "minItems": 1, "maxItems": 8},
                           area_px=pair)
            offered.append(adaptive.schema(
                "track_patches", "Optional HSV tracking for compact vivid patches. Choose cameras, "
                "hue ranges in degrees (wrap allowed), and [min,max] bounding box area in original "
                "pixels. Returns new letters, boxes and hue for this frame. Replaces previous letters. "
                "For manipulate use wrist letters for picks, birdview for fixed supports, or an earlier "
                "pick letter for a moved support. Tracking checks lift and support movement.",
                filters, filters))
            offered.extend(plan_tools(arms))
            redirect = dict(frame=adaptive.FRAME, destinations={
                "type": "object", "properties": {a: {"type": "string"} for a in arms},
                "additionalProperties": False})
            offered.append(adaptive.schema(
                "place_held", "After a support moves, track again and provide a new birdview "
                "letter per loaded arm. Do not pick again.", redirect, redirect))
        if set(arms) == {"robot0"}:
            shift = dict(frame=adaptive.FRAME, direction={"type": "string", "enum": ["+Y", "-Y", "-X"]})
            offered.append(adaptive.schema("clear_view", "Reposition the initially empty hand to uncover "
                                           "the overhead camera. Lift 12 cm while moving +Y (right) or "
                                           "-Y (left) 17 cm, or -X (back) 14 cm. Returns fresh images.",
                                           shift, shift))
            box = {"type": "array", "items": {"type": "integer"}, "minItems": 4, "maxItems": 4}
            move = dict(frame=adaptive.FRAME, source=box, destination=box,
                        grasp={"type": "string", "enum": ["top", "rim", "side"]},
                        support={"type": "string", "enum": ["surface", "container", "incline"]})
            offered.append(adaptive.schema(
                "relocate", "Grasp, verify lift and place at two model-chosen birdview windows. "
                "Each [x0,y0,x1,y1] in original pixels. Center tightly on the source and intended "
                "landing area. Use rim to pinch a hollow wall, side for tall objects. "
                "Support: surface for placement ON a shallow or flat support, container for placement "
                "INSIDE a deep enclosing rim, incline for a sloped support.", move, move))
    return offered


def available_tools(schemas, depth_left, monitor=None, *, actions=0, holding=False, tilt_deg=0,
                    pending_source=None):
    """Mirror executor prerequisites without selecting a recovery strategy."""
    unavailable = {"clear_view"} if actions else set()
    if holding or tilt_deg > 15:
        unavailable.add("relocate")
    if depth_left == 0:
        unavailable.update({"inspect_patch", "measure_windows", "plan_motion", "read_depth", "press_at",
                            "push_at", "relocate", "place_held"})
    if monitor is not None:
        if monitor.loads or monitor.blocked:
            unavailable.update({"operate", "servo_pose", "servo_path", "press_at", "push_at"})
        if monitor.loads:
            unavailable.add("clear_view")
        if not monitor.loads or monitor.blocked not in (
            "destination moved", "destination visibility lost"
        ):
            unavailable.add("place_held")
    if pending_source and "relocate" not in unavailable:
        schemas = list(schemas)
        for i, schema in enumerate(schemas):
            fn = schema["function"]
            if fn["name"] == "relocate":
                params = fn["parameters"]
                props = dict(params["properties"], confirm_change={
                    "type": "boolean", "description": "Only for the exact changed source after "
                    "checking its identity against the instruction and current image."})
                schemas[i] = dict(schema, function=dict(fn, parameters=dict(params, properties=props)))
    if not unavailable:
        return schemas
    return [tool for tool in schemas if tool["function"]["name"] not in unavailable]


def track_patches(ctx, args):
    """Bind only the model's current-frame filter results. Never infer assignments."""
    cameras, bands, area = (args.get(k) for k in ("cameras", "hue_ranges", "area_px"))
    images = ctx.grounding.images
    if (set(args) != {"frame", "cameras", "hue_ranges", "area_px"}
            or not isinstance(cameras, list) or not cameras
            or not all(isinstance(k, str) and images.get(k) and not k.endswith("_depth") for k in cameras)
            or len(set(cameras)) != len(cameras)
            or not isinstance(bands, list) or not 1 <= len(bands) <= 8
            or not all(_pair(b) and 0 <= min(b) <= max(b) < 360 for b in bands)
            or not _pair(area) or not 0 < area[0] <= area[1]):
        raise adaptive.Interrupted("Specify RGB cameras, hue bands in degrees and positive area bounds.")
    found, measurements = {}, {}
    for camera in cameras:
        for region in coordinated.regions(camera, coordinated._rgb(images[camera])):
            _, _, w, h = region.box
            hue = round(region.hue * 360 / 256) % 360
            if not area[0] <= w*h <= area[1] or not any(
                    (hue-lo) % 360 <= (hi-lo) % 360 for lo, hi in bands):
                continue
            if len(found) >= 26:
                raise adaptive.Interrupted("Too many matches. Narrow the requested ranges.")
            key = chr(65+len(found))
            found[key] = region
            measurements[key] = dict(camera=camera, xywh=region.box, hue_deg=hue)
    ctx.paired_regions = found
    return measurements


def contact_key(ctx, tag):
    """The agent reuses the same placeholder for different physical selections."""
    if not ctx.adaptive.agent_led:
        return tag
    return (ctx.grounding.generation, ctx.adaptive.pick, tuple(sorted(ctx.visual_regions[tag].items())))


def compact_results(messages):
    """Deduplicate telemetry in the outgoing copy only. Keep every call and outcome."""
    result = list(messages)
    latest = {}
    for i in range(len(messages)-1, -1, -1):
        msg = messages[i]
        content = msg.get("content")
        if msg["role"] != "tool" or not isinstance(content, str) or not content.startswith("{"):
            continue
        try:
            data = json.loads(content)
        except ValueError:
            continue
        if data.get("type") == "adaptive_event":
            # Tool call already identifies the skill. Preserve frame, effects and motion.
            for key in ("type", "turn", "skill"):
                data.pop(key, None)
            for key in ("positions", "remaining", "effects"):
                if key in data:
                    if key in latest and data[key] == latest[key]:
                        del data[key]
                    else:
                        latest[key] = data[key]
        result[i] = dict(msg, content=json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    return result


def compact_views(messages):
    """Combine the current RGB panels without resampling or removing camera evidence."""
    result = list(messages)
    prefix = "data:image/png;base64,"
    for i in reversed(range(len(messages))):
        msg = messages[i]
        parts = msg.get("content")
        if msg["role"] != "user" or not isinstance(parts, list):
            continue
        images = [j for j, part in enumerate(parts) if part.get("type") == "image_url"]
        if len(images) < 2:
            continue
        if any(not j or not parts[j-1].get("text", "").startswith("camera: ")
               or not parts[j]["image_url"]["url"].startswith(prefix) for j in images):
            return messages
        panels = [coordinated._rgb(parts[j]["image_url"]["url"][len(prefix):]) for j in images]
        width = max(p.width for p in panels)
        x = y = row_height = 0
        origins = []
        for panel in panels:
            if x + panel.width > width:
                x, y, row_height = 0, y + row_height, 0
            origins.append((x, y))
            row_height = max(row_height, panel.height)
            x += panel.width
        size = (width, y + row_height)
        if max(size) > 1536 or size[0]*size[1] > 1048576:
            return messages
        canvas = Image.new("RGB", size)
        labels = ["Use local pixel coordinates within each named view."]
        for j, panel, (x, y) in zip(images, panels, origins, strict=True):
            canvas.paste(panel, (x, y))
            labels.append(f"Rows {y}-{y+panel.height-1}, columns {x}-{x+panel.width-1}: "
                          + parts[j-1]["text"])
        buf = io.BytesIO()
        canvas.save(buf, format="PNG")
        url = prefix + base64.b64encode(buf.getvalue()).decode()
        rest = [p for j, p in enumerate(parts) if j not in images and j+1 not in images]
        result[i] = dict(msg, content=rest + [{"type": "text", "text": "\n".join(labels)},
                                             {"type": "image_url", "image_url": {"url": url}}])
        break
    return result


def _views(images):
    """Pack equal-size views losslessly. Pixel addresses stay local to each camera."""
    rgb = {k: v for k, v in images.items() if v and not k.endswith("_depth")}
    wrists = sorted(k for k in rgb if k.endswith("_eye_in_hand"))
    if len(wrists) == 1 and "birdview" in rgb:
        wrists = ["birdview", wrists[0]]
    if len(wrists) == 2:
        left, right = (coordinated._rgb(rgb[k]) for k in wrists)
        if left.size == right.size:
            w, h = left.size
            pair = Image.new("RGB", (2*w, h))
            pair.paste(left)
            pair.paste(right, (w, 0))
            buffer = io.BytesIO()
            pair.save(buffer, format="PNG")
            for k in wrists:
                del rgb[k]
            label = (f"left panel {wrists[0]}, right panel {wrists[1]}. Each {w} x {h} pixels. "
                     "Use local coordinates starting at (0,0) in each panel.")
            yield label, base64.b64encode(buffer.getvalue()).decode()
    for camera, encoded in rgb.items():
        w, h = coordinated._rgb(encoded).size
        yield f"{camera} ({w} x {h} pixels)", encoded


def observation(ctx, meta, images):
    ctx.paired_regions = {}
    state = ctx.adaptive
    state.refresh(ctx.grounding)
    ctx.observed_arms = dict(meta["proprio"].get("arms") or {})
    parts = [{"type": "text", "text": f"Current frame {state.frame}. Actions left "
              f"{ctx.recovery.remaining}. Depth remaining {ctx.recovery.depth_left}. "
              + json.dumps(meta["proprio"], separators=(",", ":"))}]
    for label, encoded in _views(images):
        parts.extend([{"type": "text", "text": f"camera: {label}"},
                      {"type": "image_url", "image_url": {"url": "data:image/png;base64,"+encoded}}])
    return parts


def _pair(value):
    return isinstance(value, list) and len(value) == 2 and all(type(v) is int for v in value)


def measurement_progress(ctx, args, result, prior_keys):
    """Credit one new measured target patch per frame. Keep rejected proposals and physical stops."""
    ground, policy = ctx.grounding, ctx.adaptive
    if (not policy.failures or policy.monitor.blocked or ground.step is None
            or policy.measurement_generation == ground.generation):
        return False
    for request, evidence in zip(args.get("windows", [args]), result.get("evidence", [result]), strict=True):
        if evidence.get("visibility") != "measured":
            continue
        patch = dict(zip(("x0", "y0", "x1", "y1"), request["window"], strict=True))
        key = request["camera"], json.dumps(patch, sort_keys=True)
        sample = ground.cache.get(key)
        if (key not in prior_keys and sample and sample.get("step") == ground.step
                and sample.get("outcome") == "completed"):
            policy.measurement_generation = ground.generation
            policy.failures -= 1
            return True
    return False


def window_heights(ground, camera, box):
    """Expose only sampled pixel coordinates and heights from the requested current patch."""
    if not box or ground.step is None:
        return None
    data = ground.cache.get((camera, json.dumps(box, sort_keys=True)))
    if (not data or data.get("step") != ground.step or data.get("outcome") != "completed"
            or data.get("center_on_robot") or data.get("closest_on_robot")):
        return None
    if not isinstance(data.get("points"), list):
        return None
    rows = []
    for sample in data["points"][:16]:
        if not isinstance(sample, dict):
            continue
        u, v, point = sample.get("u"), sample.get("v"), xyz(sample.get("xyz"))
        if (type(u) is int and type(v) is int and point and type(point[2]) is not bool
                and box["x0"] <= u <= box["x1"] and box["y0"] <= v <= box["y1"]):
            rows.append([u, v, round(point[2], 5)])
    if rows:
        return {"camera": camera, "pixel_xy_world_z_m": rows,
                "note": "Sparse samples may span unrelated surfaces. They do not establish a rim."}
    return None


def checked_windows(policy, args, size):
    """Previous boxes convey intent only. Never use them to drive motion."""
    regions = windows({k: v for k, v in args.items() if k != "confirm_change"}, size)
    source = tuple(args["source"])
    old = policy.source_window
    current = (policy.frame, source)
    changed = old and any(source[i] > old[i+2] or old[i] > source[i+2] for i in (0, 1))
    if "confirm_change" in args and not (
            changed and args["confirm_change"] is True and current == policy.pending_source):
        raise adaptive.Interrupted("Change confirmation does not match the pending frame and source.")
    if changed and "confirm_change" not in args:
        policy.pending_source = current
        raise adaptive.Interrupted(
            f"Source changed from {old} to non-overlapping {source}. Neither is verified. "
            "Check the requested identity in current views using camera-local pixels. Correct the "
            "selection or explicitly confirm this exact new source with confirm_change=true.")
    policy.pending_source = None
    policy.source_window = source
    return regions


def windows(args, size):
    if (set(args) != {"frame", "source", "destination", "grasp", "support"}
            or args["grasp"] not in ("rim", "top", "side")
            or args["support"] not in ("surface", "container", "incline")):
        raise adaptive.Interrupted("Specify grasp, support and two overhead windows.")
    result = {}
    for key in ("source", "destination"):
        box = args[key]
        if (not isinstance(box, list) or len(box) != 4 or any(type(v) is not int for v in box)
                or any(not 0 <= a < b < n for a, b, n in zip(box[:2], box[2:], size, strict=True))):
            raise adaptive.Interrupted(f"Invalid {key} window for birdview {size}.")
        result[key.upper()] = dict(zip(("x0", "y0", "x1", "y1"), box, strict=True))
    if args["source"] == args["destination"]:
        raise adaptive.Interrupted("Select distinct pickup and landing windows.")
    return result


def inner_window(box):
    """Shrink a mixed-depth measurement around the user's selected pixel, without retargeting."""
    if min(box["x1"] - box["x0"], box["y1"] - box["y0"]) < 10:
        return None
    u, v = ((box[k+"0"]+box[k+"1"])//2 for k in "xy")
    return dict(x0=u-4, x1=u+4, y0=v-4, y1=v+4)


def support_strips(box, expanded):
    """Extend each axis independently to avoid mixing in adjacent surfaces."""
    for axis in "yx":
        strip = {k: expanded[k] if k.startswith(axis) else v for k, v in box.items()}
        if strip != box and strip != expanded:
            yield strip


def same_aim(first, second):
    a, b = (xyz(p.get("center_3d")) for p in (first, second))
    return bool(a and b and not first.get("center_on_robot") and not second.get("center_on_robot")
                and not second.get("closest_on_robot") and second.get("outcome") == "completed"
                and math.dist(a, b) <= 0.006)


def consistent_center(first, second):
    return (same_aim(first, second) and not second.get("warning")
            and second.get("surface", {}).get("state") == "measured")


def mixed_wrist_depth(sample, hand):
    """The original lift verifier requires both points within 10 cm of the pinch."""
    center, near = (xyz(sample.get(k)) for k in ("center_3d", "closest_3d"))
    return bool(xyz(hand) and center and near and not sample.get("closest_on_robot")
                and math.dist(center, hand) > 0.10 >= math.dist(near, hand))


def line_feedback(images, edge, patches):
    """Report measurement uncertainty without silently choosing another contact."""
    heights = [round(p["center_3d"][2], 4) for p in patches]
    views = {name: coordinated._rgb(data).size for name, data in images.items()
             if name != edge.camera and data and not name.endswith("_depth")}
    message = (f"No continuous raised line in {edge.camera} at {list(edge.center)} "
               f"along {list(edge.offset)}. Center, minus and plus heights (m): {heights}. ")
    if views:
        return (message + f"Other RGB cameras and local sizes: {views}. Try push_at from a different "
                "view where both ends are visible, preferably at higher resolution. "
                "Reselect center and along in that camera. Keep toward in birdview coordinates.")
    return message + "Check the center and orientation against the image."


async def contact(ctx, name, args, act, read):
    state, ground = ctx.adaptive, ctx.grounding
    if state.monitor.loads or state.monitor.blocked or ctx.holding_likely:
        raise adaptive.Interrupted("Contact requires a free hand without a pending load.")
    camera, arm, pixel = args.get("camera"), args.get("arm"), args.get("pixel")
    fields = {"frame", "arm", "camera", "pixel"}
    if name == "push_at":
        fields.update(("along", "toward"))
    if (set(args) != fields or not isinstance(arm, str) or arm not in ground.limits
            or not isinstance(camera, str) or not ground.images.get(camera)
            or camera.endswith("_depth") or not _pair(pixel)):
        raise adaptive.Interrupted("Choose an available arm, RGB camera and integer pixel pair.")
    size = coordinated._rgb(ground.images[camera]).size
    if any(not 3 <= v < n-3 for v, n in zip(pixel, size, strict=True)):
        raise adaptive.Interrupted(f"Point outside the measurable interior of {size}.")
    if name == "press_at":
        x, y = pixel
        point = await stroke._measure(ctx, read, camera, dict(x0=x-3, x1=x+3, y0=y-3, y1=y+3))
        done = await stroke.Stroke(ctx, act, arm, stroke._target(ground, arm, point)).press()
        return "Episode ended" if done else "Press released. Check the new observation.", done

    along = args["along"]
    if not _pair(along) or max(map(abs, along)) > max(size) or math.hypot(*along) < 4:
        raise adaptive.Interrupted("Supply a pixel offset along the selected feature, at least 4 px.")
    edge = contact_view.Edge(camera, tuple(pixel), tuple(along))
    regions = list(edge.patches(size))
    if len(regions) != 3 or (ctx.recovery.depth_left or 0) < 5:
        raise adaptive.Interrupted("Need three in-frame depth patches and clearance measurements.")
    patches = []
    for region in regions:
        data = await read(ctx, camera, region)
        if (data.get("step") != ground.step or data.get("outcome") != "completed"
                or data.get("center_on_robot") or data.get("closest_on_robot")
                or not xyz(data.get("center_3d"))):
            raise adaptive.Interrupted(f"Invalid or occluded measurement at {region}.")
        patches.append(data)
    fit = contact_view.fit_edge(edge, patches, ground.generation)
    if fit is None:
        raise adaptive.Interrupted(line_feedback(ground.images, edge, patches))
    center, direction = stroke.line_motion(fit.anchors, args["toward"])
    point = stroke._target(ground, arm, center.tolist())
    ctx.log({"type": "stroke_line", "point": point.tolist(), "direction": direction.tolist()})
    done = await stroke.Stroke(ctx, act, arm, point).push(direction, read)
    return "Episode ended during contact", done
