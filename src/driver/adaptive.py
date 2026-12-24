"""Observation-scoped robot goals. Local skills never resolve task semantics."""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field

from driver import coordinated, planning
from driver.grounding import between_candidates, visual_index, xyz
from driver.monitor import Monitor
from driver.replay import json_text


class Interrupted(Exception):
    """Return initiative to the model before issuing another action."""


class PartialReach(Interrupted):
    """A contact-free reach advanced, then stopped for a new observation."""


def grip_interruption(ctx, start, current, target, before, after):
    """Preserve the grip stop and distinguish measured progress from a rejected proposal."""
    reason = f"Grip changed during motion ({before} to {after}). Stop and check contact and load."
    return _reach_stop(ctx, start, current, target, after, reason)


def _reach_stop(ctx, start, current, target, after, reason):
    observation = getattr(ctx, "last_act_observation", None) or {}
    proprio = observation.get("proprio", {})
    gain = math.dist(start, target) - math.dist(current, target)
    if (getattr(getattr(ctx, "adaptive", None), "agent_led", False) and gain > .004
            and observation.get("step") is not None and observation["step"] == ctx.grounding.step
            and proprio.get("contact_parts_during_action") == [] and proprio.get("touching") == []
            and not getattr(ctx, "holding_likely", True) and after is not None):
        return PartialReach(f"{reason} Advanced {gain:.3f} m toward target. No contact reported.")
    return Interrupted(reason)


def arguments(raw):
    """Require one complete object, with unique keys and finite numeric values."""
    def unique(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError("duplicate key")
        return obj

    def finite(value):
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("non-finite number")
        return number

    if not isinstance(raw, str):
        return None
    try:
        args = json.loads(raw, object_pairs_hook=unique, parse_constant=finite, parse_float=finite)
    except (ValueError, RecursionError):
        return None
    return args if isinstance(args, dict) else None


def jaw_survey(ctx, sample):
    """A half-closed hand can obscure a wider patch. Get a new view before selection."""
    hint = sample.get("geom_hint", {})
    width, height = hint.get("span_y_m"), hint.get("height_span_m")
    center, hand = xyz(sample.get("center_3d")), xyz(ctx.current_ee_pos)
    ratio, gap = ctx.current_gripper_ratio, ctx.jaw_travel
    if (not center or not hand or sample.get("step") != ctx.grounding.step
            or sample.get("outcome") != "completed" or sample.get("camera") != "birdview"
            or sample.get("center_on_robot") or sample.get("closest_on_robot")
            or sample.get("raised_ring") or hint.get("concave_rim")
            or not xyz([height, width, gap]) or not 0.012 <= height < 0.10
            or type(ratio) not in (int, float) or not 0.15 < ratio < 0.9
            or not 0 < gap <= width < gap/(1-ratio) or center[2] >= hand[2]):
        return None
    return "-Y" if center[1] > hand[1] else "+Y"


def obscured(ground, sample, blocked, measured, *, protect_edge=False):
    """Clear a view dominated by distinct robot hits, ignoring an incidental obstruction."""
    if (sample.get("outcome") != "completed" or sample.get("camera") != "birdview"
            or sample.get("step") != ground.step or ground.step is None
            or not (sample.get("center_on_robot") or sample.get("closest_on_robot"))):
        return False
    # Overlapping windows can hit exactly the same part of the arm.
    key = "closest_3d" if sample.get("closest_on_robot") else "center_3d"
    point = xyz(sample.get(key))
    # A fixed link or the base can occupy several overhead crops. Only
    # local hand occlusions are likely to clear on a short wrist survey.
    local = point and any(math.dist(point[:2], hand[:2]) <= 0.10 for hand in ground.positions.values())
    # A distinct partially covered surface can be just outside the wrist
    # footprint. Count it only after a local hit, never as the first hit.
    edge = (protect_edge and blocked and sample.get("closest_on_robot")
            and not sample.get("center_on_robot") and xyz(sample.get("center_3d")))
    if not point or not (local or edge):
        return False
    blocked.add(tuple(point))
    return len(blocked) >= 2 and 2*len(blocked) > measured


def needs_rim_view(ctx, blocked):
    """A local arm occlusion matters when the requested geometry is still missing."""
    if (not blocked or ctx.adaptive.pick != "top_rim" or ctx.requires_between
            or ctx.requires_container or (ctx.recovery.depth_left or 0) < 16):
        return False
    shapes = [v["shape"] for v in ctx.measured_candidates.values()]
    # Keep eight fresh measurements and eight reads for the route and grasp.
    # A single incidental robot hit in an otherwise clear view is insufficient.
    obscured_count = shapes.count("occluded")
    return ("raised ring" not in shapes and obscured_count >= 2
            and 3 * obscured_count >= len(shapes))


def unsupported_rim(sample, step):
    """A resolved, unobstructed depth patch must support the requested inner-wall grasp."""
    surface = sample.get("surface") or {}
    hint = sample.get("geom_hint") or {}
    return bool(step is not None and sample.get("step") == step and sample.get("camera") == "birdview"
                and sample.get("outcome") == "completed" and surface.get("state") == "measured"
                and surface.get("agreement") != "conflict" and not sample.get("warning")
                and not (sample.get("center_on_robot") or sample.get("closest_on_robot"))
                and "height_span_m" in hint and not hint.get("concave_rim")
                and not sample.get("raised_ring") and not sample.get("tilted_ring"))


def uncovered_windows(coarse, strong):
    """Look for split components whose centers have no existing label."""
    for patch in strong.values():
        x = (patch["x0"] + patch["x1"]) / 2
        y = (patch["y0"] + patch["y1"]) / 2
        if not any(box["x0"] <= x <= box["x1"] and box["y0"] <= y <= box["y1"]
                   for box in coarse.values()):
            yield patch


async def recover_rims(ctx, read):
    """Recover omitted windows from RGB edges, retaining only measured rims."""
    ground = ctx.grounding
    image = ground.images.get("birdview")
    if (ctx.adaptive.pick != "top_rim" or not image or not ctx.visual_regions
            or any(v["shape"] == "raised ring" for v in ctx.measured_candidates.values())):
        return []
    # Use the existing strong-edge detector with a larger pool than the
    # initial sheet. Prefer parts that persist across two nearby thresholds.
    pools = [visual_index(image, threshold=t, limit=18) for t in (55, 50)]
    if not all(pools):
        return []
    first, second = (list(uncovered_windows(ctx.visual_regions, p[0])) for p in pools)
    matches = [p for p in first if any(max(abs(p[k]-other[k]) for k in p) <= 2 for other in second)]
    accepted = []
    for patch in sorted(matches, key=lambda p: p["x1"]-p["x0"], reverse=True)[:3]:
        if (ctx.recovery.depth_left or 0) <= 8:
            break
        data = await read(ctx, "birdview", patch)
        if (data.get("outcome") == "completed" and data.get("step") == ground.step
                and not data.get("center_on_robot") and not data.get("closest_on_robot")
                and (data.get("raised_ring") or data.get("tilted_ring"))):
            accepted.append(patch)
    return accepted


async def split_supports(ctx, read):
    """Recover level interiors hidden in windows that merge nearby outlines."""
    ground = ctx.grounding
    image = ground.images.get("birdview")
    mixed = [ctx.visual_regions[k] for k, v in ctx.measured_candidates.items()
             if v["shape"] == "inclined surface" and v["height_m"] > 0.4
             and k in ctx.visual_regions]
    if (not mixed or not image or ctx.adaptive.place != "on_surface"
            or (ctx.recovery.depth_left or 0) <= 8):
        return []
    pools = [visual_index(image, threshold=t, limit=18) for t in (30, 35)]
    if not all(pools):
        return []
    first, second = [p[0].values() for p in pools]
    for box in sorted(first, key=lambda p: p["x1"] - p["x0"], reverse=True):
        if not any(max(abs(box[k] - other[k]) for k in box) <= 2 for other in second):
            continue
        x, y = ((box[a+"0"] + box[a+"1"]) // 2 for a in "xy")
        half = min(box[a+"1"] - box[a+"0"] for a in "xy") // 4
        if half < 4 or not any(r["x0"] <= x <= r["x1"] and r["y0"] <= y <= r["y1"] for r in mixed):
            continue
        if any(max(abs(r["x0"]+r["x1"]-2*x), abs(r["y0"]+r["y1"]-2*y)) <= 4
               for r in ctx.visual_regions.values()):
            continue
        patch = dict(x0=x-half, y0=y-half, x1=x+half, y1=y+half)
        data = await read(ctx, "birdview", patch)
        points = [xyz(p.get("xyz")) for p in data.get("points", ())]
        if (data.get("outcome") == "completed" and data.get("step") == ground.step
                and data.get("center_on_robot") is False and data.get("closest_on_robot") is False
                and len(points) >= 9 and all(points)
                and max(p[2] for p in points) - min(p[2] for p in points) <= 0.012):
            return [patch]
        # Preserve depth for verification and transport.
        break
    return []


def schema(name, description, properties, required=()):
    return {"type": "function", "function": {
        "name": name, "description": description,
        "parameters": {"type": "object", "additionalProperties": False,
                       "properties": properties, "required": list(required)},
    }}


FRAME = {"type": "integer", "description": "Current observation number"}
OFFSET = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}


def tools(base, arms):
    from driver.program import plan_tools

    allowed = {"observe", "read_depth", "finish", "act"}
    offered = [s for s in base if s["function"]["name"] in allowed]
    if any(s["function"]["name"] == "act" for s in offered):
        offered.extend([
            schema("position", "Move just one arm relative to its pinch center or a visible region. "
                   "Use world offsets in meters. Preserve the grip. Stop on expiry.", {
                       "frame": FRAME, "arm": {"enum": list(arms), "type": "string"},
                       "region": {"type": "string", "description": "Optional live letter at measured depth"},
                       "offset": OFFSET, "max_actions": {"type": "integer", "minimum": 1, "maximum": 8}
                   }, ("frame", "arm", "offset", "max_actions")),
            schema("cancel", "Invalidate the current goals and references. Observe before resuming.", {}),
        ])
        if len(arms) in (1, 2) and any(s["function"]["name"] == "read_depth" for s in offered):
            offered.extend(plan_tools(arms))
    return offered


def prompt(task, arms, *, inspected=False):
    if len(arms) == 2:
        guidance = (
            "For tabletop objects use manipulate with explicit pick and place steps. "
            "Each hand picks a letter from its own wrist. Place on a birdview letter for a fixed target. "
            "To put an object ON ANOTHER MOVED OBJECT, use that object's original wrist letter as the "
            "last place region, never the marker. Finish the first pick and place before the next pick. "
            "For simultaneous moves give both picks before either place."
        )
    elif inspected:
        guidance = (
            "Initial inspection is complete. Use manipulate with a pick and a place on the current "
            "overhead sheet, or direct motion tools. Include the bracketing letters in between for "
            "a spatial selection. If similar objects exist, supply cue, alternative and contrast."
        )
    else:
        guidance = (
            "For pick and placement call inspect_scene first. Choose place for the final destination "
            "and pick for the source. Use top_label for a thin packet, top_rim for an open bowl, "
            "side for tall objects and top for other low items. Then use manipulate "
            "with one pick and one place from the latest overhead sheet. Include a visual cue, a "
            "different alternative source letter and contrasting feature when similar objects exist. "
            "Supply between as the two bracketing letters when applicable."
        )
    return (
        f"Task: {task}\n"
        f"{guidance}\n"
        "Direct the robot from visible evidence. Decide the order, arms and intended effects. "
        "Choose one tool per turn. Use live letters only. If blocked, inspect or change the strategy. "
        "Use position for a short displacement or act for one bounded world delta on every arm "
        "({} holds position). Gripper ratio 0 opens and 1 closes. +Z points up. "
        "Use small depth windows with inclusive endpoints. Finish if you cannot safely proceed. "
        f"Translation limits (m): {json.dumps({a: v.get('max_delta_pos_m') for a, v in arms.items()})}"
    )


@dataclass
class State:
    """Per-episode state. A fresh image invalidates every externally issued letter."""

    deadline: float
    frame: int = 0
    generation: int | None = None
    stop_at: int | None = None
    cancelled: bool = False
    history: list = field(default_factory=list)
    monitor: Monitor = field(default_factory=Monitor)
    manual: bool = False
    agent_led: bool = False
    atomic: bool = False
    measurements: dict = field(default_factory=dict)
    sensing_turns: int = 0
    sensing_actions: int = 0
    sensing_regions: set = field(default_factory=set)
    repeated_regions: int = 0
    measurement_generation: int | None = None
    source_window: tuple | None = None
    pending_source: tuple | None = None
    feasibility: dict = field(default_factory=dict)
    projection_hints: dict = field(default_factory=dict)
    menu: dict = field(default_factory=dict)
    contacts: dict = field(default_factory=dict)
    surveyed_edges: dict | None = None
    single_rule: dict | None = None
    blocked_plans: set[str] = field(default_factory=set)
    paired_retry: tuple | None = None
    postconditions: dict = field(default_factory=dict)
    proposals: set = field(default_factory=set)
    rejected_requests: list[str] = field(default_factory=list)
    failures: int = 0
    last_correction: str = ""
    tokens: int | None = None
    alternatives: dict = field(default_factory=dict)
    relations: dict = field(default_factory=dict)
    pick: str | None = None
    place: str | None = None
    small_receiver: str | None = None
    slope: str | None = None
    survey: tuple[int, dict] | None = None
    additional: list = field(default_factory=list)
    rejected_rims: set = field(default_factory=set)

    def can_resume(self, ctx):
        if self.paired_retry:
            return bool(self.manual and self.generation == ctx.grounding.generation
                        and self.paired_retry == (self.generation, ctx.paired_regions)
                        and self.blocked_plans and not ctx.holding_likely
                        and not self.monitor.blocked and not self.monitor.loads)
        return bool(self.manual and self.survey and self.generation == ctx.grounding.generation
                    and self.survey == (self.generation, ctx.visual_regions)
                    and ctx.measured_candidates and not ctx.holding_likely
                    and not self.monitor.blocked and not self.monitor.loads
                    and not (self.slope or self.small_receiver or self.alternatives))

    def refresh(self, ground):
        # Retain both cameras' candidate windows until motion invalidates the
        # snapshot. Re-reading a source would consume the lift-check budget.
        ground.cache_limit = 24
        if (self.generation != ground.generation or self.small_receiver
                or self.slope or self.alternatives):
            self.survey = None
        if self.generation != ground.generation:
            self.feasibility.clear()
            self.rejected_requests.clear()
            self.surveyed_edges = None
            self.additional.clear()
            self.rejected_rims.clear()
            self.blocked_plans.clear()
            self.paired_retry = None
        self.small_receiver = self.slope = None
        self.alternatives.clear()
        self.menu.clear()
        self.contacts.clear()
        self.single_rule = None
        self.relations.clear()
        self.frame += 1
        self.pending_source = None
        self.generation = ground.generation
        if self.stop_at is None:
            self.cancelled = False

    def begin(self, ctx, frame, allowance):
        if (type(frame) is not int or frame != self.frame or self.generation is None
                or self.generation != ctx.grounding.generation):
            raise Interrupted("Expired frame. Inspect again.")
        if type(allowance) is not int or allowance < 1 or allowance > (ctx.recovery.remaining or 0):
            raise Interrupted("Invalid action allowance")
        self.cancelled = False
        self.stop_at = ctx.actions + allowance

    def check(self, actions):
        if self.cancelled:
            raise Interrupted("Cancelled")
        if time.monotonic() >= self.deadline:
            raise Interrupted("Deadline reached")
        if self.stop_at is not None and actions >= self.stop_at:
            raise Interrupted("Goal expired")

    def cancel(self):
        self.single_rule = None
        self.survey = None
        self.paired_retry = None
        self.generation = self.stop_at = None
        self.cancelled = True


def observation(ctx, meta, images, render):
    """Label live camera regions without revealing task IDs or simulator geometry."""
    state = ctx.adaptive
    state.refresh(ctx.grounding)
    ctx.observed_arms = dict(meta["proprio"].get("arms") or {})
    ctx.visual_regions.clear()
    guard = state.monitor
    ctx.paired_regions, panels = coordinated.index_views(
        images, ctx.observed_arms, allow_empty_wrist=True,
        supports_only=bool(guard.loads and guard.blocked),
    )
    front = {"agentview": images["agentview"]} if "agentview" in images else {}
    if not panels and images.get("birdview") and len(ctx.observed_arms) == 1:
        index = visual_index(images["birdview"], limit=9 if ctx.requires_between else 15,
                             additional=state.additional)
        if index:
            ctx.visual_regions, sheet = index
            spatial = " ".join(f"{k} lies between {a} and {b}."
                               for k, (a, b) in between_candidates(ctx.visual_regions).items()
                               if ctx.requires_between)
            panels = [
                {"type": "text", "text": "Birdview candidates (letter, pixel) and crops. " + spatial},
                {"type": "image_url", "image_url": {"url": "data:image/png;base64," + sheet}},
            ]
    ctx.log({"type": "adaptive_view", "frame": state.frame, "step": meta["step"],
             "turn": ctx.turns, "regions": ctx.visual_regions.copy() or {
                 k: {"camera": v.camera, "box": v.box} for k, v in ctx.paired_regions.items()
             }})
    return render({**meta, "frame_id": state.frame}, front if panels else images) + panels + [
        {"type": "text", "text": f"Current frame {state.frame}. Actions left {ctx.recovery.remaining}."}
    ]


def history(messages):
    """Keep the latest labeled snapshot, without breaking tool-call/reply groups."""
    turns = [i for i, msg in enumerate(messages) if msg["role"] == "assistant"]
    start = turns[-3] if len(turns) >= 3 else 1
    snapshots = [i for i, msg in enumerate(messages) if msg["role"] == "user"
                 and isinstance(msg.get("content"), list)
                 and any(part.get("text", "").startswith("Current frame ") for part in msg["content"])]
    latest = snapshots[-1] if snapshots else 0
    current = [msg for i, msg in enumerate(messages) if i == 0 or i == latest or
               (i >= start and (msg["role"] != "user" or i > latest))]
    # A complete comparison already includes all verified front patches. Keep
    # the spatial overview and fine wrist text, without paying twice for crops.
    def panels():
        for index, message in enumerate(current):
            if message["role"] != "user" or not isinstance(message.get("content"), list):
                continue
            parts = message["content"]
            for pos, (label, image) in enumerate(zip(parts, parts[1:], strict=False)):
                if image.get("type") == "image_url":
                    yield index, pos, label.get("text", "")

    comparison = max(((i, p) for i, p, label in panels()
                      if label.startswith("All current letters.")), default=None)
    if comparison is None:
        return current
    for i, p, label in reversed(list(panels())):
        if (i, p) < comparison and label.startswith("Front crops by current letter."):
            parts = current[i]["content"]
            current[i] = {**current[i], "content": parts[:p] + parts[p+2:]}
    return [msg for msg in current if msg["role"] != "user" or msg.get("content")]


@dataclass(frozen=True)
class Position:
    arm: str
    offset: tuple[float, float, float]
    region: str | None
    max_actions: int
    fallback_camera: str | None = None
    second_camera: str | None = None
    direct_only: bool = False

    @classmethod
    def parse(cls, ctx, args):
        required = {"frame", "arm", "offset", "max_actions"}
        arm, region = args.get("arm"), args.get("region")
        delta, allowance = xyz(args.get("offset")), args.get("max_actions")
        fallback = args.get("fallback_camera")
        if "fallback_camera" in args and (
            not isinstance(fallback, str) or not fallback or fallback == "birdview"
            or not getattr(ctx.adaptive, "agent_led", False) or "read_depth" not in ctx.tool_names
            or fallback not in ctx.grounding.images or fallback.endswith("_depth")
        ):
            raise Interrupted("Select a current non-overhead RGB camera with depth.")
        second = args.get("second_camera")
        if "second_camera" in args and (
            not fallback or not isinstance(second, str) or not second or second in (fallback, "birdview")
            or "check_reachability" not in ctx.tool_names or second.endswith("_depth")
            or second not in ctx.grounding.images
        ):
            raise Interrupted("Choose a distinct second RGB view with a first fallback and IK support.")
        direct = args.get("direct_only", False)
        if ("direct_only" in args and
                (type(direct) is not bool or not getattr(ctx.adaptive, "agent_led", False))):
            raise Interrupted("direct_only requires a boolean agent choice")
        optional = {"region", "fallback_camera", "second_camera", "direct_only"}
        if (not required <= args.keys() <= required | optional
                or not isinstance(arm, str) or arm not in ctx.grounding.limits
                or not delta or any(type(x) is bool for x in delta)
                or type(allowance) is not int or not 1 <= allowance <= 8
                or ("region" in args and (not isinstance(region, str)
                    or region not in (ctx.paired_regions or ctx.visual_regions)
                    or "read_depth" not in ctx.tool_names))):
            raise Interrupted("Invalid position goal or unknown region")
        return cls(arm, tuple(delta), region, allowance, fallback, second, direct)

    async def target(self, ctx, sample, *, evidence=None):
        ground = ctx.grounding
        origin = ground.positions.get(self.arm)
        if self.region:
            if self.region in ctx.paired_regions:
                region = ctx.paired_regions[self.region]
                data = await sample(ctx, region.camera, region.patch(0.5))
            else:
                data = await sample(ctx, "birdview", ctx.visual_regions[self.region])
            origin = coordinated.measured_point(data, ground.step)
        if not origin:
            raise Interrupted("Missing current pose or depth")
        point = [a+b for a, b in zip(origin, self.offset, strict=True)]
        if evidence is not None and all(map(math.isfinite, point)):
            evidence["target_xyz_m"] = point
        floor = ground.heights.get(self.arm, {}).get("floor_z_world_m")
        if floor is None or not all(map(math.isfinite, point)) or point[2] < floor:
            raise Interrupted("Unknown floor or invalid target")
        return point


def check_step_ik(result, step, origin, endpoint):
    """A sampled IK solution is necessary here but cannot establish free space."""
    start = xyz(result.get("start_xyz"))
    solved = xyz(result.get("solved_xyz"))
    if (result.get("outcome") != "completed" or step is None or result.get("step") != step
            or not start or math.dist(origin, start) > .001):
        raise Interrupted("Missing or stale IK evidence. Check the pose and query budget.")
    if result.get("near_joint_limit") is not False:
        raise Interrupted("Joint margin insufficient or unknown.")
    angle = result.get("orientation_error_rad")
    if (result.get("reachable") is not True or "first_unconfirmed_xyz" not in result
            or result["first_unconfirmed_xyz"] is not None or not solved
            or math.dist(solved, endpoint) > .005 or type(angle) not in (int, float)
            or not 0 <= angle <= .035):
        raise Interrupted("Step unconfirmed at the current orientation.")


def reach_feedback(ctx, arm, target):
    ground = ctx.grounding
    current = xyz(ground.positions.get(arm))
    return {
        "target_xyz_m": target,
        "residual_xyz_m": [round(t-p, 6) for t, p in zip(target, current, strict=True)] if current else None,
        "within_tolerance": math.dist(target, current) < .004 if current else None,
        "contact_parts": ground.contacts, "actions_left": ctx.recovery.remaining,
        "depth_left": ctx.recovery.depth_left,
    }


async def position(ctx, args, act, sample, *, guard=None, evidence=None):
    planned = guard is not None
    guard = guard or ctx.adaptive
    goal = Position.parse(ctx, args)
    guard.begin(ctx, args["frame"], goal.max_actions)
    ground = ctx.grounding
    arm = goal.arm
    target = await goal.target(ctx, sample, evidence=evidence)
    bounds = xyz(ground.limits[arm].get("max_delta_pos_m"))
    if not bounds or min(bounds) <= 0:
        raise Interrupted("Missing arm limits")
    previous = []
    first_grip = ground.grip.get(arm)
    origin = ground.positions.get(arm)
    started_loaded = getattr(ctx, "holding_likely", True)
    pinch = ground.pinch if goal.second_camera and ground.moving_pinch else None

    # Reuse only the projection guess, validating the reported camera pose on every new query.
    calibration = {}
    margin = 0.046 if first_grip is None or first_grip > 0.15 else 0.018

    async def clearance(start, end):
        if goal.fallback_camera or not calibration:
            seen = await planning.survey(ctx, sample, start, end, radius=0.012,
                                         plane=ground.heights[arm]["floor_z_world_m"],
                                         hints=getattr(guard, "projection_hints", None)
                                         if goal.fallback_camera else None)
            if seen.reason != "occluded path" or not (planned or goal.fallback_camera):
                return seen
        if goal.fallback_camera:
            for name in (goal.fallback_camera, goal.second_camera):
                # A second view cannot override measured obstruction or stale depth.
                hints = getattr(guard, "projection_hints", {}) if name == "agentview" else {}
                alt = await planning.alternate_view(ctx, sample, start, end, radius=.012, margin=margin,
                                                    calibration=hints, name=name)
                ctx.log({"type": "alternate_view", "camera": name, "turn": ctx.turns,
                         "step": ground.step, "reason": alt.reason, "windows": alt.windows, "peak": alt.peak})
                if (not goal.second_camera or name == goal.second_camera
                        or alt.reason not in ("alternate view occluded by robot", "outside alternate view")):
                    return alt
        alt = await planning.alternate_view(ctx, sample, start, end, radius=0.012,
                                            margin=margin, calibration=calibration)
        ctx.log({"type": "alternate_view", "camera": "agentview", "turn": ctx.turns,
                 "reason": alt.reason, "windows": alt.windows, "peak": alt.peak})
        wrist = f"{arm}_eye_in_hand"
        if alt.reason == "alternate view occluded by robot" and wrist in ground.images:
            # The wrist moves with the arm. Never reuse its extrinsics after an action.
            alt = await planning.alternate_view(ctx, sample, start, end, radius=0.012,
                                                margin=margin, calibration={}, name=wrist)
            ctx.log({"type": "alternate_view", "camera": wrist, "turn": ctx.turns,
                     "reason": alt.reason, "windows": alt.windows, "peak": alt.peak})
        return alt

    if planned:
        start = ground.positions[arm]
        minimum = max(math.ceil((abs(x-y)-0.004)/b) for x,y,b in zip(start,target,bounds,strict=True))
        if minimum > goal.max_actions:
            raise Interrupted(f"Need at least {minimum} actions. Extend allowance or choose a nearer pose.")
    for i in range(goal.max_actions + 1):
        current = ground.positions.get(arm)
        if not current:
            raise Interrupted("Missing current pose")
        if goal.region and i:
            observed = await goal.target(ctx, sample)
            if math.dist(observed, target) > 0.012:
                raise Interrupted("Support moved. Inspect the new pose.")
        grip = ground.grip.get(arm)
        if first_grip is not None and (grip is None or abs(first_grip - grip) > 0.10):
            if started_loaded or i != 1:
                raise Interrupted("Grip changed during motion. Stop and check contact and load.")
            raise grip_interruption(ctx, origin, current, target, first_grip, grip)
        if math.dist(target, current) < 0.004:
            return "reached", False
        if previous and math.dist(previous[-1], current) < 0.0005:
            raise Interrupted("Motion stalled")
        if i == goal.max_actions:
            residual = [round(t-p, 5) for t, p in zip(target, current, strict=True)]
            raise Interrupted(f"Goal expired. Remaining world XYZ offsets (m) {residual}")
        guard.check(ctx.actions)
        delta, report = await planning.steer(ground, arm, target, goal.max_actions-i, clearance,
                                             previous, carrying=grip is None or grip > 0.15,
                                             direct_first=planned or bool(goal.fallback_camera),
                                             direct_only=goal.direct_only)
        if hasattr(ctx, "log"):
            ctx.log({"type": "path_choice", "arm": arm, "step": ground.step, **report})
        if not delta:
            if evidence is not None:
                evidence["rejected"] = report["rejected"]
                evidence["uncertain_roi"] = report.get("uncertain_roi", {})
                if "blocked_steps" in report:
                    evidence["blocked_steps"] = report["blocked_steps"]
            reason = f"No clear route. {report['rejected']}"
            if getattr(guard, "agent_led", False):
                residual = [round(t-p, 5) for t, p in zip(target, current, strict=True)]
                depth = getattr(getattr(ctx, "recovery", None), "depth_left", None)
                reason += f" Depth left {depth}. Remaining XYZ m {residual}."
                if report.get("uncertain_roi"):
                    reason += f" Unverified pixels [camera,x0,y0,x1,y1] {report['uncertain_roi']}."
                if grip is None or grip > .15:
                    reason += " Load clearance unknown. Preserve grip away from verified support."
            if i == 1 and not started_loaded and first_grip is not None and first_grip <= .15:
                raise _reach_stop(ctx, origin, current, target, grip, reason)
            raise Interrupted(reason)
        if goal.second_camera:
            endpoint = [p+d for p, d in zip(current, delta, strict=True)]
            step = ground.step
            probe = json_text(await ctx.session.call_tool(
                "check_reachability", {"arm": arm, "target_xyz": endpoint}))
            if evidence is not None:
                evidence["ik_left"] = probe.get("queries_left")
            if ground.step != step:
                raise Interrupted("Pose changed during IK check.")
            check_step_ik(probe, step, current, endpoint)
        commands = {a: {} for a in ground.limits}
        commands[arm] = {"delta_pos": delta}
        previous.append(tuple(current))
        guard.check(ctx.actions)
        feedback, done = await act(ctx, {"arms": commands}, phase="position")
        if done:
            return "episode ended", True
        if feedback["outcome"] == "rejected":
            raise Interrupted("Motion rejected")
        if goal.second_camera:
            if pinch:
                if not ground.moving_pinch or not pinch.consistent(ground.pinch):
                    raise Interrupted("Finger contact changed or uncertain. Check the load before moving.")
                if evidence is not None:
                    evidence["co_moving_finger_steps"] = i + 1
            elif ground.contacts is None or ground.contacts:
                raise Interrupted("Contact detected or contact feedback missing. Reassess before continuing.")
    raise Interrupted("Goal expired")


async def transit(ctx, pairs, waypoints, dependent, sample):
    """Survey the exposed path from the wrist's local pickup area to each support."""
    ground = ctx.grounding
    heights = {}
    for arm in pairs:
        floor = ground.heights[arm]["floor_z_world_m"]
        if dependent:
            pick = waypoints.picks[arm]
            start, end = pick.point, waypoints.marker
            nominal = max(pick.point[2]+0.05, end[2]+pick.point[2]-floor+0.039)
        else:
            start, end = waypoints["descend"][arm], waypoints["lower"][arm]
            nominal = waypoints["transport"][arm][2]
        # The wrist camera covers the immediate pickup. Beyond it use the
        # scene camera, leaving measurements for two wrist checks per grasp.
        distance = math.dist(start[:2], end[:2])
        frac = min(1.0, 0.11/max(distance, 1e-6))
        edge = [p + frac*(q-p) for p, q in zip(start, end, strict=True)]
        wrist = await planning.wrist_survey(ctx, sample, pairs[arm][0].camera, start, edge, floor)
        if wrist.peak is None:
            raise Interrupted(f"Cannot verify approach for {arm}. {wrist.reason}")
        path = await planning.survey(ctx, sample, edge, end, radius=0.012, plane=floor,
                                     reserve=2*len(pairs)+(3 if dependent else 0))
        if path.peak is not None:
            path = planning.Survey(max(path.peak, wrist.peak), path.windows+wrist.windows)
        z, result = planning.height(ground, start, end, nominal, path.peak, start[2]-floor,
                                    ctx.recovery.remaining, 0.04)
        ctx.log({"type": "path_choice", "arm": arm, "turn": ctx.turns, "peak": path.peak,
                 "windows": path.windows, "reason": path.reason, **result})
        if z is None:
            raise Interrupted(f"Cannot verify path for {arm}. {path.reason or result['rejected']}")
        if result["selected"] != "nominal":
            heights[arm] = z
    return heights


def support_estimates(ctx, pairs, waypoints):
    """Approximate available footprint from the calibrated support and wrist extents."""
    import base64
    import io

    from PIL import Image

    ground = ctx.grounding

    def span(region, height):
        pose = planning.camera(ground, region.camera)
        if not pose or not ground.images.get(region.camera):
            return None
        with Image.open(io.BytesIO(base64.b64decode(ground.images[region.camera]))) as im:
            scale = 2*(pose["pos"][2]-height)*math.tan(math.radians(pose["fovy_deg"])*0.5)/im.height
        return min(region.box[2:])*scale

    observations = {}
    for arm, (source, support) in pairs.items():
        floor = ground.heights[arm]["floor_z_world_m"]
        pick = waypoints["descend"][arm]
        goal = waypoints["lower"][arm]
        height = (pick[2]-floor)/0.55
        target = [*goal[:2], goal[2]-height*0.55-0.009]
        load_width, area = span(source, floor+height), span(support, target[2])
        tolerance = (area-load_width)*0.5 if area and load_width else None
        observations[arm] = (target, height, [tolerance, tolerance])
    return observations


async def check_tops(ctx, group, pairs, views, sample, proposals):
    """Allocate a whole observation to every unsettled hand before spending a read."""
    ground = ctx.grounding
    monitor = ctx.adaptive.monitor
    pending = {}
    for arm in group:
        prior = monitor.latest.get((arm, "persistence"))
        if prior and prior.state == "confirmed":
            continue
        hand = ground.positions.get(arm)
        prev = proposals.get(arm)
        # Reuse only the search window for a stationary wrist. Recheck color and depth.
        reuse = (prev and hand and prev[0] == ground.generation-1
                 and math.dist(hand, prev[1]) <= 0.006)
        pending[arm] = prev[2] if reuse else None
    left = ctx.recovery.depth_left or 0
    required = sum(1 if patch else 2 for patch in pending.values())
    if left < required:
        return
    # When only two frames fit, let a newly opened load fall for one tick first.
    if left < required + 2*len(pending) and any(
        (release := monitor.latest.get((arm, "release"))) and release.stamp == ground.generation
        for arm in pending
    ):
        return
    for arm, center in pending.items():
        point = await _check_top(ctx, arm, pairs[arm][0], views[arm], sample, proposals, center)
        monitor.settled(ctx, arm, point, *views[arm])


async def _check_top(ctx, arm, source, expectation, sample, proposals, center):
    ground = ctx.grounding
    hand = ground.positions.get(arm)
    patch = coordinated.wrist_patch(ground.images.get(source.camera), source)
    if not hand or not patch:
        return None
    target, height, _ = expectation
    if not center:
        await sample(ctx, source.camera, patch.patch())
        # Look under the actual pinch, even when the object is off-center on a large pad.
        center = planning.projected(ground, source.camera, [*hand[:2], target[2]+height], 5)
    if center and (ctx.recovery.depth_left or 0) > 0:
        proposals[arm] = (ground.generation, tuple(hand), center)
        hit = await sample(ctx, source.camera, center)
        point = coordinated.measured_point(hit, ground.step)
        if point and math.dist(point[:2], hand[:2]) <= 0.015:
            z = [p["xyz"][2] for p in hit["points"] if isinstance(p, dict) and xyz(p.get("xyz"))]
            if z and max(z)-min(z) <= 0.003:
                return point
    return None
