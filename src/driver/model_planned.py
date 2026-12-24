"""Model-selected execution contracts. No automatic transitions."""

import base64
import io
import json
import math
import re
from dataclasses import dataclass
from enum import Enum

from PIL import Image, ImageStat

from driver import adaptive, coordinated, planning
from driver.effects import wrist_motion_match
from driver.grounding import between_candidates, visual_index, xyz

HYBRID = "sol-luna"


def route(model, ctx, events):
    """Bound expensive calls independently of task, scene and simulator."""
    if model != HYBRID:
        return model, "fixed"
    if state := getattr(ctx, "adaptive", None):
        # Bind only against the current visual survey. A blocked load is a
        # recovery decision even if the preceding command succeeded.
        recovery = state.monitor.blocked or state.last_correction or state.blocked_plans
        used = sum(e.get("route") == "recovery" for e in events)
        if recovery and used < 2:
            return "gpt-6.1-sol", "recovery"
        if not recovery and not state.manual and (
            state.menu or getattr(state, "contacts", None) or ctx.measured_candidates
        ):
            if sum(e.get("route") == "selection" for e in events) < 2:
                return "gpt-6.1-sol", "selection"
        return "gpt-6-luna", "control"
    if ctx.turns < 2 and not ctx.actions and not ctx.points and not getattr(ctx, "paired_points", None):
        return "gpt-6.1-sol", "selection"
    if ctx.turns >= 4 and not any(e.get("route") == "recovery" for e in events):
        if getattr(ctx, "empty_hands", None) or getattr(ctx, "repeat_count", 0) >= 4:
            return "gpt-6.1-sol", "recovery"
        last = max(
            (e["turn"] for e in events if e["type"] == "act_result" and e.get("outcome") != "rejected"),
            default=0,
        )
        if ctx.turns - last >= 4:
            return "gpt-6.1-sol", "recovery"
    return "gpt-6-luna", "control"


class Mode(str, Enum):
    REACHING = "reaching"
    OPERATING = "operating"
    RETURNING = "returning"  # Reserved. Never offered.


def prompt(instruction, arms):
    return (
        f"Task: {instruction}\nChoose one decision per turn. Repeat or switch modes freely. "
        "World XYZ metres. +Z raises the hand, -Z lowers. In overhead view +X down, +Y right. "
        "When overhead letters appear, measure relevant letters together before moving, ordered by "
        "intended use. Check the between relations. Keep each label's purpose in your expected effect. "
        "Use measured geometry, not estimated pixels. The depth API takes RGB camera names and "
        "inclusive windows up to 32x32 in the native grid. You can request up to four different "
        "read_depth windows together in one turn without motion. Initial anchors are static world "
        "references, not tracking. "
        "For free travel choose reaching: absolute target XYZ (or relative offset), up to 8 actions. "
        "Choose an elevated approach with clearance for fingers or payload. Open and settle empty "
        "jaws before a free approach. Leave roughly 0.12-0.15m above contact for lateral approach. "
        "For precision or contact choose operating: one bounded world delta_pos, or toward_xyz for "
        "one feedback-corrected step up to 0.035m per axis toward an absolute point. Repeat toward_xyz "
        "until aligned. Specify each arm, {} holds. "
        "Gripper 0 open, 1 close. Jaw travel can take several commands. Preserve closure under load. "
        "A central grasp wider than the jaws can miss. For a hollow form, choose a single wall "
        "aligned with the closing axis. wall_plus_y and wall_minus_y are candidate pinch XYZ points "
        "at the nominal Y closing axis. The measured surface inside a hollow is not a wall. "
        "A stalled high grip ratio below 0.97 can indicate a thin pinch. Test with a small lift. "
        "When handling a load, clear obstacles vertically before moving sideways. Allow for grasp "
        "offset when positioning an object. Check support before releasing. Do not press through "
        "support when within 0.01m. Allow settling after release. "
        "Use the latest observation step. Predict an observable effect, compare fresh images and "
        "proprioception against it, then revise. Execution alone never proves success. "
        "Finish stops unverified. Check identity and placement against fresh sensor evidence. Arm limits: "
        + json.dumps(arms)
    )


def tools(base, arms):
    offered = [t for t in base if t["function"]["name"] in {"observe", "read_depth", "finish"}]

    def vector(n):
        return {"type": "array", "items": {"type": "number"}, "minItems": n, "maxItems": n}

    def obj(fields, required=None):
        return {
            "type": "object",
            "properties": fields,
            "additionalProperties": False,
            "required": list(fields) if required is None else required,
        }

    if any(t["function"]["name"] == "read_depth" for t in offered):
        offered.append(
            adaptive.schema(
                "revise",
                "Clear selections before motion and choose again.",
                {"step": {"type": "integer"}},
                ["step"],
            )
        )
        offered.append(
            {
                "type": "function",
                "function": {
                    "name": "measure",
                    "description": "Measure selected overhead letters together, without motion.",
                    "parameters": obj(
                        {
                            "step": {"type": "integer"},
                            "labels": {
                                "type": "array",
                                "items": {"type": "string"},
                                "minItems": 1,
                                "maxItems": 4,
                            },
                        }
                    ),
                },
            }
        )
    command = obj(
        {
            "toward_xyz": vector(3),
            "delta_pos": vector(3),
            "delta_quat": vector(4),
            "gripper": {"type": "number", "minimum": 0, "maximum": 1},
        },
        [],
    )
    common = {"step": {"type": "integer"}, "expected": {"type": "string", "minLength": 1}}
    for mode, description, fields in (
        (
            Mode.REACHING,
            "Plan translation from current EE, preserving grip.",
            {
                "arm": {"type": "string", "enum": list(arms)},
                "offset": vector(3),
                "target": vector(3),
                "max_actions": {"type": "integer", "minimum": 1, "maximum": 8},
            },
        ),
        (
            Mode.OPERATING,
            "Apply one synchronized interaction and inspect feedback.",
            {"arms": obj(dict.fromkeys(arms, command))},
        ),
    ):
        required = [key for key in common | fields if key not in ("target", "offset")]
        offered.append(
            {
                "type": "function",
                "function": {
                    "name": mode.value,
                    "description": description,
                    "parameters": obj(common | fields, required),
                },
            }
        )
    return offered


def sources(regions, overhead=None, survey=None):
    """Describe possible bracketing relations using current RGB and depth."""
    relations = between_candidates(regions)
    tones = {}
    if overhead:
        with Image.open(io.BytesIO(base64.b64decode(overhead))) as image:
            for k, r in regions.items():
                x, y = (r["x0"] + r["x1"]) // 2, (r["y0"] + r["y1"]) // 2
                rgb = ImageStat.Stat(image.crop((x - 4, y - 4, x + 4, y + 4)).convert("RGB")).median
                tones[k] = (
                    "warm"
                    if rgb[0] - rgb[2] > 35
                    else "light"
                    if min(rgb) > 190
                    else "dark"
                    if max(rgb) < 100
                    else "gray"
                )

    def label(k):
        attrs = [tones[k]] if k in tones else []
        if survey:
            attrs.append(shape(survey.get(k, {})))
        return k + (" (" + " ".join(attrs) + ")" if attrs else "")

    pairs = {
        f"{label(k)} between {label(a)} and {label(b)}": k
        for k, (a, b) in relations.items()
        if not survey or "surface" in survey.get(k, {})
    }
    if survey and pairs:
        return pairs
    return pairs | {tag: tag for tag in regions}


def shape(ref):
    if "surface" not in ref:
        return "unmeasured"
    if "diameter" in ref:
        return f"hollow {round(1000 * ref['diameter'])}mm"
    if 0 <= ref["peak_z"] - ref["surface"][2] < 0.018:
        return "low profile"
    return "raised"


def shared_landmark(instruction):
    """Bind only an exact repeated noun phrase in a simple two-landmark instruction."""
    text = " ".join(re.findall(r"[a-z0-9]+", instruction.casefold()))
    match = re.search(
        r"\bbetween (.+?) and (.+?) and (?:place|put|move|set) it (?:on|in|onto|into) (.+)$", text
    )
    if not match:
        return False
    a, b, goal = (part.removeprefix("the ") for part in match.groups())
    return goal in (a, b) and a != b


def compatible(ctx, destination, feature):
    pairs = between_candidates(ctx.visual_regions)
    choices = sources(ctx.visual_regions, ctx.grounding.images.get("birdview"), ctx.relation_depth)
    return {
        name: tag
        for name, tag in choices.items()
        if destination in pairs.get(tag, ())
        and feature in ctx.relation_depth.get(tag, {})
        and all("surface" in ctx.relation_depth.get(k, {}) for k in pairs[tag])
    }


def fits_center(ref, travel, ratio):
    """Estimate full jaw opening from concurrent travel and normalized closure."""
    if "diameter" not in ref or not travel or ratio is None or not 0 <= ratio < 0.9:
        return True
    return ref["diameter"] <= travel / (1 - ratio)


def contact_choices(ctx, destination):
    choices = {}
    for feature in ("wall_plus_y", "wall_minus_y", "surface"):
        for name, tag in compatible(ctx, destination, feature).items():
            if feature == "surface" and not fits_center(
                ctx.relation_depth[tag], ctx.jaw_travel, ctx.current_gripper_ratio
            ):
                continue
            choices[f"{name} / {feature}"] = (tag, feature)
    return choices


def measured_reference(ground, data):
    ref = measure(data)
    if "surface" in ref and len(ground.heights) == 1:
        floor = next(iter(ground.heights.values())).get("floor_z_world_m")
        if floor is not None:
            height = ref["surface"][2] - floor
            if height < -0.005:
                return {"error": "Surface below calibrated work plane", "below_floor": True}
            ref["height_mm"] = round(height * 1000)
    return ref


def selection_fields(ctx):
    """Only offer supports participating in an actionable measured relation."""
    supports = {}
    for tag, ref in ctx.relation_depth.items():
        if "surface" not in ref:
            continue
        candidates = contact_choices(ctx, tag)
        if not candidates:
            continue
        source_tags = sorted({k for k, _ in candidates.values()})
        linked = ", ".join(f"{k} {shape(ctx.relation_depth[k])}" for k in source_tags)
        height = f", {ref['height_mm']}mm above plane" if "height_mm" in ref else ""
        supports[tag] = f"{shape(ref)}{height}. Possible sources: {linked}"
    return dict(
        sorted(
            supports.items(),
            key=lambda item: (
                shape(ctx.relation_depth[item[0]]) != "low profile",
                ctx.relation_depth[item[0]].get("height_mm", 0),
            ),
        )
    )


def face_patch(frame, region):
    """Center a wrist sample on the contiguous tone crossing the region midpoint."""
    patch = region.patch()
    x, y, w, h = region.box
    u, v = x + (w - 1) // 2, y + (h - 1) // 2
    color = ImageStat.Stat(frame.crop((u - 2, v - 2, u + 3, v + 3))).median

    def extent(dx, dy):
        n = 0
        while x <= u + n * dx < x + w and y <= v + n * dy < y + h:
            if math.dist(frame.getpixel((u + n * dx, v + n * dy)), color) > 40:
                break
            n += 1
        return n

    left, right, up, down = (extent(*d) for d in ((-1, 0), (1, 0), (0, -1), (0, 1)))
    if min(left, right, up, down) <= region.radius or left + right - 1 < w / 2 or up + down - 1 < h / 2:
        return patch
    u = round(u + (right - left) / 2)
    v = round(v + (down - up) / 2)
    r = region.radius
    return dict(x0=u - r, y0=v - r, x1=u + r, y1=v + r)


async def survey_views(ctx, read):
    """Sample visible color patches once. No identity, pairing or movement inference."""
    ground = ctx.grounding
    if ctx.actions or ctx.wrist_references is not None or len(ground.limits) < 2:
        return
    ctx.wrist_references = []
    step = ground.step
    cameras = [*(f"{arm}_eye_in_hand" for arm in ground.limits), "birdview"]
    for camera in cameras:
        if not ground.images.get(camera):
            continue
        with Image.open(io.BytesIO(base64.b64decode(ground.images[camera]))) as im:
            frame = im.convert("RGB")
        for region in coordinated.regions(camera, frame)[:2]:
            if (ctx.recovery.depth_left or 0) <= 6:
                break
            patch = region.patch() if camera == "birdview" else face_patch(frame, region)
            data = await read(ctx, camera, patch)
            if ground.step != step:
                ctx.wrist_references.clear()
                return
            if (
                not data
                or data.get("step") != step
                or data.get("camera") != camera
                or data.get("outcome") != "completed"
                or data.get("center_on_robot")
                or data.get("closest_on_robot")
                or not (point := xyz(data.get("center_3d")))
            ):
                continue
            crop = frame.crop((patch["x0"], patch["y0"], patch["x1"] + 1, patch["y1"] + 1))
            ctx.wrist_references.append([camera, ImageStat.Stat(crop).median, [round(v, 4) for v in point]])
    ctx.log({"type": "view_survey", "step": step, "references": ctx.wrist_references.copy()})


async def survey_relations(ctx, instruction, read):
    if (
        ctx.actions
        or ctx.points
        or ctx.relation_depth
        or not ctx.visual_regions
        or "between" not in instruction.casefold().split()
        or (ctx.recovery.depth_left or 0) < len(ctx.visual_regions) + 6
    ):
        return
    partial = {}
    for tag, region in ctx.visual_regions.items():
        data = await read(ctx, "birdview", region)
        if data.get("closest_on_robot") and not data.get("center_on_robot"):
            partial[tag] = region
        ctx.relation_depth[tag] = measured_reference(ctx.grounding, data)
    # A robot at the edge invalidates a wide window even when the center is visible.
    # Retry only the affected endpoint and preserve the remaining motion checks.
    for tag, region in partial.items():
        if (ctx.recovery.depth_left or 0) <= 6:
            break
        x, y = ((region[k + "0"] + region[k + "1"]) // 2 for k in "xy")
        if min(x - region["x0"], y - region["y0"]) <= 2:
            continue
        patch = dict(x0=x - 2, x1=x + 2, y0=y - 2, y1=y + 2)
        data = await read(ctx, "birdview", patch)
        if "surface" in (ref := measured_reference(ctx.grounding, data)):
            ctx.relation_depth[tag] = ref
    ctx.bind_landmark = shared_landmark(instruction) and bool(between_candidates(ctx.visual_regions))
    ctx.log({"type": "relation_survey", "step": ctx.grounding.step, "references": ctx.relation_depth})


@dataclass
class MotionEvidence:
    """Compare a requested translation with synchronized sensor changes, never task labels."""

    point: str = ""
    travel: tuple = ()
    last_target: tuple = ()
    gain_mm: int = 0
    remaining_mm: int = 0
    blocked: bool = False
    lift_match: bool = False
    lift_closure: float | None = None
    closed: bool = False
    settled_holds: int = 0

    def effective_jaw(self, request):
        if request in ("open", "closed"):
            return request
        return "closed" if self.closed else "open"

    def idle(self, name, jaw):
        return (
            name == "hold"
            and self.settled_holds >= 1
            and self.effective_jaw(jaw) == ("closed" if self.closed else "open")
        )

    def update(self, name, target, start, end, jaw, grip, wrist):
        self.point = name
        self.last_target = tuple(target or ())
        self.travel = tuple(y - x for x, y in zip(start, end, strict=True))
        self.gain_mm = self.remaining_mm = 0
        self.blocked = False
        if target:
            distance = math.dist(start, target)
            remaining = math.dist(end, target)
            self.remaining_mm = round(1000 * remaining)
            self.gain_mm = round(1000 * (distance - remaining))
            self.blocked = distance >= 0.012 and self.gain_mm < 0.25 * min(35, 1000 * distance)
        if jaw in ("closed", "open"):
            self.closed = jaw == "closed"
        old, new = grip
        # Closing through contact may require more than one command. Detect an
        # idle hold only after both the wrist and jaw have actually settled.
        steady = (
            old is not None
            and new is not None
            and abs(old - new) < 0.01
            and math.hypot(*self.travel) < 0.003
            and name == "hold"
        )
        self.settled_holds = self.settled_holds + 1 if steady else 0
        if (
            not self.closed
            or new is None
            or not 0.1 < new < 0.97
            or (self.lift_closure is not None and abs(new - self.lift_closure) > 0.08)
        ):
            self.lift_match = False
            self.lift_closure = None
        elif (
            not self.lift_match
            and old is not None
            and abs(new - old) <= 0.08
            and self.travel[2] >= 0.02
            and math.hypot(*self.travel[:2]) <= 0.015
            and wrist_motion_match(*wrist)
        ):
            self.lift_match = True
            self.lift_closure = new
        return {
            "progress_mm": self.gain_mm,
            "remaining_mm": self.remaining_mm,
            "possible_contact": self.blocked,
            "wrist_lift_seen": self.lift_match,
        }

    def check(self, pos, target, reason):
        if reason is not None:
            if not isinstance(reason, str) or not reason.strip():
                raise adaptive.Interrupted("Give an observable reason for correction.")
            return
        if not self.travel or not target:
            return
        proposed = [y - x for x, y in zip(pos, target, strict=True)]
        if self.blocked:
            if math.dist(target, self.last_target) < 0.005:
                raise adaptive.Interrupted("Possible contact. Inspect or change target before retry.")
            return
        if self.gain_mm < 8 or math.dist(pos, target) < 0.010:
            return
        dot = sum(a * b for a, b in zip(self.travel, proposed, strict=True))
        reversing = dot < -0.75 * math.hypot(*self.travel) * math.hypot(*proposed)
        if reversing and (self.remaining_mm > 5 or (self.closed and self.travel[2] > 0.01)):
            raise adaptive.Interrupted(
                f"Reversal would undo progress on {self.point}. Keep the goal or give correction_reason."
            )


def check_carry(ctx, arm, cmd):
    """Screen both modes for low lateral travel and known obstacles under a closed grip."""
    if not ctx.points or not (ctx.motion.closed or cmd.get("gripper") == 1):
        return
    delta = cmd.get("delta_pos") or [0, 0, 0]
    if math.hypot(*delta[:2]) < 0.004:
        return
    pos = ctx.grounding.positions[arm]
    bottom = min(pos[2], pos[2] + delta[2])
    if (
        math.dist(pos[:2], ctx.points["near_support"][:2]) < 0.012
        and math.dist([pos[i] + delta[i] for i in range(2)], ctx.points["near_support"][:2]) < 0.012
    ):
        return
    # A rising correction back to the measured grasp axis is local alignment,
    # not a lateral carry. Both endpoints must stay inside the contact region.
    source_axis = ctx.points["clear_source"][:2]
    start_error = math.dist(pos[:2], source_axis)
    end_error = math.dist([pos[i] + delta[i] for i in range(2)], source_axis)
    if end_error < start_error <= 0.012 and delta[2] >= 2 * math.hypot(*delta[:2]):
        return
    if bottom < ctx.points["clear_source"][2] - 0.012:
        raise adaptive.Interrupted("Low lateral carry. Lift vertically to clearance first.")
    floor = ctx.grounding.heights.get(arm, {}).get("floor_z_world_m")
    if floor is None or not ctx.landmarks:
        return
    source = next(iter(ctx.landmarks.values()))
    center = source.get("center_xy", source["surface"][:2])
    start = [pos[i] + center[i] - ctx.points["contact"][i] for i in range(2)]
    payload_z = bottom - max(0, ctx.points["contact"][2] - floor)
    for ref in ctx.relation_depth.values():
        if ref is source or "surface" not in ref or ref["peak_z"] + 0.012 < payload_z:
            continue
        xy = ref.get("center_xy", ref["surface"][:2])
        t = sum((xy[i] - start[i]) * delta[i] for i in range(2)) / math.hypot(*delta[:2]) ** 2
        nearest = [start[i] + min(1, max(0, t)) * delta[i] for i in range(2)]
        radius = (source.get("diameter", 0.04) + ref.get("diameter", 0.04)) / 2
        if math.dist(nearest, xy) <= radius + 0.01:
            raise adaptive.Interrupted("Measured obstacle under carry path. Lift or choose a detour.")


def feedback(points, pos, grip, memory):
    """Rank physically compatible choices without executing a transition."""
    if grip is None:
        return "Jaw state unknown. Inspect before contact."
    last = memory[-1] if memory else None
    if last and last[1] in points and last[3] is not None and last[3] > 5:
        _, name, _, error = last
        if len(memory) >= 3 and all(
            m[1] == name and m[3] is not None and abs(m[3] - error) <= 2 for m in memory[-3:]
        ):
            return f"Stalled at {name}. Do not repeat. Inspect, correct via custom or stop."
        tol = 12 if name in ("near_support", "clear_destination") else 5
        if error > tol:
            return f"Unfinished: {name} still {error}mm away. Repeat this point if safe, keeping grip."
    if last and last[1] == "hold" and last[2] == "open":
        if math.dist(pos, points["near_support"]) < 0.015:
            return "Inspect release and allow settling with hold open."
    if grip < 0.15:
        if math.dist(pos, points["contact"]) <= 0.005:
            return "Pinch aligned. For grasp use operating hold closed."
        if math.dist(pos[:2], points["contact"][:2]) <= 0.005:
            return "Aligned above pinch. For grasp use operating contact open until aligned in Z."
        return "Open jaws. For free approach use reaching above_contact."
    if not last:
        return "Jaws partially closed. For empty approach first use operating hold open."
    if last[2] == "closed":
        if len(memory) < 2 or memory[-2][2] != "closed":
            return "Closure unconfirmed. Check with another stationary operating hold closed."
        if grip >= 0.98:
            return "Nearly fully closed. Inspect for a miss before transport."
        if math.dist(pos, points["near_support"]) <= 0.012:
            return "At support. If payload aligned, release with operating hold open."
        if math.dist(pos[:2], points["clear_destination"][:2]) <= 0.012:
            return "Over support. For placement use operating near_support closed."
        if pos[2] < points["clear_source"][2] - 0.005:
            return "Check for lift. For vertical clearance use operating clear_source closed."
        return "At clearance. For transport use operating clear_destination closed."
    return "Check jaw state before moving."


def waypoints(first, second, feature):
    """Express the same tool offset in both measured frames. No ordering or motion."""
    if feature not in first or "surface" not in second:
        return {}
    x, y, z = first[feature]
    cx, cy = first.get("center_xy", first["surface"][:2])
    u, v, w = second["surface"]
    tx, ty = round(u + x - cx, 4), round(v + y - cy, 4)
    high = max(z, w) + 0.10
    # The destination's center may be deep inside its rim. Account for the
    # payload below the pinch, 12 mm carry tolerance and 12 mm obstacle margin.
    if "height_mm" in first and "peak_z" in second:
        load = max(0.0, z - first["surface"][2] + first["height_mm"] / 1000)
        high = max(high, second["peak_z"] + load + 0.025)
    high = round(high, 4)
    return {
        "contact": [x, y, z],
        "above_contact": [x, y, round(z + 0.13, 4)],
        "clear_source": [x, y, high],
        "clear_destination": [tx, ty, high],
        "near_support": [tx, ty, round(w + 0.04, 4)],
    }


def depth_issue(ground, camera, region):
    """Reject malformed hand-selected probes before spending an MCP round trip."""
    if not isinstance(camera, str) or not ground.images.get(camera) or camera.endswith("_depth"):
        return "Choose a current RGB camera."
    if (
        not isinstance(region, dict)
        or region.keys() != {"x0", "x1", "y0", "y1"}
        or any(type(v) is not int for v in region.values())
    ):
        return "Provide integer x0, y0, x1, y1."
    with Image.open(io.BytesIO(base64.b64decode(ground.images[camera]))) as im:
        width, height = im.size
    if not (0 <= region["x0"] <= region["x1"] < width and 0 <= region["y0"] <= region["y1"] < height):
        return f"Use ordered corners within {width}x{height}."
    if (region["x1"] - region["x0"] + 1) * (region["y1"] - region["y0"] + 1) > 1024:
        return "Area exceeds 1024 pixels. Use a smaller inclusive window, e.g. 24 by 24."
    return None


async def read_regions(ctx, requests, sample):
    """Preflight the whole read-only decision. Deliver one consistent snapshot or no measurements."""
    ground = ctx.grounding
    step = ground.step
    if step is None or not 1 <= len(requests) <= 4:
        raise adaptive.Interrupted("Use one to four read_depth calls on a current observation.")
    probes = {}
    for args in requests:
        if not isinstance(args, dict) or args.keys() != {"camera", "region"}:
            raise adaptive.Interrupted("Use only camera and region for each read_depth call.")
        camera, region = args["camera"], args["region"]
        if issue := depth_issue(ground, camera, region):
            raise adaptive.Interrupted(issue)
        key = (camera, json.dumps(region, sort_keys=True))
        if key in probes:
            raise adaptive.Interrupted("Choose different regions within one decision.")
        # Pin existing replies before another query can evict them from the FIFO cache.
        probes[key] = ground.cache.get(key)
    needed = sum(p is None for p in probes.values())
    if needed > (ctx.recovery.depth_left or 0):
        raise adaptive.Interrupted(f"Insufficient depth budget. Queries left: {ctx.recovery.depth_left}.")
    replies = []
    for args, cached in zip(requests, probes.values(), strict=True):
        data = cached
        if data is None:
            if not ctx.recovery.depth_left:
                raise adaptive.Interrupted("Depth budget exhausted.")
            data = await sample(ctx, args["camera"], args["region"])
        if (
            not data
            or ground.step != step
            or data.get("step") != step
            or data.get("outcome") != "completed"
            or data.get("camera") != args["camera"]
            or data.get("region") != args["region"]
            or not xyz(data.get("center_3d"))
        ):
            raise adaptive.Interrupted("Depth missing or observation changed. Discard this batch.")
        reply = {
            k: data[k]
            for k in (
                "step",
                "outcome",
                "center_3d",
                "closest_3d",
                "center_on_robot",
                "closest_on_robot",
                "fg_center_3d",
                "depth_stats",
                "z_summary",
                "raised_ring",
                "full_min_z",
            )
            if k in data
        }
        if data.get("center_on_robot") or data.get("closest_on_robot"):
            reply["caution"] = "Robot in view. Recheck from a different camera before targeting this region."
        replies.append(dict(reply, **args, cached=cached is not None))
    ctx.log(
        {"type": "depth_decision", "turn": ctx.turns, "step": step, "windows": len(requests), "new": needed}
    )
    return replies


def inactive(events, turns):
    """Stop before buying another reply. Fresh explicit measurements allow a short extension."""
    if turns < 5:
        return False
    last_action = max(
        (e["turn"] for e in events if e["type"] == "act_result" and e.get("outcome") != "rejected"), default=0
    )
    idle = turns - last_action
    inspected = any(
        e["type"] == "depth_decision" and e["new"] and e["turn"] > max(last_action, turns - 5) for e in events
    )
    return idle >= (8 if inspected else 5)


def empty_closure(ctx, arm):
    """A fully closed hand high above the measured patch likely missed contact."""
    pos = ctx.grounding.positions.get(arm)
    ratio = ctx.grounding.grip.get(arm)
    if (
        not pos
        or arm not in ctx.closed_at
        or ratio is None
        or not 0.965 <= ratio <= 1
        or abs(pos[2] - ctx.closed_at[arm]) > 0.015
    ):
        return False
    nearby = [
        p[2]
        for camera, _, p in ctx.wrist_references or []
        if camera == f"{arm}_eye_in_hand" and math.dist(p[:2], pos[:2]) < 0.04
    ]
    return bool(nearby and ctx.closed_at[arm] - max(nearby) > 0.035)


def check_release(ctx, commands, reason):
    """Guard a possible load without assuming an object is present."""
    for arm, cmd in commands.items():
        if arm not in ctx.closed_at or cmd.get("gripper", 1) >= 0.5:
            continue
        if arm in ctx.empty_hands and empty_closure(ctx, arm):
            continue
        delta = cmd.get("delta_pos") or [0, 0, 0]
        if math.hypot(*delta[:2]) >= 0.004:
            raise adaptive.Interrupted(f"{arm}: keep closed through travel. Open in place.")
        rise = ctx.grounding.positions[arm][2] - ctx.closed_at[arm]
        if rise > 0.025 and not (isinstance(reason, str) and reason.strip()):
            raise adaptive.Interrupted(
                f"{arm}: possible load {rise * 1000:.0f}mm above closure. "
                "Lower to support or give release_reason for elevated release."
            )


def remember_motion(ctx, commands, start, expected):
    key = (expected, tuple(sorted((arm, c.get("gripper")) for arm, c in commands.items())))
    ctx.repeat_count = ctx.repeat_count + 1 if key == ctx.last_command else 1
    ctx.last_command = key
    for arm, cmd in commands.items():
        if "gripper" in cmd:
            if cmd["gripper"] >= 0.5:
                ctx.closed_at.setdefault(arm, start[arm][2])
            else:
                ctx.closed_at.pop(arm, None)
        if empty_closure(ctx, arm):
            ctx.empty_hands.add(arm)
        else:
            ctx.empty_hands.discard(arm)
        if "toward_xyz" in cmd or "delta_pos" in cmd:
            ctx.last_targets[arm] = (expected[:32], cmd.get("toward_xyz"))


def carry_status(ctx):
    result = {}
    for arm, pos in ctx.grounding.positions.items():
        status = {}
        if arm in ctx.empty_hands:
            status["grasp"] = "likely empty, reopen before descent"
        if arm in ctx.closed_at:
            status["closed_rise_mm"] = round((pos[2] - ctx.closed_at[arm]) * 1000)
        if arm in ctx.last_targets:
            name, goal = ctx.last_targets[arm]
            status["last"] = name
            if goal:
                status["error_mm"] = round(math.dist(pos, goal) * 1000)
        result[arm] = status
    return result


def paired_context(ctx, instruction, messages, tools):
    """Model-authored static XYZ references. No transitions or automatic jaw changes."""
    arms = list(ctx.grounding.limits)
    frame = {"type": "integer", "enum": [ctx.grounding.step]}
    tools.pop("observe", None)
    if not ctx.actions:
        fields = {
            "name": {"type": "string", "pattern": "^[a-z_]{1,24}$"},
            **dict.fromkeys(arms, adaptive.OFFSET),
        }
        entry = adaptive.schema("entry", "", fields, fields)["function"]["parameters"]
        tools["map_points"] = adaptive.schema(
            "map_points",
            "Save or replace fixed world XYZ pairs without motion.",
            {"step": frame, "points": {"type": "array", "minItems": 1, "maxItems": 8, "items": entry}},
            ["step", "points"],
        )
    if not ctx.paired_points:
        note = (
            f"Task: {instruction}\nInitial [camera,RGB,world XYZ metres] {ctx.wrist_references}. "
            "Use map_points now to name paired hand positions from these measurements if sufficient. "
            "Match colors and hands. Include clearance above source, pinch, lifted, above goal, release. "
            "For solids pinch near half height above floor. Release above support plus pinch offset and 9mm. "
            "Allow vertical clearance for sideways travel. Use read_depth only for missing information. "
            "Direct operating and reaching also available."
        )
    else:
        opts = ["hold", *ctx.paired_points]
        spec = {
            "step": frame,
            "goal": {"type": "string", "enum": opts},
            **dict.fromkeys(arms, {"type": "integer", "enum": [0, 1]}),
        }
        required = list(spec)
        if ctx.closed_at:
            spec["release_reason"] = {
                "type": "string",
                "minLength": 1,
                "description": "Evidence for elevated release",
            }
        tools["nudge"] = adaptive.schema(
            "nudge", "One operating step. Each arm jaw: 0 open, 1 close.", spec, required
        )
        # Successful nudge feedback is already in the current observation and memory.
        # Preserve complete tool replies on failed commands and explicit sensing turns.
        latest = next(
            (
                i
                for i in reversed(range(len(messages)))
                if messages[i]["role"] == "user" and isinstance(messages[i]["content"], list)
            ),
            None,
        )
        if latest is not None and latest == len(messages) - 1:
            messages = [messages[0], messages[latest]]
        state = carry_status(ctx)
        recent = f"{ctx.last_command[0]} x{ctx.repeat_count}" if ctx.last_command else "none"
        compact = json.dumps(ctx.paired_points, separators=(",", ":"))
        note = (
            f"Task: {instruction}\nStatic hand goals XYZ m {compact}. "
            "Use nudge for both arms, 35mm max per axis, 20mm down. Repeat until both errors "
            "below 8mm. Approach above, descend open. Use hold to close until stable, keep 1 during "
            "vertical lift and carry, lower before opening, wait for settling. Check feedback. "
            "Use operating for custom corrections. +Z up. "
            "Closed rise is hand travel, not proof of grasp. Keep 1 while carrying. "
            "Release in place with hold after lowering to support. "
            f"Step {ctx.grounding.step}, actions left {ctx.recovery.remaining}. "
            f"Last command {recent}. Feedback {state}"
        )
    return [dict(messages[0], content=note), *messages[1:]], list(tools.values())


def map_points(ctx, args):
    points = args.get("points")
    if (
        ctx.actions
        or set(args) != {"step", "points"}
        or type(args["step"]) is not int
        or args["step"] != ctx.grounding.step
        or not isinstance(points, list)
        or not 1 <= len(points) <= 8
    ):
        raise adaptive.Interrupted("Use 1-8 points before movement at current step.")
    result = {}
    arms = ctx.grounding.limits
    for row in points:
        if not isinstance(row, dict) or set(row) != set(arms) | {"name"}:
            raise adaptive.Interrupted("Supply name and XYZ for every arm.")
        name = row["name"]
        if (
            not isinstance(name, str)
            or not re.fullmatch("[a-z_]{1,24}", name)
            or name == "hold"
            or name in result
            or any(not xyz(row[a]) or any(type(v) is bool for v in row[a]) for a in arms)
        ):
            raise adaptive.Interrupted("Invalid or duplicate name or XYZ.")
        result[name] = {a: row[a] for a in arms}
    ctx.paired_points = result


def nudge(ctx, args):
    arms = ctx.grounding.limits
    name = args.get("goal")
    if (
        not ctx.paired_points
        or not isinstance(name, str)
        or name not in ("hold", *ctx.paired_points)
        or set(args) - {"release_reason"} != set(arms) | {"step", "goal"}
        or any(type(args[a]) is not int or args[a] not in (0, 1) for a in arms)
    ):
        raise adaptive.Interrupted("Choose a known goal and a jaw setting per arm.")
    commands = {a: dict(gripper=args[a]) for a in arms}
    if name != "hold":
        for a in arms:
            commands[a]["toward_xyz"] = ctx.paired_points[name][a]
    result = dict(step=args["step"], expected=name, arms=commands)
    if "release_reason" in args:
        result["release_reason"] = args["release_reason"]
    return result


def context(ctx, instruction, messages, schemas):
    """Present only live measurements and the model's own prior spatial choices."""
    tools = {t["function"]["name"]: t for t in schemas}
    step = ctx.grounding.step
    frame = {"type": "integer", "enum": [step]}
    if ctx.actions or not ctx.visual_regions or not (ctx.points or getattr(ctx, "binding", None)):
        tools.pop("revise", None)
    if ctx.actions or not ctx.visual_regions or ctx.points:
        tools.pop("measure", None)
    # Every movement already delivers an observation. Repeating observe on
    # identical pixels cannot restore expired labels.
    if ctx.actions or ctx.visual_regions:
        tools.pop("observe", None)
    if ctx.recovery.depth_left == 0:
        tools.pop("read_depth", None)
    if "read_depth" in tools:
        cameras = [name for name in ctx.grounding.images if not name.endswith("_depth")]
        sizes = []
        for camera in cameras:
            with Image.open(io.BytesIO(base64.b64decode(ctx.grounding.images[camera]))) as im:
                sizes.append(f"{camera} {im.width}x{im.height}")
        probe = {
            "camera": {"type": "string", "enum": cameras},
            "region": {
                "type": "object",
                "properties": {k: {"type": "integer", "minimum": 0} for k in ("x0", "y0", "x1", "y1")},
                "required": ["x0", "y0", "x1", "y1"],
                "additionalProperties": False,
            },
        }
        tools["read_depth"] = adaptive.schema(
            "read_depth",
            f"Up to four distinct read_depth calls together, no other tools. {ctx.recovery.depth_left} "
            f"queries left. Inclusive area <=1024 pixels per region. Use native pixels: {', '.join(sizes)}.",
            probe,
            probe,
        )
    if getattr(ctx, "hybrid", False) and ctx.wrist_references and len(ctx.grounding.limits) > 1:
        return paired_context(ctx, instruction, messages, tools)
    if "measure" in tools:
        if ctx.bind_landmark:
            if ctx.binding:
                destination = ctx.binding
                choices = list(contact_choices(ctx, destination))
                spec = dict(step=frame, source={"type": "string", "enum": choices})
                desc = (
                    f"Support {destination} ({shape(ctx.relation_depth[destination])}). "
                    "Call revise if inconsistent. Prefer wall_plus_y on a clear hollow."
                )
                intro = f"Task: {instruction}\n{desc} Candidates: {choices}. Confirm by calling measure."
            else:
                shapes = selection_fields(ctx)
                if not shapes:
                    tools.pop("measure")
                    return messages, list(tools.values())
                spec = dict(
                    step=frame,
                    destination={"type": "string", "enum": list(shapes)},
                )
                desc = "Select only the final support. No motion."
                intro = (
                    f"Task: {instruction}\nCall measure first. {desc} Measured shapes: {shapes}. "
                    "Cross-check both objects. A flat support is low profile. The entry must also "
                    "list a source matching the object to move. You choose its grasp next."
                )
            tools["measure"] = adaptive.schema("measure", desc, spec, spec)
            return [{"role": "system", "content": intro}, *messages[1:]], list(tools.values())
        choices = list(sources(ctx.visual_regions, ctx.grounding.images.get("birdview"), ctx.relation_depth))
        spec = dict(
            step=frame,
            source={"type": "string", "enum": choices},
            destination={"type": "string", "enum": list(ctx.visual_regions)},
            feature={"type": "string", "enum": ["surface", "wall_plus_y", "wall_minus_y"]},
        )
        tools["measure"] = adaptive.schema(
            "measure", "Select two references and a contact point.", spec, spec
        )
        intro = (
            f"Task: {instruction}\nFor moving objects, call measure once now. Match front and overhead "
            "landmarks. Select the exact spatial relation when applicable, with the intended object "
            "FIRST. Destination is the FINAL support. For an open hollow wider than the jaws select "
            "one rim wall along the Y closing axis, prefer plus_y if both clear. Use surface for solids. "
            "Check BOTH neighbor letters. If a landmark is also the destination it MUST appear in "
            "the source pair. Printed tones are center samples. A dark reflective object may read gray. "
            "Use direct control instead for other tasks. No motion until you decide."
        )
        if ctx.relation_depth:
            intro += (
                " Depth-checked relations: "
                + " | ".join(choices)
                + ". Select by shape first. A flat support has low profile. "
                "A hollow source needs a wall grasp. Use direct control if no relation fits."
            )
        return [{"role": "system", "content": intro}, *messages[1:]], list(tools.values())
    if not ctx.points:
        if refs := getattr(ctx, "wrist_references", None):
            note = (
                " Initial static samples [camera,RGB,world XYZ m] "
                + json.dumps(refs, separators=(",", ":"))
                + ". Compare heights with floor. Match colors yourself. "
                "For simultaneous moves use operating with both arms toward_xyz. "
                "Pinch solids near half height, settle closure, lift vertically before lateral travel."
            )
            messages = [dict(messages[0], content=messages[0]["content"] + note), *messages[1:]]
        return messages, list(tools.values())
    arm = next(iter(ctx.grounding.limits))
    pos = ctx.grounding.positions.get(arm)
    if not pos:
        return messages, list(tools.values())
    # Direct XYZ stays available. Named points are coordinates, never skill calls.
    grip = ctx.grounding.grip.get(arm)
    for mode in (Mode.REACHING, Mode.OPERATING):
        options = [*ctx.points, "custom"]
        if grip is not None and ctx.motion_memory:
            last = ctx.motion_memory[-1]
            if ctx.motion.closed:
                options = ["clear_source", "clear_destination", "near_support", "custom"]
            elif grip < 0.15:
                options = ["above_contact", "contact", "custom"]
            if last[1] in ctx.points and last[1] in options and last[3] is not None and last[3] > 12:
                options = [last[1], "custom"]
            if feedback(ctx.points, pos, grip, ctx.motion_memory).startswith("Stalled"):
                options = ["custom"]
        if mode is Mode.REACHING:
            if ctx.recovery.depth_left == 0:
                tools.pop(mode.value, None)
                continue
            options = [p for p in options if p in ("above_contact", "custom")]
        else:
            options.append("hold")
        fields = dict(step=frame, point={"type": "string", "enum": options})
        if mode is Mode.OPERATING:
            fields["gripper"] = {"type": "string", "enum": ["open", "closed", "maintain"]}
        required = list(fields)
        fields["correction_reason"] = {
            "type": "string",
            "minLength": 1,
            "description": "Observed change justifying reversal or retry after resistance.",
        }
        fields["custom_xyz"] = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}
        if mode is Mode.OPERATING:
            fields["delta_quat"] = {
                "type": "array",
                "items": {"type": "number"},
                "minItems": 4,
                "maxItems": 4,
            }
        tools[mode.value] = adaptive.schema(
            mode.value,
            (
                "One precision step toward point, including explicit jaw command."
                if mode is Mode.OPERATING
                else "Free-space travel to point, preserving grip, up to eight actions."
            ),
            fields,
            required,
        )
    distances = {name: round(math.dist(pos, point) * 1000) for name, point in ctx.points.items()}
    motion = ctx.motion
    guidance = feedback(ctx.points, pos, grip, ctx.motion_memory)
    if motion.blocked:
        guidance = f"Possible contact at {motion.point}. Inspect the image. Avoid pushing again."
    elif motion.gain_mm >= 8 and motion.remaining_mm > 5 and motion.point in ctx.points:
        tolerance = 12 if motion.point in ("near_support", "clear_destination") else 5
        if motion.remaining_mm > tolerance:
            guidance = (
                f"Approaching {motion.point}, advanced {motion.gain_mm}mm. "
                f"Repeat {motion.point} with same grip if clear."
            )
    lift = (
        "Wrist supported lift. Preserve closure unless releasing."
        if motion.lift_match
        else "Lift not visually confirmed."
        if motion.closed
        else ""
    )
    if motion.settled_holds:
        guidance = "Stationary jaw already settled. Do not wait again. " + guidance
    intro = (
        f"Current step {step}: {guidance} "
        f"Task: {instruction}\nSelection: {ctx.selection}. Static XYZ metres: {ctx.points}. "
        "Use reaching for empty free travel. Use operating for one precise step (35mm per axis), "
        "jaw control or loaded motion. +Z up. Hold stays here. Repeat a goal until aligned. "
        "Use hold to change the jaw. Reversals, pressing after resistance or waiting after "
        "settling require an observed correction_reason. "
        "Use custom_xyz for custom. Keep closed during lift and transport. "
        "Use the latest visual feedback to check motion. Finish if done or unsafe."
    )
    note = (
        f"Step {step}. Distances mm {distances}. Jaw ratio {grip}. {lift} "
        f"Depth queries left {ctx.recovery.depth_left}. {guidance}"
    )
    return [{"role": "system", "content": intro}, *messages[1:], {"role": "user", "content": note}], list(
        tools.values()
    )


def expand(ctx, mode, args):
    if not ctx.points:
        return args
    name = args.get("point")
    if not isinstance(name, str):
        raise adaptive.Interrupted("Unknown point")
    allowed = {"point", "step", "correction_reason"}
    if mode is Mode.OPERATING:
        allowed |= {"gripper", "delta_quat"}
    if name == "custom":
        allowed.add("custom_xyz")
    if args.keys() - allowed:
        raise adaptive.Interrupted("Unexpected fields")
    arm = next(iter(ctx.grounding.limits))
    point = args.get("custom_xyz") if name == "custom" else ctx.points.get(name)
    if name == "hold" and mode is Mode.OPERATING and ctx.motion.idle(name, args.get("gripper")):
        reason = args.get("correction_reason")
        if not isinstance(reason, str) or not reason.strip():
            raise adaptive.Interrupted("Jaw settled. Choose motion or a changed jaw, or explain the wait.")
    if name != "hold":
        if not xyz(point):
            raise adaptive.Interrupted("Choose a measured point or specify custom_xyz.")
        if args.get("step") == ctx.grounding.step and arm in ctx.grounding.positions:
            ctx.motion.check(ctx.grounding.positions[arm], point, args.get("correction_reason"))
    base = dict(step=args.get("step"), expected=name)
    if mode is Mode.REACHING:
        return dict(base, arm=arm, target=point, max_actions=min(8, ctx.recovery.remaining or 0))
    cmd = {}
    if name != "hold":
        cmd["toward_xyz"] = point
    if "delta_quat" in args:
        cmd["delta_quat"] = args["delta_quat"]
    grip = args.get("gripper")
    if grip not in ("open", "closed", "maintain"):
        raise adaptive.Interrupted("Specify grip")
    if grip != "maintain":
        cmd["gripper"] = float(grip == "closed")
    return dict(base, arms={arm: cmd})


def observation(ctx, meta, images, render):
    """Keep native coordinates for depth while limiting overview image costs."""
    overhead = images.get("birdview")
    if getattr(ctx, "paired_points", None) and "agentview" in images:
        images = {k: v for k, v in images.items() if k != "birdview"}
        meta = {
            "step": meta["step"],
            "proprio": {
                "arms": {
                    a: {
                        k: v
                        for k, v in arm.items()
                        if k in ("ee_pos", "gripper_ratio", "ee_z_above_floor_m", "tilt_deg")
                    }
                    for a, arm in meta["proprio"]["arms"].items()
                }
            },
        }
    if len(ctx.grounding.limits) > 1 and ctx.actions:
        # Keep the initial wrist views detailed. Use annotated previews for
        # feedback without reducing the native pixels used by sensor queries.
        return render(meta, images, overview=True, compact_wrists=True)
    if not overhead or len(ctx.grounding.limits) != 1:
        return render(meta, images, overview=True)
    front = {k: v for k, v in images.items() if k in ("agentview", "robot0_eye_in_hand")}
    meta = {k: v for k, v in meta.items() if k != "driver_memory"}
    if ctx.landmarks and not ctx.points:
        meta["fixed_world_references"] = ctx.landmarks
    meta["actions_left"] = ctx.recovery.remaining
    if not ctx.actions and (index := visual_index(overhead)):
        ctx.visual_regions, sheet = index
        meta["between"] = between_candidates(ctx.visual_regions)
        blocks = render(
            meta, {"agentview": images["agentview"]} if "agentview" in images else {}, overview=True
        )
        with Image.open(io.BytesIO(base64.b64decode(sheet))) as im:
            buf = io.BytesIO()
            im.resize((512, 320)).save(buf, format="PNG")
        blocks.extend(
            [
                {"type": "text", "text": "Overhead letters. Between maps to two neighbors."},
                {
                    "type": "image_url",
                    "image_url": {
                        "url": "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
                    },
                },
            ]
        )
        return blocks
    return render(meta, front or images, overview=True)


def history(messages):
    """Keep the most recent observation and two complete decision/reply pairs."""
    latest = max(
        i for i, m in enumerate(messages) if m["role"] == "user" and isinstance(m.get("content"), list)
    )
    turns = [i for i, m in enumerate(messages) if m["role"] == "assistant"]
    start = turns[-2] if len(turns) >= 2 else 1
    return [
        m
        for i, m in enumerate(messages)
        if i in (0, latest) or (i >= start and (m["role"] != "user" or i > latest))
    ]


def measure(data):
    point = xyz(data.get("center_3d"))
    high = xyz(data.get("closest_3d"))
    if not point or not high or data.get("closest_on_robot") or data.get("center_on_robot"):
        return {"error": "occluded or missing depth"}
    result = {"surface": [round(x, 4) for x in point], "peak_z": high[2]}
    # The pixel-box midpoint can sit on a sloping edge. A dense foreground
    # centroid estimates lateral alignment independently of the clicked depth.
    foreground = xyz(data.get("fg_center_3d"))
    if foreground:
        result["surface"] = [round(v, 4) for v in (*foreground[:2], point[2])]
    ring = data.get("raised_ring")
    if ring and data.get("full_min_z") is not None:
        x, y = ring["center_xy"]
        radius, top = ring["radius_m"], ring["top_z"]
        base = data["full_min_z"]
        span = top - base
        if 0.025 <= span < 0.10 and math.dist(point[:2], [x, y]) < radius:
            z = round(max(base + 0.015, top - 0.60 * span), 4)
            result.update(
                center_xy=[x, y],
                diameter=round(2 * radius, 4),
                wall_plus_y=[x, round(y + 0.62 * radius, 4), z],
                wall_minus_y=[x, round(y - 0.62 * radius, 4), z],
            )
    if "wall_plus_y" not in result:
        low = data.get("full_min_z")
        if low is not None and 0.0015 < high[2] - low < 0.025:
            points = [p["xyz"] for p in data.get("points", []) if xyz(p.get("xyz"))]
            raised = [p for p in points if p[2] > low + 0.0015]
            if 3 <= len(raised) <= 0.55 * len(points):
                center = [round(sum(p[i] for p in raised) / len(raised), 4) for i in (0, 1)]
                if math.dist(center, point[:2]) >= 0.025:
                    result["surface"][:2] = center
    return result


def toward(ground, arm, cmd, previous=None, *, paired=False):
    if "toward_xyz" not in cmd:
        return cmd
    target = xyz(cmd["toward_xyz"])
    pos = ground.positions.get(arm)
    bounds = xyz(ground.limits[arm].get("max_delta_pos_m"))
    if (
        not target
        or not pos
        or not bounds
        or min(bounds) <= 0
        or "delta_pos" in cmd
        or any(type(d) is bool for d in target)
    ):
        raise adaptive.Interrupted("Choose either delta_pos or toward_xyz.")
    # Dampen a repeated goal only when the measured travel diverged from
    # the last command. Exact tracking and explicit deltas are unaffected.
    drift = [0.0] * 3
    if previous and previous[0] == ground.generation and previous[1] == target:
        travel = [p - origin for p, origin in zip(pos, previous[2], strict=True)]
        if math.dist(travel, previous[3]) > 0.005:
            drift = [(0.8 if paired else 0.4) * v for v in travel]
    step = 0.035
    delta = [
        round(max(-min(step, b), min(step, b, t - p - v)), 4)
        for p, t, b, v in zip(pos, target, bounds, drift, strict=True)
    ]
    if paired:
        # Keep both hands aligned during descent despite cross-axis lag.
        delta[2] = max(delta[2], -0.020)
    return {**{k: v for k, v in cmd.items() if k != "toward_xyz"}, "delta_pos": delta}


async def execute(ctx, mode, args, act, sample, deadline):
    ground = ctx.grounding
    step = args.get("step")
    expected = args.get("expected")
    if type(step) is not int or step != ground.step:
        raise adaptive.Interrupted(f"Expired step. Use current step {ground.step}.")
    if not isinstance(expected, str) or not expected.strip():
        raise adaptive.Interrupted("Specify an expected observable effect.")
    release_reason = None
    guard = adaptive.State(deadline, frame=step, generation=ground.generation)

    async def checked(ctx, proposal, *, phase):
        guard.check(ctx.actions)
        if reason := planning.conflict(ground, proposal["arms"]):
            raise adaptive.Interrupted(reason)
        if getattr(ctx, "points", None):
            for arm, cmd in proposal["arms"].items():
                check_carry(ctx, arm, cmd)
        if getattr(ctx, "paired_points", None) and mode is Mode.OPERATING:
            check_release(ctx, proposal["arms"], release_reason)
        return await act(ctx, proposal, phase=mode.value)

    if mode is Mode.REACHING and args.keys() == {"step", "expected", "arm", "target", "max_actions"}:
        target = xyz(args["target"])
        pos = ground.positions.get(args["arm"]) if isinstance(args["arm"], str) else None
        if not pos or not target or any(type(v) is bool for v in target):
            raise adaptive.Interrupted("Invalid absolute target")
        args = dict(args, offset=[v - p for v, p in zip(target, pos, strict=True)])
        del args["target"]
    if mode is Mode.REACHING and args.keys() == {"step", "expected", "arm", "offset", "max_actions"}:
        goal = {k: args[k] for k in ("arm", "offset", "max_actions")}
        return await adaptive.position(ctx, dict(goal, frame=step), checked, sample, guard=guard)
    paired = bool(getattr(ctx, "paired_points", None))
    if paired:
        args = dict(args)
        release_reason = args.pop("release_reason", None)
    commands = args.get("arms")
    if (
        mode is not Mode.OPERATING
        or args.keys() != {"step", "expected", "arms"}
        or not isinstance(commands, dict)
        or commands.keys() != ground.limits.keys()
        or any(not isinstance(c, dict) or None in c.values() for c in commands.values())
    ):
        raise adaptive.Interrupted("Invalid mode arguments. Include every arm for operating.")
    guard.begin(ctx, step, 1)
    previous = getattr(ctx, "precision_feedback", {})
    start = ground.positions.copy()
    commands = {
        arm: toward(ground, arm, cmd, previous.get(arm), paired=bool(getattr(ctx, "paired_points", None)))
        for arm, cmd in commands.items()
    }
    feedback, done = await checked(ctx, {"arms": commands}, phase=mode.value)
    if paired and feedback["outcome"] != "rejected":
        remember_motion(ctx, args["arms"], start, expected)
    ctx.precision_feedback = {
        arm: (ground.generation, cmd["toward_xyz"], start[arm], commands[arm]["delta_pos"])
        for arm, cmd in args["arms"].items()
        if "toward_xyz" in cmd and feedback["outcome"] != "rejected"
    }
    report = {"outcome": feedback["outcome"], "reason": feedback.get("reason")}
    for arm, cmd in args["arms"].items():
        if "toward_xyz" in cmd and arm in ground.positions:
            report[arm] = {
                "remaining_xyz": [
                    round(v - p, 4) for v, p in zip(cmd["toward_xyz"], ground.positions[arm], strict=True)
                ]
            }
    return report, done
