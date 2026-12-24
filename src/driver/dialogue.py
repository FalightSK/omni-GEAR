"""Focus each decision on the current evidence without resolving the instruction."""
from __future__ import annotations

import itertools
import json
import time

import numpy as np

from driver import contact_view
from driver.adaptive import Interrupted, schema
from driver.adaptive import prompt as control_prompt
from driver.coordinated import _hue_gap, _rgb, separate
from driver.grounding import between_candidates
from driver.program import PLACES, placement


def step(op, arm, region):
    return dict(op=op, arm=arm, region=region)


async def survey_rims(ctx, prior, measure):
    """Select a view from depth before the empty hand can obscure a receiving area."""
    def area(key):
        box = ctx.visual_regions[key]
        return (box["x1"] - box["x0"] + 1) * (box["y1"] - box["y0"] + 1)

    shapes = {}
    for key in sorted(ctx.visual_regions, key=area, reverse=True)[:2]:
        if (ctx.recovery.depth_left or 0) <= 20:
            break
        await measure(ctx, key, {}, {})
        shapes[key] = ctx.measured_candidates[key]["shape"]
    rim = "raised ring" in shapes.values()
    slope = "inclined surface" in shapes.values()
    # This selects only the survey direction. No region or grasp can be
    # inherited from these readings after moving to the new viewpoint.
    retreat = rim if rim != slope else prior == "container"
    ctx.log({"type": "survey_choice", "prior": prior, "shapes": shapes,
             "direction": "retreat" if retreat else "lateral"})
    return retreat


def menus(arms, index):
    """Enumerate alternative orderings. No task text, object class or target colors."""
    table = [k for k, item in index.items() if item.camera == "birdview"]
    wrist = {a: [k for k, item in index.items() if item.camera == f"{a}_eye_in_hand"] for a in arms}
    if len(arms) != 2 or not table:
        return {}
    a, b = arms
    choices = {}
    for x, y in itertools.product(wrist[a], wrist[b]):
        for target in table:
            for first, second, u, v in ((a, b, x, y), (b, a, y, x)):
                choices[f"first {u} to {target}, then {v} on {u}"] = [
                    step("pick", first, u), step("place", first, target),
                    step("pick", second, v), step("place", second, u),
                ]
        for p, q in itertools.product(table, repeat=2):
            if p == q:
                # Separate drops must fit side by side on the observed region.
                _, _, w, h = index[p].box
                if max(w, h) < 2*min(w, h):
                    continue
            choices[f"together {x} to {p}, {y} to {q}"] = [
                step("pick", a, x), step("pick", b, y),
                step("place", a, p), step("place", b, q),
            ]
    for arm in arms:
        for source, support in itertools.product(wrist[arm], table):
            choices[f"only {source} to {support}"] = [
                step("pick", arm, source), step("place", arm, support),
            ]
    # Exhaustive alternatives become hard to inspect for cluttered scenes.
    # The general ordered editor remains available with take_control.
    if len(choices) > 24:
        return {}
    return choices


def shade_relation(a, b):
    """Compare only the observed saturated patches. Leave a band for lighting differences."""
    gap = _hue_gap(a.hue, b.hue)
    if gap <= 10:
        return "same"
    if gap >= 24:
        return "different"
    return "uncertain"


def patch_outline(frame, region):
    """Compare the unmarked RGB silhouette with two simple outlines in its own bounding box."""
    x, y, w, h = region.box
    crop = frame.crop((x, y, x+w, y+h)).convert("HSV")
    hue, saturation, value = np.asarray(crop, dtype=int).transpose(2, 0, 1)
    mask = (saturation >= 100) & (value >= 65) & (_hue_gap(hue, region.hue) <= 14)
    rows, cols = np.nonzero(mask)
    if not rows.size:
        return "uncertain"
    mask = mask[rows.min():rows.max()+1, cols.min():cols.max()+1]
    h, w = mask.shape
    if min(w, h) < 12:
        return "uncertain"
    v, u = np.ogrid[:h, :w]
    ellipse = ((u+0.5)*2/w-1)**2 + ((v+0.5)*2/h-1)**2 <= 1
    curved = np.count_nonzero(mask & ellipse) / np.count_nonzero(mask | ellipse)
    filled = mask.mean()
    compact = max(w, h) <= 1.15*min(w, h)
    if curved >= 0.90 and curved - filled >= 0.06:
        return "round" if compact else "oval"
    if filled >= 0.92 and filled - curved >= 0.06:
        return "square" if compact else "rectangular"
    return "uncertain"


def overhead_outlines(ctx):
    encoded = getattr(ctx.grounding, "images", {}).get("birdview")
    if not encoded:
        return ""
    frame = _rgb(encoded)
    return ", ".join(f"{key} looks {patch_outline(frame, ctx.paired_regions[key])}"
                     for key in supports(ctx))


def color_evidence(index):
    """Describe all pairs uniformly. A similar shade cannot identify a destination or a role."""
    overhead = [k for k, r in index.items() if r.camera == "birdview"]
    rows = []
    for key, source in index.items():
        if key in overhead:
            continue
        comparisons = [f"{shade_relation(source, index[k])} {k}" for k in overhead]
        rows.append(f"{key}: " + ", ".join(comparisons))
    return ". ".join(rows)


def source_rules(index):
    rules = {}
    for key, region in index.items():
        if region.camera == "birdview":
            rules[f"same as {key}"] = (key, "same")
            rules[f"different from {key}"] = (key, "different")
    return rules


def check_color_constraints(index, steps, args):
    """Reject contradictions before a depth query. Never substitute another object."""
    source = args.get("source_color")
    placement = args.get("placement_color")
    if len(steps) != 2:
        if any(args.get(k, "unrestricted") != "unrestricted" for k in ("source_color", "placement_color")):
            raise Interrupted("Color rules here apply to one object. Recheck the number of objects.")
        return
    rules = source_rules(index)
    if (not isinstance(source, str) or (source != "unrestricted" and source not in rules)
            or placement not in ("same", "different", "unrestricted")):
        raise Interrupted("For one object specify source_color and placement_color. "
                          "Use unrestricted only for an unspecified relation.")
    x, y = (step["region"] for step in steps)
    checks = [] if source == "unrestricted" else [rules[source]]
    if placement != "unrestricted":
        checks.append((y, placement))
    for key, required in checks:
        observed = shade_relation(index[x], index[key])
        if observed != required:
            raise Interrupted(f"Color check for {x} and {key} is {observed}, requested {required}. "
                              "No movement. Recheck the letters and the instruction or inspect directly.")


def select_one(ctx, args):
    """Bind a model-declared relation to this view. This decision cannot issue motion."""
    state = ctx.adaptive
    if (state.manual or state.single_rule is not None or ctx.holding_likely
            or set(args) != {"frame", "reference", "instruction", "placement_color"}):
        raise Interrupted("Declare one visual rule on the current view.")
    ref, rule, placement = (args[k] for k in ("reference", "instruction", "placement_color"))
    if ref == "none" and rule == "unrestricted":
        source = "unrestricted"
    elif ref in supports(ctx) and rule in ("move matching color", "protect matching color"):
        source = f"same as {ref}" if rule == "move matching color" else f"different from {ref}"
    else:
        raise Interrupted("Choose a current reference and its role, or none and unrestricted.")
    if placement not in ("unrestricted", "same", "different"):
        raise Interrupted("Describe the landing relative to the object.")
    state.single_rule = {"source_color": source, "placement_color": placement}
    state.menu.clear()
    return "No motion yet. Check the declared rule and confirm a compatible plan or finish."


def single_options(index, options, rule):
    """Exclude contradictions and ambiguous matches without authorizing a grasp."""
    compatible = {}
    for name, steps in options.items():
        if len(steps) != 2:
            continue
        try:
            check_color_constraints(index, steps, rule)
        except Interrupted:
            continue
        compatible[name] = steps
    return compatible


def confirm_place(ctx):
    state = ctx.adaptive
    return bool(ctx.grasp_plan == "side" or state.slope or state.small_receiver)


def rim_fragments(ctx):
    """Detect a small partial window nested in a measured rim of the same height."""
    if ctx.requires_between or ctx.adaptive.pick != "top_rim":
        return {}
    boxes = ctx.visual_regions
    measured = ctx.measured_candidates
    rings = [k for k, v in measured.items() if k in boxes and v["shape"] == "raised ring"]
    fragments = {}
    for key, item in measured.items():
        if item["shape"] != "low" or key not in boxes:
            continue
        small = boxes[key]
        parents = [
            k for k in rings
            if abs(measured[k]["height_m"] - item["height_m"]) <= 0.002
            and all(boxes[k][a+"0"] <= small[a+"0"] <= small[a+"1"] <= boxes[k][a+"1"]
                    and 2*(small[a+"1"] - small[a+"0"] + 1) <= boxes[k][a+"1"] - boxes[k][a+"0"] + 1
                    for a in ("x", "y"))
        ]
        if len(parents) == 1:
            fragments[key] = parents[0]
    return fragments


def comparisons(ctx, fragments):
    """A robot hit or an inset crop cannot provide an independent comparison."""
    return [k for k in ctx.visual_regions if k not in fragments
            and ctx.measured_candidates.get(k, {}).get("shape") != "occluded"]


def level_landings(ctx):
    """Exclude contradictory measurements without naming a destination."""
    return [k for k in ctx.visual_regions
            if ctx.measured_candidates.get(k, {}).get("shape")
            not in {"occluded", "raised ring", "inclined surface"}]


def landing_edges(ctx):
    """Flag a narrow flat detail touching a much broader patch at the same elevation."""
    if ctx.adaptive.place != "on_surface" or confirm_place(ctx):
        return {}
    patches = {}
    for key, item in ctx.measured_candidates.items():
        z = item.get("ee_z_above_top_m")
        if z is None or item["shape"] not in {"flat", "low"} or key not in ctx.visual_regions:
            continue
        box = ctx.visual_regions[key]
        spans = [box[d+"1"] - box[d+"0"] + 1 for d in ("x", "y")]
        patches[key] = (z, box, min(spans), max(spans))
    edges = {}
    for k, (z, box, _, width) in patches.items():
        if ctx.measured_candidates[k]["shape"] != "flat":
            continue
        for other, (top, area, span, _) in patches.items():
            # Each boundary has a pixel of rounding uncertainty. A similar
            # height across a gap cannot establish a continuous landing.
            if span < 2 * width or abs(z - top) > 0.002:
                continue
            if all(box[d+"0"] <= area[d+"1"] + 2 and area[d+"0"] <= box[d+"1"] + 2
                   for d in ("x", "y")):
                edges.setdefault(k, []).append(other)
    return edges


def compact_receiver(ctx, source, dest):
    """Two small raised patches are ambiguous evidence for a level landing area."""
    if (not ctx.adaptive or ctx.adaptive.place != "on_surface" or ctx.requires_between
            or ctx.requires_container or ctx.grasp_plan != "top"):
        return False
    start, end = (ctx.measured_candidates.get(k, {}) for k in (source, dest))
    for item in (start, end):
        if item.get("shape") != "low" or not 0.012 <= item.get("height_m", 0) <= 0.045:
            return False
    # Height alone would also flag a wide tray. Compare the projected sizes
    # of these candidates in the same overhead view.
    return 0 < end.get("window_px", 0) <= 1.5 * start.get("window_px", 0)


def expand(ctx, args):
    """Expand only the grammar offered to the model on this exact request."""
    state = ctx.adaptive
    if state.single_rule is not None:
        if (set(args) != {"frame", "plan"} or not isinstance(args["plan"], str)
                or args["plan"] not in state.menu or len(state.menu[args["plan"]]) != 2):
            raise Interrupted("Confirm an available single-object plan without changing the rule.")
        steps = state.menu[args["plan"]]
        check_color_constraints(ctx.paired_regions, steps, state.single_rule)
        return {"frame": args["frame"], "steps": steps}
    if state.manual:
        return args
    if state.menu:
        if (set(args) != {"frame", "plan"} or not isinstance(args["plan"], str)
                or args["plan"] not in state.menu or len(state.menu[args["plan"]]) == 2):
            raise Interrupted("Choose a current plan. Use select_one first for a single object.")
        return {"frame": args["frame"], "steps": state.menu[args["plan"]]}
    if len(ctx.grounding.limits) == 1 and ctx.grasp_plan:
        if not {"frame", "source", "destination"} <= args.keys() or "steps" in args:
            raise Interrupted("Select the source and support by their current letters.")
        fields = dict(args)
        allowed = {"frame", "source", "destination"}
        if not ctx.requires_between:
            allowed.update(("cue", "alternative", "contrast", "under_source"))
        if state.alternatives:
            allowed.add("grasp")
        if confirm_place(ctx):
            allowed.add("place")
            if fields.get("place") not in PLACES:
                raise Interrupted("Confirm the final destination type from the survey.")
            if fields["destination"] == state.slope and fields["place"] != "on_incline":
                raise Interrupted("This destination is sloped. Choose on_incline or a different destination.")
            if fields["destination"] == state.small_receiver and fields["place"] == "on_surface":
                raise Interrupted("This destination looks like a movable object. Choose again.")
        if set(fields) - allowed:
            raise Interrupted("Use only the active decision fields. Use take_control to change strategy.")
        edges = landing_edges(ctx)
        if isinstance(fields["destination"], str) and fields["destination"] in edges:
            key = fields["destination"]
            raise Interrupted(f"Narrow edge at {key}. This cannot be a level destination. "
                              f"Inspect the wider patches {edges[key]} beside it at the same height. "
                              "Keep the source if correct. Change destination or inspect directly.")
        if ctx.requires_between:
            relation = fields["source"]
            if not isinstance(relation, str) or relation not in state.relations:
                raise Interrupted("Please check source relation. Choose a listed middle and endpoints.")
            if (fields.get("place", state.place) == "on_surface"
                    and fields["destination"] not in level_landings(ctx)):
                raise Interrupted("This measurement cannot establish a level landing. "
                                  "Choose a different letter, inspect again or request direct control.")
            fields["source"], fields["between"] = state.relations[relation]
        elif ctx.measured_candidates:
            fragments = rim_fragments(ctx)
            visible = comparisons(ctx, fragments)
            if isinstance(fields["source"], str) and fields["source"] in fragments:
                raise Interrupted(f"The proposed region lies inside a measured rim. Check {fragments}.")
            if "alternative" in fields and fields["alternative"] not in visible:
                raise Interrupted(f"Choose a different visible comparison from {visible} or inspect again.")
        if state.alternatives:
            key = fields["source"]
            if not isinstance(key, str) or fields.get("grasp") not in state.alternatives.get(key, ()):
                raise Interrupted("Choose an available grasp for the measured source")
        if "under_source" in fields:
            fields["support_cue"] = fields.pop("under_source")
        if confirm_place(ctx):
            state.place = fields.pop("place")
            fields["inclined"] = state.place == "on_incline"
            ctx.requires_container = state.place == "inside_container"
        arm, = ctx.grounding.limits
        fields["steps"] = [step("pick", arm, fields.pop("source")),
                           step("place", arm, fields.pop("destination"))]
        return fields
    return args


def grounded_request(ctx, name, args):
    """Identify a tracked proposal by its actual pixels across changes of label."""
    if name != "manipulate" or not ctx.adaptive.agent_led or not isinstance(args.get("steps"), list):
        return args
    steps = []
    for item in args["steps"]:
        if not isinstance(item, dict) or not isinstance(item.get("region"), str):
            return args
        region = ctx.paired_regions.get(item["region"])
        if region is None:
            return args
        steps.append({**item, "region": [region.camera, *region.box]})
    return {**args, "steps": steps}


def one_attempt(ctx, name, args):
    """Block repeat proposals without treating every new letter as a new image."""
    state = ctx.adaptive
    if name in {"cancel", "take_control", "finish"}:
        return
    ignore = {"frame"}
    if name == "manipulate" and (state.slope or state.small_receiver):
        # Rephrasing the visual explanation cannot change the measured destination.
        ignore.update(("cue", "contrast", "under_source", "alternative"))
    args = grounded_request(ctx, name, args)
    key = json.dumps([ctx.grounding.generation, name, {k: v for k, v in args.items() if k not in ignore}],
                     sort_keys=True, separators=(",", ":"))
    if key in state.proposals:
        raise Interrupted("Unchanged proposal. Change the plan using the latest evidence or stop.")
    state.proposals.add(key)


def supports(ctx):
    return [key for key, region in ctx.paired_regions.items() if region.camera == "birdview"]


def revision(ctx, frame):
    loads = ctx.adaptive.monitor.loads
    destinations = supports(ctx)
    if not loads or len(destinations) < len(loads):
        return None
    targets = {arm: {"type": "string", "enum": destinations} for arm in loads}
    return schema("place_held", "Revise the placement of all objects already held. Select current "
                  "overhead letters for the hands. The robot checks release and support.", {
                      "frame": frame, "destinations": {"type": "object", "additionalProperties": False,
                                                    "properties": targets, "required": list(loads)},
                  }, ("frame", "destinations"))


def comparison_view(messages):
    """Present a completed comparison as a self-contained observation, without old calls."""
    if len(messages) < 4:
        return messages
    ask, answer, view = messages[-3:]
    calls = ask.get("tool_calls") or []
    if (ask["role"] != "assistant" or len(calls) != 1 or answer["role"] != "tool"
            or calls[0]["function"]["name"] != "compare"
            or not answer.get("tool_call_id") or calls[0].get("id") != answer["tool_call_id"]
            or view["role"] != "user" or not isinstance(view.get("content"), list)
            or not any(p.get("text", "").startswith("All current letters.") for p in view["content"])):
        return messages
    # The comparison contains the current measurements, visibility and reason for inspection.
    # Keep the original assistant and tool pair in the transcript, never in the next wire request.
    note = {"type": "text", "text": "Requested comparison. " + answer["content"]}
    return [messages[0], {**view, "content": [*view["content"], note]}]


def decision(ctx, instruction, messages, schemas):
    state = ctx.adaptive
    state.menu.clear()
    state.contacts.clear()
    state.relations.clear()
    tools = {t["function"]["name"]: t for t in schemas}
    if "manipulate" not in tools:
        return messages, schemas
    intro = f"Task: {instruction}\n"
    frame = {"type": "integer", "enum": [state.frame]}
    if state.manual:
        if len(ctx.grounding.limits) == 2 and state.can_resume(ctx):
            resume = schema("resume_selection", "Return once to the valid choices for both hands.",
                            {"frame": frame}, ("frame",))
            guide = control_prompt(instruction, ctx.grounding.limits)
            guide += (" The current image is still valid. Use resume_selection to revise the assignment "
                      "without repeating inspection, or use direct tools for a different strategy.")
            return [{"role": "system", "content": guide}, *messages[1:]], [resume, *schemas]
        if len(ctx.grounding.limits) != 1 or not ctx.grasp_plan:
            return messages, schemas
        # A completed survey cannot be repeated. The full editor and direct
        # controls remain usable even after the measured menu has expired.
        choices = [s for s in schemas if s["function"]["name"] != "inspect_scene"]
        guide = control_prompt(instruction, ctx.grounding.limits, inspected=True)
        if state.can_resume(ctx):
            choices.insert(0, schema("resume_selection", "Return to the measured pick and place choices. "
                                     "No motion or new depth query.", {"frame": frame}, ("frame",)))
            guide += " Use resume_selection for the measured pick and place menu."
        return [{"role": "system", "content": guide}, *messages[1:]], choices
    manual = schema("take_control", "Use individual MCP motions, inspection or the full plan editor.", {})
    choices = [manual, *([tools["finish"]] if "finish" in tools else [])]
    hands = tuple(ctx.grounding.limits)
    prompt = ""
    guard = state.monitor
    if not (guard.blocked or guard.loads or ctx.holding_likely):
        if contact := contact_view.offer(ctx, instruction, frame, choices):
            return contact
    if guard.loads and guard.blocked:
        held = {k: round(load.closure, 3) for k, load in guard.loads.items()}
        prompt = (f"Interrupted before transport: {guard.blocked}. Holding objects in {held} "
                  "(measured closure ratios). Keep holding. Inspect only the NEW overhead and wrist "
                  "images. Match the destinations to the held objects using the instruction.")
        update = revision(ctx, frame)
        if guard.blocked in {"destination moved", "destination visibility lost"} and update:
            prompt += (f" Use place_held. Valid destinations in this frame are {supports(ctx)}. "
                       "Choose a distinct overhead letter per hand. Wrist images show what each "
                       "hand holds. Previous letters have expired.")
            choices.insert(0, update)
        else:
            prompt += " Placement is unavailable. Inspect with take_control or finish."
    elif guard.blocked or ctx.holding_likely:
        prompt = ("The previous goal was interrupted. Check the hand and the visible evidence. "
                  "Use take_control for a different safe action or finish.")
    elif len(hands) == 2 and ctx.paired_regions:
        outlines = overhead_outlines(ctx)
        options = menus(hands, ctx.paired_regions)
        for blocked in state.blocked_plans:
            options.pop(blocked, None)
        if state.single_rule is not None:
            state.menu = single_options(ctx.paired_regions, options, state.single_rule)
            choices = [tools["finish"]] if "finish" in tools else []
            prompt = (
                f"Your single-object rule is {state.single_rule}. Compare it with the instruction. "
                "Check the current wrist and overhead images. Confirm a compatible plan using "
                "manipulate only if both the source and landing are correct. Otherwise finish."
            )
        elif not options:
            return messages, schemas
        else:
            state.menu = {k: v for k, v in options.items() if len(v) != 2}
            prompt = (
                "How many objects must MOVE? For ONE, use select_one first. Read the instruction "
                "to decide whether a visual reference identifies an object to MOVE or to PROTECT. "
                "Choose the reference by its shape and position in the overhead image. "
                "For TWO, use manipulate. Move the bottom object first for stacking. "
                "For independent placements choose together and match both wrist objects to their "
                "overhead destinations. Use take_control for other tasks."
            )
            if len(state.menu) < len(options):
                choices.insert(0, schema(
                    "select_one", "For a single object, identify the rule before choosing a hand. No motion.",
                    {"frame": frame,
                     "reference": {"type": "string", "enum": [*supports(ctx), "none"],
                                   "description": "Letter of the visual clue. Observed shapes: " + outlines},
                     "instruction": {"type": "string", "enum": [
                         "move matching color", "protect matching color", "unrestricted"],
                         "description": "Which instruction applies to the color of the clue? "
                                        "Choose unrestricted with none if no clue is specified."},
                     "placement_color": {"type": "string", "enum": ["same", "different", "unrestricted"],
                                         "description": "Landing color relative to the object being moved."}},
                    ("frame", "reference", "instruction", "placement_color"),
                ))
        if getattr(ctx, "hybrid", False):
            hues = ", ".join(f"{k} {v.camera} {round(v.hue*360/256)}" for k,v in ctx.paired_regions.items())
            prompt += (f" Hue degrees by region: {hues}. Red wraps at 0, yellow 60, green 120, "
                       "cyan 180, blue 240, magenta 300. For a stack identify the bottom color first. "
                       "It must reach its final position and settle before the upper object moves.")
        if outlines:
            prompt += f" Measured overhead silhouettes before annotation: {outlines}. "
            prompt += "White boxes around the letters are annotations. Check the underlying shape."
        if state.blocked_plans:
            prompt += (" The previous assignment violated reach or separation. No object moved. "
                       "Choose another compatible assignment or finish if none fits.")
        if state.menu:
            prompt += f" Measured wrist colors versus overhead patches: {color_evidence(ctx.paired_regions)}."
            choices.insert(0, schema(
                "manipulate", "Choose an exact ordered sequence from the visual alternatives.",
                {"frame": frame, "plan": {"type": "string", "enum": list(state.menu)}}, ("frame", "plan")
            ))
    elif len(hands) == 1 and ctx.visual_regions and "inspect_scene" in tools:
        if not ctx.grasp_plan and not ctx.actions:
            prompt = (
                "For pick and place call inspect_scene first. Read the END of the instruction. "
                "Where should the object end up? For placing IN a receptacle choose inside_container. "
                "For placing ON a sloped holder choose on_incline. For a level landing choose on_surface. "
                "Reserve onto_object for explicit stacking. "
                "Now consider the SOURCE. Pick top_rim for an open vessel, top_label for a flat box "
                "or thin packet, side for a tall upright source, top for another low object. "
                "For a spatial relation between landmarks set between=true. "
                "Use take_control for a different kind of task."
            )
            tool = tools["inspect_scene"]["function"]
            args = tool["parameters"]["properties"]
            choices.insert(0, schema("inspect_scene", tool["description"], {**args, "frame": frame},
                                     ("frame", "place", "pick", "between")))
        elif ctx.grasp_plan in ("top", "side"):
            if ctx.recovery.refresh_used:
                messages = comparison_view(messages)
            letter = {"type": "string", "enum": list(ctx.visual_regions)}
            fields = {
                "frame": frame, "source": letter,
                "destination": {**letter, "description": "Where the object must END UP after moving"},
                "cue": {"type": "string", "description": "Distinctive visible feature of the source"},
                "contrast": {"type": "string", "description": "How the rival differs from the source"},
                "under_source": {"type": "string", "description": "What is below the source BEFORE pickup"},
            }
            required = ["frame", "source", "destination"]
            fragments = rim_fragments(ctx)
            visible = comparisons(ctx, fragments)
            if visible:
                fields["alternative"] = {"type": "string", "enum": visible}
            if fragments:
                fields["source"] = {"type": "string",
                                    "enum": [k for k in ctx.visual_regions if k not in fragments]}
            prompt = (
                "Inspection complete. Call manipulate once. Choose the source and destination on the latest "
                "birdview letter sheet. Match shapes, markings and neighbors with the front view. "
                "Rear is up, front down, left stays left. A tall bottle can look like a small cap overhead. "
                "For similar items give a visible cue, the closest alternative source and a contrasting "
                "feature. Read printed names where legible. "
                "Use distinct source, destination and rival letters. Never substitute an easier object. "
                f"The measured plan preserves your {ctx.grasp_plan} approach."
            )
            if not ctx.recovery.refresh_used:
                choices.insert(0, schema("compare", "If unsure, request one more visual comparison.",
                                         {"frame": frame, "source": letter}, ("frame", "source")))
            if ctx.requires_between:
                state.relations = {f"{k} between {a} and {b}": (k, [a, b])
                                   for k, (a, b) in between_candidates(ctx.visual_regions).items()}
                if not state.relations:
                    return messages, choices
                # The bracketing pair already identifies the comparison. Free-text
                # descriptions add no independent evidence to the relation check.
                fields = {k: fields[k] for k in required}
                fields["source"] = {"type": "string", "enum": list(state.relations)}
                prompt = ("Inspection complete. Call manipulate once to pick and place. "
                          "Match the two landmarks from the front image to the overhead letters. "
                          "Rear is up, front down, left stays left. Choose the exact relation. "
                          "The first letter is the object to pick. Read the end of the instruction "
                          "for the destination. It may be one of the two landmarks.")
                if state.place == "on_surface" and not confirm_place(ctx):
                    options = level_landings(ctx)
                    if not options:
                        return messages, choices
                    fields["destination"]["enum"] = options
                    prompt += (" Choose a level landing by its broad, low surface. "
                               "The rim of a deeper open object rises above the surface.")
                readings = {
                    k: (v["shape"], round(1000*v["height_m"]), v["window_px"])
                    for k, v in ctx.measured_candidates.items() if k in ctx.visual_regions
                    and "height_m" in v and "window_px" in v and v["shape"] != "occluded"
                }
                if readings:
                    prompt += f" Measured shape, height in mm, window in pixels: {readings}."
            edges = landing_edges(ctx)
            if edges:
                available = [k for k in fields["destination"]["enum"] if k not in edges]
                if not available:
                    return messages, choices
                fields["destination"]["enum"] = available
                prompt += (f" Narrow flat details beside broader patches at the same height: {edges}. "
                           "Choose the center of the intended landing. Use take_control to inspect "
                           "a narrow detail if needed.")
            if state.alternatives:
                fields["grasp"] = {"type": "string", "enum": sorted(
                    {g for options in state.alternatives.values() for g in options}
                )}
                required.append("grasp")
                prompt += f" Revise the approach using these measured choices: {state.alternatives}."
            measured = {k: v["shape"] for k, v in ctx.measured_candidates.items()
                        if v["shape"] not in ("occluded", "flat")}
            if state.pick == "top_rim":
                rims = [k for k, shape in measured.items() if shape == "raised ring"]
                prompt += (f" Raised rings measured at {rims}. For an open source check these first. "
                           "A circular pattern on a flat surface cannot be grasped by its rim.")
                if state.rejected_rims:
                    sources = [s for s in fields["source"]["enum"]
                               if s.split()[0] not in state.rejected_rims]
                    if not sources:
                        return messages, choices
                    fields["source"] = {"type": "string", "enum": sources}
                    prompt += f" No graspable wall at {sorted(state.rejected_rims)}."
                if fragments:
                    prompt += f" These small patches lie inside larger measured rims: {fragments}."
            if not ctx.requires_between and visible and len(visible) < len(ctx.visual_regions):
                prompt += (" Compare against a visible, distinct object. If there is only one "
                           "matching object, compare it with a clearly different item.")
            if confirm_place(ctx):
                fields["place"] = placement()
                required.append("place")
                prompt += (f" Measured shapes: {measured}. Choose place for the FINAL destination "
                           "letter. An inclined surface requires on_incline. A receptacle requires "
                           "inside_container. For a tall side grasp, on_incline lays the load across "
                           "the slope. Use direct control if it must stay upright.")
                if not ctx.requires_between:
                    prompt += " Describe the starting surface only in under_source."
                if state.slope:
                    prompt += f" Choose on_incline to keep {state.slope}, or change the destination."
                if state.small_receiver:
                    prompt += (f" {state.small_receiver} appears to be another small movable object. "
                               "Choose onto_object only for explicit stacking. Recheck the destination.")
            elif ctx.requires_container:
                rings = [k for k, shape in measured.items() if shape == "raised ring"]
                prompt += f" Place inside a receptacle. Measured raised rims: {rings}. Verify visually."
            if ctx.context_pixels and not ctx.requires_between:
                prompt += (" Compare exposed edges and patterns under each rival in the enlarged strip. "
                           "In under_source describe what the chosen object is currently resting on.")
            choices.insert(0, schema("manipulate", "Pick the source, lift and place it at the destination.",
                                     fields, required))
    if not prompt:
        return messages, schemas
    if state.last_correction:
        prompt += "\nPrevious outcome: " + state.last_correction
    summary = (
        f"Current frame {state.frame}. Actions left {ctx.recovery.remaining}, "
        f"depth reads {ctx.recovery.depth_left}, tokens {state.tokens}, "
        f"seconds {max(0, int(state.deadline-time.monotonic()))}. "
        "Choose one tool. Pinch and floor heights (m) "
        + json.dumps(ctx.grounding.heights, separators=(",", ":"))
    )
    # Keep the prompt itself stable across wall-clock measurements.
    brief = [{"role": "system", "content": intro+prompt}, *messages[1:]]
    note = {"type": "text", "text": summary}
    if brief[-1]["role"] == "user" and isinstance(brief[-1]["content"], list):
        brief[-1] = {**brief[-1], "content": [*brief[-1]["content"], note]}
    else:
        brief.append({"role": "user", "content": [note]})
    return brief, choices


async def redirect(ctx, args, read):
    """Bind a new support to each already verified load without closing again."""
    state = ctx.adaptive
    guard = state.monitor
    requested = args.get("destinations")
    if (set(args) != {"frame", "destinations"} or not isinstance(requested, dict)
            or not guard.loads or requested.keys() != guard.loads.keys()
            or guard.blocked not in ("destination moved", "destination visibility lost")):
        raise Interrupted("Supply one new overhead destination for every loaded arm")
    allowed = supports(ctx)
    if (any(not isinstance(v, str) or v not in allowed for v in requested.values())
            or len(set(requested.values())) != len(requested)):
        raise Interrupted(f"Choose distinct overhead destinations from {allowed}")
    ground = ctx.grounding
    pairs, starts, ends, lift, descend, closed = {}, {}, {}, {}, {}, {}
    # Validate the whole proposal before spending even one depth query. A
    # single wasted read can exhaust the allowance before the release check.
    for arm, load in guard.loads.items():
        current = ground.positions.get(arm)
        aperture = ground.grip.get(arm)
        grip = guard.latest.get((arm, "grip"))
        if (not current or aperture is None or abs(aperture-load.closure) > 0.08
                or not grip or grip.stamp != ground.generation or grip.state != "confirmed"):
            raise Interrupted("Grip must be reconfirmed before revising the delivery")
        starts[arm] = current
    for arm, load in guard.loads.items():
        current = starts[arm]
        support = ctx.paired_regions[requested[arm]]
        target = await read(support, 0.5)
        floor = ground.heights[arm]["floor_z_world_m"]
        if (not target or not -0.005 <= target[2]-floor <= 0.025
                or ((target[0]-current[0])**2+(target[1]-current[1])**2)**0.5 > 0.25):
            raise Interrupted("Remeasure a low reachable support")
        ends[arm] = [*target[:2], target[2]+0.55*load.height+0.009]
        descend[arm] = [*current[:2], floor+0.55*load.height]
        lift[arm] = [*current[:2], max(ends[arm][2], descend[arm][2])+load.height+0.035]
        pairs[arm] = load.source, support
        closed[arm] = load.closure
    for a in starts:
        for b, idle in ground.positions.items():
            if b != a and separate((starts[a], ends[a]), (idle, ends.get(b, idle))) < 0.14:
                raise Interrupted("Revised paths lack arm clearance")
    z = max(v[2] for v in lift.values())
    waypoints = {"lift": lift, "lower": ends, "descend": descend,
                 "transport": {k: [*v[:2], z] for k, v in ends.items()}}
    return pairs, waypoints, closed
