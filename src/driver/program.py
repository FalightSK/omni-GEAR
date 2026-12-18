"""Check model-selected object dependencies before commanding either hand."""

from __future__ import annotations

from dataclasses import dataclass

from driver.adaptive import FRAME, Interrupted, schema

PICKS = ("top_rim", "top_label", "top", "side")
PLACES = ("inside_container", "on_surface", "on_incline", "onto_object")


def placement():
    return {"type": "string", "enum": list(PLACES),
            "description": "Final destination only. Into a receptacle, onto a level surface, "
                           "onto a slope, or explicitly stack on another movable item."}


def plan_tools(arms):
    single = len(arms) == 1
    letter = {"type": "string", "pattern": "^[A-Z]$"}
    style = {"type": "string", "enum": ["top", "side"] if single else ["top"]}
    op = {
        "type": "object", "additionalProperties": False, "required": ["op", "arm", "region"],
        "properties": {
            "op": {"type": "string", "enum": ["pick", "place"]},
            "arm": {"type": "string", "enum": list(arms)},
            "region": {**letter, "description": "Pick source or place support. Use the earlier "
                       "source letter to place on top of a moved object."},
        },
    }
    fields = {"frame": FRAME, "steps": {"type": "array", "minItems": 2,
              "maxItems": 2*len(arms), "items": op}}
    extra = []
    if single:
        extra.append(schema(
            "inspect_scene", "Measure candidates before picking. May move the empty hand for visibility.",
            {"frame": FRAME, "place": placement(),
             "pick": {"type": "string", "enum": list(PICKS),
                      "description": "Source only. Pinch an open rim from above, inspect a thin label "
                                     "from above, grasp a solid from above or grip a tall item sideways."},
             "between": {"type": "boolean", "description": "The source is between two other objects"}},
            ("frame", "place", "pick", "between")
        ))
        fields.update({
            "grasp": style, "cue": {"type": "string"}, "alternative": letter,
            "contrast": {"type": "string"}, "support_cue": {"type": "string"},
            "between": {"type": "array", "items": letter, "minItems": 2, "maxItems": 2},
            "inclined": {"type": "boolean"}, "uncertain": {"type": "boolean"},
        })
    extra.append(schema(
        "manipulate",
        "Give explicit pick and place operations in the order required. Pick closes and checks a lift. "
        "Place carries, lowers and opens. Two picks before either place authorize synchronized movement. "
        "Pick, place, pick, place requires the first release before the second grasp.",
        fields, ("frame", "steps")
    ))
    return extra


@dataclass(frozen=True)
class Link:
    arm: str
    source: str
    support: str


@dataclass(frozen=True)
class Program:
    links: tuple[Link, ...]
    simultaneous: bool
    dependency: bool

    @classmethod
    def parse(cls, ctx, args):
        arms = ctx.grounding.limits
        dual = len(arms) == 2
        fields = {"frame", "steps"}
        if not dual:
            fields.update(("cue", "alternative", "contrast", "support_cue", "between",
                           "inclined", "uncertain", "grasp"))
            for key in ("cue", "alternative", "contrast", "support_cue"):
                if key in args and (not isinstance(args[key], str) or len(args[key]) > 512):
                    raise Interrupted("Invalid evidence")
            if ("between" in args and (not isinstance(args["between"], list) or len(args["between"]) != 2
                    or not all(isinstance(k, str) and k in ctx.visual_regions for k in args["between"]))):
                raise Interrupted("Unknown landmarks")
            if any(type(args[k]) is not bool for k in ("uncertain", "inclined") if k in args):
                raise Interrupted("Invalid evidence flag")
            if args.get("grasp", "top") not in ("top", "side"):
                raise Interrupted("Unknown approach")
        steps = args.get("steps")
        if (args.keys() - fields or not isinstance(steps, list)
                or len(steps) not in (2, 4) or len(steps) > 2*len(arms)):
            raise Interrupted("Specify a pick and a place for every participating arm")
        index = ctx.paired_regions if dual else ctx.visual_regions
        holding, sources, completed = {}, {}, {}
        simultaneous = dependency = False
        for item in steps:
            if not isinstance(item, dict) or set(item) != {"op", "arm", "region"}:
                raise Interrupted("Each operation needs op, arm and region")
            arm, op, region = item["arm"], item["op"], item["region"]
            if (not isinstance(arm, str) or arm not in arms
                    or not isinstance(region, str) or region not in index):
                raise Interrupted("Unknown arm or expired letter")
            if op == "pick":
                if arm in sources or region in sources.values():
                    raise Interrupted("Duplicate arm or source")
                if dual and index[region].camera != f"{arm}_eye_in_hand":
                    raise Interrupted("Use the source letter from the chosen wrist")
                simultaneous = bool(holding)
                holding[arm] = sources[arm] = region
            elif op == "place":
                if arm not in holding or region == holding[arm]:
                    raise Interrupted("Place requires a picked object and a distinct support")
                if region in sources.values():
                    if simultaneous or region in holding.values():
                        raise Interrupted("Support must be released first. Reorder the operations.")
                    dependency = True
                elif dual and index[region].camera != "birdview":
                    raise Interrupted("Use an overhead support or a source released earlier")
                completed[arm] = region
                holding.pop(arm)
            else:
                raise Interrupted("Unknown operation")
        if holding:
            raise Interrupted("Unresolved grasp")
        return cls(tuple(Link(arm, src, completed[arm]) for arm, src in sources.items()),
                   simultaneous, dependency)

    def pairs(self, regions):
        # The first destination is the search area for the released object.
        # Execution must remeasure that object before using it as a support.
        return {link.arm: (regions[link.source], regions[self.links[0].support
                          if self.dependency else link.support]) for link in self.links}

    def schedule(self):
        groups = ([tuple(link.arm for link in self.links)] if self.simultaneous else
                  [(link.arm,) for link in self.links])
        return tuple((op, group) for group in groups for op in ("pick", "place"))


def inspection(ctx, args):
    if (set(args) != {"frame", "pick", "place", "between"}
            or args.get("pick") not in PICKS or args.get("place") not in PLACES
            or type(args["between"]) is not bool):
        raise Interrupted("Choose how to pick the source and where to place it.")
    if ctx.holding_likely or ctx.actions or ctx.grasp_plan:
        raise Interrupted("Initial inspection already complete. Use observe or a direct action.")
    ctx.requires_between = args["between"]
    ctx.adaptive.pick = args["pick"]
    ctx.adaptive.place = args["place"]
    # A lateral approach needs a clear overhead view of the top and the side.
    # The receiving shape is identified after this survey, before contact.
    lateral = args["pick"] == "side"
    ctx.requires_container = not lateral and args["place"] == "inside_container"
    return {"grasp": "side" if lateral else "top",
            "inclined": not lateral and args["place"] == "on_incline",
            "inspect_thin": args["pick"] == "top_label"}
