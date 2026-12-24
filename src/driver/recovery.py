"""Bounded recovery decisions. These never issue actuator commands."""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field


@dataclass
class Recovery:
    remaining: int | None = None
    depth_left: int | None = None
    token_headroom: int | None = None
    failures: list = field(default_factory=list)
    events: Counter = field(default_factory=Counter)

    last_probe_step: int | None = None
    unchanged_queries: set = field(default_factory=set)
    refresh_used: bool = False
    stop_reason: str | None = None
    transfer_cost: int = 0
    rejected_at: int | None = None

    def reject_transfer(self, step):
        """Allow one corrected request on a snapshot without an endless retry loop."""
        if step is not None and step == self.rejected_at:
            self.stop_reason = "unresolved_selection"
            return True
        self.rejected_at = step
        return False

    @staticmethod
    def retreat_cost(vantage, current, bounds):
        """Minimum actions to recover the previous clear view after a blocked approach."""
        if not vantage:
            return 1
        steps = [1]
        for a, b, limit in zip(vantage, current, bounds or [0.05] * 3, strict=True):
            if a != b:
                if limit <= 0:
                    return math.inf
                steps.append(math.ceil(abs(a - b) / min(0.05, limit)))
        return max(steps)

    def fits(self, grasp, container, *, reserve=0):
        # Lower end of observed successful transfers, after the survey.
        minimum = (25 if container else 32) if grasp == "side" else (31 if container else 25)
        return self.remaining is None or self.remaining >= reserve + max(minimum, self.transfer_cost)

    def duplicate(self, step, name, args):
        if step != self.last_probe_step:
            self.unchanged_queries.clear()
            self.last_probe_step = step
        if name not in ("observe", "read_depth", "status"):
            return False
        region = args.get("region") or {}
        key = (name, str(args.get("camera")), str(args.get("candidate")),
               tuple(sorted((k, str(v)) for k, v in region.items())) if isinstance(region, dict) else ())
        if key in self.unchanged_queries:
            return True
        self.unchanged_queries.add(key)
        return False

    def update(self, budgets):
        for key, name in (("model_actions", "remaining"), ("depth_queries", "depth_left")):
            item = budgets.get(key) or {}
            if "limit" in item and "used" in item:
                setattr(self, name, max(0, item["limit"] - item["used"]))

    def failed_close(self, position, orientation):
        if position:
            self.failures.append((tuple(position), tuple(orientation or ())))
            del self.failures[:-4]

    def repeated(self, position, orientation):
        if not position:
            return False
        for prior, quat in self.failures:
            if math.dist(prior, position) > 0.003:
                continue
            if quat and orientation:
                dot = abs(sum(a * b for a, b in zip(quat, orientation, strict=True)))
                if dot < math.cos(math.radians(3) / 2):
                    continue
            return True
        return False

    def advice(self, reason):
        """Choose a next check without inventing a safe contact or release location."""
        instructions = {
            "occluded": "Use a different visible camera or move to a clear viewpoint before probing again.",
            "conflict": "Compare both crops. Re-identify the source and discard the inconsistent location.",
            "stalled": "Inspect contacts. Back out along the last clear approach before changing direction.",
            "empty": "Open and withdraw within bounds. Re-localize and change the contact point.",
            "slipped": "Stop transport. Locate the dropped object before another approach.",
            "source_stationary": "Possible wrong object. Inspect jaws and source before further transport.",
            "uncertain": "Verify motion from another view before continuing. Avoid blind contact.",
            "released_unverified": "Check status and inspect placement before retrying.",
            "source_displaced": "Check the task predicate and remaining distance before further contact.",
            "repeat": "Change position or orientation before another close at this failed pose.",
            "low_budget": "Check status and avoid a new grasp cycle. Keep any held object supported.",
            "duplicate": "Use the saved location or change viewpoint. Repeating this probe adds no evidence.",
        }
        if reason not in instructions:
            return None
        self.events[reason] += 1
        advice = instructions[reason]
        if self.remaining is not None and self.remaining <= 2:
            advice = instructions["low_budget"]
        if self.depth_left == 0:
            advice += " Depth exhausted. Use RGB and proprioception only."
        if self.token_headroom is not None and self.token_headroom <= 0:
            advice += " Another model request may not fit."
        return {"reason": reason, "next": advice, "actions_left": self.remaining}


def grasp_limit(hint, jaw_travel):
    """Explain the geometric precondition without choosing a target or an approach."""
    height = hint.get("height_span_m")
    if height is None or not math.isfinite(height):
        return "Height evidence missing."
    if height < .012:
        return (f"Measured Z span {height} m is below 0.012 m. A window entirely on one "
                "surface can hide its height. Check the boundary and adjacent support.")
    if height >= .25:
        return f"Measured Z span {height} m exceeds the grasp range (<0.25 m). Check mixed depths."
    if "pinch_z" not in hint:
        return "Missing pinch height."
    if hint.get("concave_rim"):
        return None if hint.get("contact_xyz") else "No measured wall contact point."
    width = hint.get("span_y_m")
    if width and jaw_travel is not None and width >= jaw_travel:
        return (f"Measured Y span {width} m meets or exceeds current jaw gap {jaw_travel} m. "
                "The gap is not maximum capacity. Check closure and whether the window "
                "includes unrelated surfaces. Cropping cannot make a physical object narrower.")
    return None


def grasp_scores(hint, jaw_travel, neighbors):
    """Rank existing approaches to ONE target. Sparse widths are lower bounds.

    The open hand closes along Y. Pitching about Y leaves the closing axis
    unchanged, so an oversized patch cannot be rescued by changing pitch.
    Neighbor offsets are in the target frame, aligned with the world axes.
    """
    if grasp_limit(hint, jaw_travel):
        return {}
    height = hint["height_span_m"]
    if hint.get("concave_rim"):
        return {"top": 1.0}
    width = hint.get("span_y_m")
    # A short body favors vertical entry. Greater aspect ratio favors a
    # lower side contact, unless another patch occupies the staging path.
    aspect = height / max(width or 0.05, 0.04)
    score = {"top": 1.0}
    if "mid_z" in hint and height * 0.58 >= 0.035:
        corridor = max(0.035, (jaw_travel or 0) / 2)
        blocked = any(-0.09 <= dx < 0 and abs(dy) < corridor and h >= height * 0.58
                      for dx, dy, h in neighbors)
        if not blocked:
            score["side"] = round(0.65 * height / 0.10 + 0.35 * aspect / 2, 4)
    return score
