"""Observable effects with explicit time, uncertainty and interruption.

The evaluator can terminate an episode at any instant. That fact by itself
provides no evidence of release, support, semantic identity or stability.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from driver import coordinated
from driver.grounding import xyz


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def supported(surface, support, height, tolerance, span):
    """Check the measured top height and footprint against a selected support."""
    if (not xyz(surface) or not xyz(support) or not all(finite(v) and v > 0 for v in (height, tolerance))
            or not isinstance(span, (tuple, list)) or len(span) != 2
            or not all(finite(v) and v > 0 for v in span)):
        return "uncertain"
    error = abs(surface[2] - support[2] - height)
    if error > tolerance or any(abs(surface[i]-support[i]) > span[i] for i in range(2)):
        return "contradicted"
    return "confirmed"


def location(reference, regions):
    """Classify an already selected support without choosing a replacement."""
    x, y, w, h = reference.box
    distances = []
    for region in regions:
        if region.camera != reference.camera or coordinated._hue_gap(reference.hue, region.hue) > 13:
            continue
        u, v, a, b = region.box
        # Both axes can look plausible while the overall footprint halves.
        # Apply the same scale tolerance to the area in this fixed view.
        if not (0.65*w <= a <= 1.35*w and 0.65*h <= b <= 1.35*h
                and 0.65*w*h <= a*b <= 1.35*w*h):
            continue
        distances.append(math.hypot((u-x+(a-w)*0.5)/w, (v-y+(b-h)*0.5)/h))
    if len(distances) != 1:
        return "uncertain", None
    displacement = round(distances[0], 3)
    if displacement <= 0.16:
        return "confirmed", displacement
    return ("contradicted" if displacement >= 0.25 else "uncertain"), displacement


@dataclass
class Reading:
    state: str
    stamp: int
    evidence: dict
    count: int = 1

    def report(self, now):
        return {"state": self.state, "age": now-self.stamp,
                "consecutive": self.count, **self.evidence}


@dataclass
class Load:
    source: coordinated.Region
    target: coordinated.Region
    closure: float
    height: float
    contacts: dict


@dataclass
class Monitor:
    latest: dict = field(default_factory=dict)
    loads: dict[str, Load] = field(default_factory=dict)
    blocked: str | None = None
    pending: dict = field(default_factory=dict)
    previous: dict = field(default_factory=dict)
    stall: dict = field(default_factory=dict)

    def mark(self, ctx, arm, effect, state, **evidence):
        stamp = ctx.grounding.generation
        key = (arm, effect)
        last = self.latest.get(key)
        value = Reading(state, stamp, evidence)
        if last and last.state == state and 0 <= stamp-last.stamp <= 1:
            value.count = last.count + int(stamp != last.stamp)
        self.latest[key] = value
        if not last or last.state != state or effect in {"lift", "release", "persistence"}:
            ctx.log({"type": "effect_observation", "arm": arm, "effect": effect,
                     "generation": stamp, "step": ctx.grounding.step, **value.report(stamp)})

    def snapshot(self, generation):
        return {arm: {label: record.report(generation) for (a, label), record in self.latest.items()
                      if a == arm} for arm, _ in self.latest}

    def stop(self, ctx, reason):
        if self.blocked is None:
            self.blocked = reason
            ctx.log({"type": "safety_stop", "step": ctx.grounding.step, "reason": reason,
                     "evidence": self.snapshot(ctx.grounding.generation)})

    def verify_destinations(self, ctx, *, required):
        if not self.loads:
            return
        image = ctx.grounding.images.get("birdview")
        visible = coordinated.regions("birdview", coordinated._rgb(image)) if image else []
        for arm, load in self.loads.items():
            state, shift = location(load.target, visible)
            if required or state != "uncertain":
                self.mark(ctx, arm, "destination", state, shift_widths=shift)
            if state == "contradicted":
                self.stop(ctx, "destination moved")
            elif state == "uncertain" and required:
                self.stop(ctx, "destination visibility lost")

    def lifted(self, ctx, pairs, plan, checks, dependent):
        # Stacked transfers report both the previous and the new lift.
        for arm, check in checks.items():
            if arm not in self.pending:
                continue
            if (not check.get("wrist_match") or not finite(check.get("closure"))
                    or check.get("lift_m", 0) < 0.025):
                self.mark(ctx, arm, "lift", "uncertain", **check)
                self.stop(ctx, "relative lift unconfirmed")
                continue
            self.mark(ctx, arm, "lift", "confirmed", **check)
            self.pending.pop(arm)
            if dependent:
                height = plan.picks[arm].height
            else:
                floor = ctx.grounding.heights[arm]["floor_z_world_m"]
                height = (plan["descend"][arm][2]-floor)/0.55
            self.loads[arm] = Load(*pairs[arm], check["closure"], height, dict(check))
            self.mark(ctx, arm, "grip", "confirmed", ratio=check["closure"])
        self.verify_destinations(ctx, required=True)

    def empty_reset(self, ctx, phase, commands):
        """Only an explicit stationary open after a freshly observed empty closure."""
        policy = getattr(ctx, "adaptive", None)
        ground = ctx.grounding
        if (self.blocked not in {"empty", "slipped"} or phase is not None
                or not getattr(policy, "agent_led", False) or policy.cancelled
                or policy.generation != ground.generation or not ctx.direct_control
                or ctx.holding_likely or self.loads or self.pending
                or len(ground.limits) != 1 or commands.keys() != ground.limits.keys()):
            return False
        arm, cmd = next(iter(commands.items()))
        grip = self.latest.get((arm, "grip"))
        obs = ctx.last_act_observation
        ratio = ground.grip.get(arm)
        return bool(grip and grip.state == "contradicted" and grip.stamp == ground.generation
                    and grip.evidence.get("reason") == self.blocked
                    and type(ground.step) is int and obs.get("step") == ground.step
                    and isinstance(ground.contacts, list)
                    and all(p in ("left_finger", "right_finger") for p in ground.contacts)
                    and obs.get("proprio", {}).get("touching") == []
                    and finite(ratio) and .965 <= ratio <= 1
                    and cmd.keys() <= {"delta_pos", "gripper"} and finite(cmd.get("gripper"))
                    and cmd["gripper"] == 0 and cmd.get("delta_pos", [0, 0, 0]) == [0, 0, 0])

    def confirm_empty_reset(self, ctx, previous_step):
        ground = ctx.grounding
        arm, = ground.limits
        ratio = ground.grip.get(arm)
        if (type(ground.step) is int and ground.step > previous_step and ground.contacts == []
                and ctx.last_act_observation.get("proprio", {}).get("touching") == []
                and finite(ratio) and 0 <= ratio <= .15):
            self.mark(ctx, arm, "release", "confirmed", ratio=ratio)
            ctx.log({"type": "empty_hand_reset", "step": ground.step, "previous_stop": self.blocked})
            self.blocked = None

    def before(self, ctx, phase, commands):
        if self.blocked:
            if self.empty_reset(ctx, phase, commands):
                return None
            # Explicit open or upward retreat remains available after a
            # cancelled goal and fresh observation. No horizontal transport.
            policy = getattr(ctx, "adaptive", None)
            if (phase is None and getattr(policy, "manual", False) and not policy.cancelled
                    and policy.generation == ctx.grounding.generation and not self.loads
                    and all(self.recovery_command(cmd) for cmd in commands.values())):
                return None
            return self.blocked
        if self.loads and phase in {"transport", "lower"}:
            for arm in self.loads:
                grip = self.latest.get((arm, "grip"))
                if not grip or grip.stamp != ctx.grounding.generation or grip.state != "confirmed":
                    self.stop(ctx, "expired grip evidence")
                if commands.get(arm, {}).get("gripper") != 1.0:
                    self.stop(ctx, "missing grip during transport")
        return self.blocked

    @staticmethod
    def recovery_command(cmd):
        delta = xyz(cmd.get("delta_pos", [0, 0, 0]))
        return (delta is not None and delta[0] == delta[1] == 0 and delta[2] >= 0
                and "delta_quat" not in cmd and cmd.get("gripper", 0) == 0)

    def motion(self, ctx, phase, commands, done):
        ground = ctx.grounding
        for arm, cmd in commands.items():
            ratio = ground.grip.get(arm)
            if phase in {"close", "grasp"} and cmd.get("gripper") == 1:
                if finite(ratio) and ratio >= 0.965:
                    self.mark(ctx, arm, "closure", "contradicted", ratio=ratio)
                else:
                    self.mark(ctx, arm, "closure", "uncertain", ratio=ratio)
            if arm in self.loads:
                load = self.loads[arm]
                if cmd.get("gripper") == 0:
                    opened = finite(ratio) and 0 <= ratio <= 0.15
                    self.mark(ctx, arm, "release", "confirmed" if opened else "uncertain", ratio=ratio)
                    if opened:
                        self.loads.pop(arm)
                else:
                    visible = coordinated.wrist_patch(ground.images.get(load.source.camera), load.source)
                    if not finite(ratio) or not visible:
                        status = "uncertain"
                    elif abs(ratio-load.closure) > 0.10 or not 0.12 < ratio < 0.94:
                        status = "contradicted"
                    else:
                        status = "confirmed"
                    self.mark(ctx, arm, "grip", status, ratio=ratio, wrist_visible=bool(visible))
                    if status != "confirmed":
                        self.stop(ctx, "slip or loss of grip evidence")
            elif not ctx.direct_control and ctx.effect.intent == "transport":
                if ctx.effect.carry_supported:
                    if (arm, "lift") not in self.latest:
                        self.mark(ctx, arm, "lift", "confirmed", method=ctx.effect.state)
                    self.mark(ctx, arm, "grip", "confirmed", ratio=ratio)
                elif ctx.effect.state in {"source_stationary", "slipped", "empty"}:
                    self.mark(ctx, arm, "grip", "contradicted", reason=ctx.effect.state)
                    self.stop(ctx, ctx.effect.state)
                elif phase == "transport" and ctx.effect.state == "uncertain":
                    self.mark(ctx, arm, "grip", "uncertain", ratio=ratio)
                elif phase == "release":
                    opened = finite(ratio) and ratio <= 0.15
                    self.mark(ctx, arm, "release", "confirmed" if opened else "uncertain", ratio=ratio)
            measured = ground.positions.get(arm)
            last = self.previous.get(arm)
            proposed = xyz(cmd.get("delta_pos"))
            if (phase in {"transport", "position"} and last and measured and proposed
                    and math.hypot(*proposed) > 0.015 and math.dist(last, measured) < 0.0015):
                self.stall[arm] = self.stall.get(arm, 0) + 1
                if self.stall[arm] >= 3:
                    self.mark(ctx, arm, "progress", "contradicted",
                              requested=proposed, measured_m=round(math.dist(last, measured), 6))
                    self.stop(ctx, "repeated motion stall")
            else:
                self.stall[arm] = 0
            self.previous[arm] = measured
        if not done and phase == "transport" and self.loads:
            # Placement may occlude the target. Displacement evidence still
            # interrupts the servo, even after entry into the final segment.
            self.verify_destinations(ctx, required=False)
        if done:
            self.terminal(ctx)

    def terminal(self, ctx):
        for arm in ctx.grounding.limits:
            released = self.latest.get((arm, "release"))
            if not released or released.state != "confirmed":
                self.mark(ctx, arm, "release", "uncertain", reason="ended before opening verified")
            if (arm, "persistence") not in self.latest:
                self.mark(ctx, arm, "persistence", "uncertain", reason="insufficient observations")

    def settled(self, ctx, arm, surface, support, height, allowance):
        result = supported(surface, support, height, 0.008, allowance)
        self.mark(ctx, arm, "support", result, observed=surface, expected_z=round(support[2]+height, 4))
        current = self.latest[(arm, "support")]
        released = self.latest.get((arm, "release"))
        stable = (released and released.state == "confirmed" and current.state == "confirmed"
                  and current.count >= 2 and current.stamp > released.stamp)
        self.mark(ctx, arm, "persistence", "confirmed" if stable else (
            "contradicted" if result == "contradicted" else "uncertain"
        ))
