"""Short, guarded nonprehensile motions. All execution goes through the normal act guard."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from control.pose import quat_mul, quat_to_rotmat
from driver import coordinated, planning, stacking
from driver.adaptive import Interrupted
from driver.contact_view import MeasuredEdge
from driver.grounding import xyz

_DIRECTIONS = {"left": (0, -1), "right": (0, 1), "up": (-1, 0), "down": (1, 0)}


def line_motion(points, toward):
    """Orient the measured horizontal normal with the model's coarse overhead gesture."""
    if not isinstance(toward, str) or toward not in _DIRECTIONS:
        raise Interrupted("Choose a cardinal direction in the overhead view.")
    center, a, b = np.asarray(points, dtype=float)
    delta = b - a
    length = math.hypot(*delta[:2])
    if (not 0.022 <= length <= 0.22 or abs(delta[2]) > 0.012
            or np.linalg.norm((a+b)/2 - center) > 0.014):
        raise Interrupted("Line is discontinuous or not horizontal. Choose a different edge.")
    normal = np.array([-delta[1], delta[0], 0.0]) / length
    alignment = normal[:2] @ _DIRECTIONS[toward]
    if abs(alignment) < 0.40:
        raise Interrupted("Direction runs along this line. Check the overhead direction.")
    return center, normal * np.sign(alignment)


def _target(ground, arm, point):
    height = ground.heights.get(arm, {}).get("floor_z_world_m")
    if (height is None or not xyz(point) or not 0.024 <= point[2] - height <= 0.35
            or arm not in ground.positions):
        raise Interrupted("No raised, calibrated contact point.")
    return np.asarray(point, dtype=float)


async def _measure(ctx, read, camera, patch):
    if (ctx.recovery.depth_left or 0) < 1:
        raise Interrupted("No depth allowance for a contact check.")
    data = await read(ctx, camera, patch)
    point = coordinated.measured_point(data, ctx.grounding.step)
    if not point:
        raise Interrupted("Contact patch is occluded, uneven or stale. Select a visible surface.")
    return point


async def staging(ctx, read, arm, point, direction):
    """Measure the finger corridor and look for a raised obstruction above the push."""
    plane = ctx.grounding.heights[arm]["floor_z_world_m"]
    near = point - 0.030 * direction
    # Cover the entire entry up to the last 30 mm. The line itself is a
    # deliberate contact, so include it only in the guarded stroke.
    for margin in (0.065, 0.045, 0.030):
        start = point - margin * direction
        corridor = await planning.survey(ctx, read, start, near, plane=plane, radius=0.012, reserve=1)
        if corridor.peak is None:
            raise Interrupted(f"Unverified approach to line. {corridor.reason}")
        if corridor.peak <= point[2] - 0.018:
            break
    else:
        if getattr(ctx.adaptive, "agent_led", False):
            raise Interrupted(f"Approach blocked. At 30 mm standoff, measured "
                              f"{1000*(point[2]-corridor.peak):.1f} mm vertical clearance, "
                              "need 18 mm. Select a different point or approach.")
        raise Interrupted("No clear approach to the selected line.")
    # A shelf above the fingers can catch the palm even when the finger
    # corridor is empty. Lean the wrist back, keeping the same contact point.
    ahead = await planning.survey(ctx, read, point + 0.080 * direction,
                                  point + 0.210 * direction, plane=plane, radius=0.018)
    if ahead.peak is None:
        raise Interrupted(f"Unverified wrist clearance. {ahead.reason}")
    lean = math.radians(25) if ahead.peak > point[2] + 0.025 else 0.0
    ctx.log({"type": "stroke_staging", "standoff_m": margin, "approach_peak_m": corridor.peak,
             "forward_peak_m": ahead.peak, "wrist_lean_deg": math.degrees(lean)})
    return start, lean


@dataclass
class Stroke:
    ctx: object
    act: object
    arm: str
    point: np.ndarray
    lean: float = 0.0

    @property
    def hand(self):
        pos = xyz(self.ctx.grounding.positions.get(self.arm))
        if not pos:
            raise Interrupted("Hand pose lost")
        return np.asarray(pos)

    def align(self, direction):
        """Keep the fingers along a handle and the narrow side of the palm facing it."""
        ground = self.ctx.grounding
        q = ground.orientations.get(self.arm)
        spec = ground.limits[self.arm]
        cap = spec.get("max_delta_rot_rad")
        if (not isinstance(q, (tuple, list)) or len(q) != 4
                or not all(type(x) in (int, float) and math.isfinite(x) for x in q)
                or not math.isclose(math.hypot(*q), 1, abs_tol=0.001)
                or spec.get("orientation_lock") or type(cap) not in (int, float)
                or not math.isfinite(cap) or cap <= 0):
            raise Interrupted("Horizontal contact needs a measured, rotatable wrist.")
        # Either side of the closed fingers can lead. Prefer the nearer rotation.
        sign = 1 if quat_to_rotmat(q)[:, 0] @ direction >= 0 else -1
        desired = stacking.travel_frame([0]*3, direction*sign, None)
        if self.lean:
            sine = math.sin(self.lean / 2)
            tilt = [math.cos(self.lean / 2), direction[1]*sine, -direction[0]*sine, 0]
            desired = quat_mul(tilt, desired)
        return stacking.bounded_rotation(q, desired, min(0.32, cap))

    async def step(self, delta, phase, *, allow=False, rotation=None, sliding=False):
        ctx, ground = self.ctx, self.ctx.grounding
        bounds = np.minimum(ground.limits[self.arm]["max_delta_pos_m"], 0.04)
        commands = {a: {} for a in ground.limits}
        commands[self.arm] = {"delta_pos": np.clip(delta, -bounds, bounds).tolist(), "gripper": 1.0}
        if rotation is not None:
            commands[self.arm]["delta_quat"] = rotation
        feedback, done = await self.act(ctx, {"arms": commands}, phase=phase)
        if feedback.get("outcome") == "rejected":
            raise Interrupted("Stroke motion was rejected")
        proprio = feedback.get("proprio") or {}
        contacts = proprio.get("touching") or []
        if isinstance(contacts, dict):
            contacts = contacts.get(self.arm, [])
        def is_pad(part):
            return ("finger" in part.lower() and
                    (len(ground.limits) == 1 or part.startswith(self.arm + "_")))
        pads = [c for c in contacts if is_pad(c.get("part", ""))]
        parts = proprio.get("contact_parts_during_action") or []
        touched = bool(pads) or any(is_pad(part) for part in parts)
        ctx.log({"type": "stroke_feedback", "phase": phase, "arm": self.arm,
                 "ee": self.hand.tolist(), "touches": len(pads),
                 "contact_points": [c.get("point") for c in pads], "action_parts": parts})
        ctx.adaptive.monitor.mark(ctx, self.arm, "finger_contact", "confirmed" if pads else "absent",
                                  contacts=len(pads))
        if not done and (len(contacts) != len(pads) or any(not is_pad(part) for part in parts)
                         or (touched and not allow)):
            raise Interrupted("Unexpected contact. Withdraw before trying another stroke.")
        # Transient touch is useful for a slide. Dwell and release require live contact state.
        return done, touched if sliding else bool(pads)

    async def approach(self, target, clearance, direction=None):
        if np.linalg.norm(self.hand[:2]-target[:2]) > 0.65:
            raise Interrupted("Contact point outside local travel range")
        elevated = target.copy()
        elevated[2] += clearance
        previous = self.hand
        for _ in range(18):
            error = elevated - self.hand
            rotation = None if direction is None else self.align(direction)
            if (np.max(np.abs(error)) <= 0.005 and
                    (rotation is None or rotation[0] >= math.cos(0.035)) and
                    (self.ctx.grounding.grip.get(self.arm) or 0) >= 0.94):
                return False
            delta = error - 0.38 * (self.hand-previous)
            if self.hand[2] < elevated[2] - 0.02:
                delta[:2] = 0
            previous = self.hand
            done, _ = await self.step(delta, "reaching", rotation=rotation)
            if done:
                return True
        raise Interrupted("Approach did not converge. Reassess the visible target.")

    async def press(self):
        """Find first touch slowly, compress relative to touch, then withdraw on the same axis."""
        if math.dist(self.point[:2], self.hand[:2]) > 0.095:
            raise Interrupted("Selected wrist surface outside local approach")
        if await self.approach(self.point, 0.041):
            return True
        touch_z = None
        for _ in range(8):
            gap = self.hand[2] - self.point[2]
            if gap < 0.002:
                break
            dz = -min(0.012 if gap > 0.029 else 0.006, gap)
            done, pads = await self.step([0, 0, dz], "operating", allow=True)
            if done:
                return True
            if pads:
                touch_z = self.hand[2]
                break
        # Measure displacement from first touch. Limit further travel even under load.
        dwell = 0
        for _ in range(6 if touch_z is not None else 0):
            dz = float(np.clip(touch_z - 0.009 - self.hand[2], -0.006, 0.003))
            done, pads = await self.step([0, 0, dz], "operating", allow=True)
            if done:
                return True
            if not pads:
                dwell = 0
                break
            if touch_z - self.hand[2] >= 0.005:
                dwell += 1
                if dwell >= 4:
                    break
            else:
                dwell = 0
        surface = self.point[2] if touch_z is None else touch_z
        for _ in range(5):
            done, pads = await self.step([0, 0, 0.031], "operating", allow=True)
            if done:
                return True
            if not pads and self.hand[2] - surface >= 0.040:
                break
        else:
            raise Interrupted("Hand did not clear the pressed surface.")
        if touch_z is None:
            raise Interrupted("No contact at the measured surface. Hand withdrawn.")
        if dwell < 4:
            raise Interrupted("Pressed surface resisted. Check the result before continuing.")
        return False

    async def push(self, direction, read):
        approach, self.lean = await staging(self.ctx, read, self.arm, self.point, direction)
        if await self.approach(approach, 0.065, direction):
            return True
        for _ in range(6):
            error = approach - self.hand
            if np.linalg.norm(error) <= 0.006:
                break
            done, _ = await self.step(np.clip(error, -0.027, 0.027), "reaching",
                                      rotation=self.align(direction))
            if done:
                return True
        else:
            raise Interrupted("Cannot reach the contact height.")
        misses = stalled = 0
        touched = False
        for _ in range(22):
            travel = float((self.hand - self.point) @ direction)
            if travel >= 0.21 or (not touched and travel >= 0.022):
                break
            correction = self.point + travel*direction - self.hand
            if np.linalg.norm(correction) > 0.021:
                raise Interrupted("Lateral deviation during the stroke.")
            delta = (0.014 if travel < 0.01 else 0.018) * direction + correction
            previous = self.hand
            done, pads = await self.step(delta, "operating", allow=True, sliding=True)
            if done:
                return True
            touched |= bool(pads)
            misses = misses + 1 if touched and not pads else 0
            stalled = stalled + 1 if (self.hand - previous) @ direction < 0.002 else 0
            if misses >= 3 or stalled >= 2:
                break
        # Clear the face before returning the image for a new decision. A jam is
        # evidence against further pressure, never evidence of task success.
        for _ in range(2):
            done, pads = await self.step(-0.03 * direction, "operating", allow=True)
            if done:
                return True
        if pads:
            raise Interrupted("Hand still touching after backoff. Inspect before moving.")
        raise Interrupted("Stroke ended without completion. Hand withdrawn. Reassess the target.")


async def execute(ctx, name, args, act, read):
    state, ground = ctx.adaptive, ctx.grounding
    if state.monitor.loads or state.monitor.blocked or ctx.holding_likely:
        raise Interrupted("Contact strokes require a free hand and no pending load.")
    previous = ctx.direct_control
    ctx.direct_control = True
    try:
        if name == "press":
            order = args.get("order")
            if (set(args) != {"frame", "order"} or not isinstance(order, list)
                    or not 1 <= len(order) <= len(ground.limits)
                    or not all(isinstance(k, str) for k in order)):
                raise Interrupted("Supply an ordered list of current wrist letters.")
            plan = {}
            for label in order:
                feature = state.contacts.get(label)
                if not isinstance(feature, coordinated.Region):
                    raise Interrupted("Choose a current wrist surface.")
                arm = feature.camera.removesuffix("_eye_in_hand")
                if arm not in ground.limits or arm in plan:
                    raise Interrupted("Choose at most one visible surface per hand.")
                point = await _measure(ctx, read, feature.camera, feature.patch())
                plan[arm] = (feature, _target(ground, arm, point))
            for i, (arm, (feature, point)) in enumerate(plan.items()):
                if i:
                    # The waiting wrist must still see the selected surface after the first stroke.
                    current = await _measure(ctx, read, feature.camera, feature.patch())
                    if math.dist(current, point) > 0.006:
                        raise Interrupted("The next contact surface moved. Reinspect before proceeding.")
                    point = _target(ground, arm, current)
                if await Stroke(ctx, act, arm, point).press():
                    return "episode ended during contact sequence", True
            return "Stroke released. Inspect the new image before proceeding.", False
        key = args.get("target")
        edge = state.contacts.get(key) if isinstance(key, str) else None
        needs_arm = len(ground.limits) > 1
        fields = {"frame", "target", "toward"} | ({"arm"} if needs_arm else set())
        arm = args.get("arm") if needs_arm else next(iter(ground.limits))
        if (name != "push_line" or set(args) != fields or not isinstance(edge, MeasuredEdge)
                or edge.generation != ground.generation
                or not isinstance(arm, str) or arm not in ground.limits):
            raise Interrupted("Choose one visible line and a direction.")
        center, direction = line_motion(edge.anchors, args["toward"])
        point = _target(ground, arm, center.tolist())
        ctx.log({"type": "stroke_line", "point": point.tolist(), "direction": direction.tolist()})
        done = await Stroke(ctx, act, arm, point).push(direction, read)
        return "episode ended during a horizontal stroke", done
    finally:
        ctx.direct_control = previous
