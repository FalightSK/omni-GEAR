"""Side-gripped elongated objects on inclined supports. Public RGB-D and wrist feedback only."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from control.pose import is_unit_quat, quat_to_rotmat
from driver.grounding import xyz

MAX_ENTRY_SKEW = math.radians(25)


@dataclass(frozen=True)
class Laydown:
    target: tuple[float, float, float]
    along: tuple[float, float]
    slope_deg: float
    unload_m: float

    def turned(self, initial, actual):
        """A command is not evidence of rotation. Check the measured axis before release."""
        if not all(q is not None and len(q) == 4 and is_unit_quat(q) for q in (initial, actual)):
            return False
        axis = quat_to_rotmat(actual) @ quat_to_rotmat(initial).T[:, 2]
        return float(axis[:2] @ self.along) >= 0.8 and abs(axis[2]) < 0.55


def plan(sample, step, length, width, entry_yaw):
    """Fit the local support plane, rejecting lower shelves and steep discontinuities."""
    center = xyz(sample.get("center_3d"))
    if (not center or step is None or sample.get("step") != step or sample.get("camera") != "birdview"
            or sample.get("outcome") != "completed" or sample.get("center_on_robot") is not False
            or sample.get("closest_on_robot") is not False or not xyz([length, width, entry_yaw])
            or not 0 < 3 * width <= length):
        return None
    points = [xyz(p.get("xyz")) for p in sample.get("points", [])]
    if len(points) < 9 or not all(points):
        return None
    relative = np.asarray(points) - center
    surface = relative[np.abs(relative[:, 2]) <= 0.9*np.linalg.norm(relative[:, :2], axis=1) + 0.008]
    if len(surface) < max(9, 0.6*len(points)):
        return None
    design = np.column_stack([surface[:, :2], np.ones(len(surface))])
    coeff, _, rank, _ = np.linalg.lstsq(design, surface[:, 2], rcond=None)
    grade = float(np.linalg.norm(coeff[:2]))
    if (rank < 3 or not 0.2 <= grade <= 0.9 or abs(coeff[2]) > 0.008
            or np.max(np.abs(design @ coeff - surface[:, 2])) > 0.008):
        return None
    down = -coeff[:2]/grade
    along = np.array([down[1], -down[0]])
    approach = np.array([math.cos(entry_yaw), math.sin(entry_yaw)])
    if along @ approach < 0:
        along *= -1
    # Avoid twisting the jaws across the grasp. Within the fit uncertainty,
    # retain the original entry plane rather than chasing pixel noise.
    if along @ approach < math.cos(MAX_ENTRY_SKEW):
        return None
    if along @ approach > math.cos(math.radians(5)):
        along = approach
        normal = np.array([-along[1], along[0]])
        down = normal if normal @ down > 0 else -normal
    span = surface[:, :2] @ along
    run = surface[:, :2] @ down
    if (min(-min(span), max(span)) < 0.5*length or min(-min(run), max(run)) < 0.5*width):
        return None
    # A high pinch is offset from the middle of the load. Aim across the
    # grade, keeping the hand inside the measured downhill half of the patch.
    xy = center[:2] + 0.25*length*along + min(width/2, max(run)/2)*down
    return Laydown((*xy.tolist(), center[2]+2*width), tuple(along.tolist()),
                   math.degrees(math.atan(grade)), min(0.02, width/2))


def plan_entry(sample, step, length, width, staging, pinch):
    """Find compatible empty-hand entry and loaded rotation before either starts."""
    from driver.planning import entry_yaw

    original = plan(sample, step, length, width, entry_yaw(staging, pinch))
    offset = abs(staging[1] - pinch[1])
    if original or not offset:
        return staging, original
    # Preserve the full lateral standoff from an obstruction. Back up along
    # the entry axis within the usual approach envelope to reduce twisting.
    # Leave three degrees for wrist tracking error, then refit the actual plane.
    distance = min(0.055, offset / math.tan(MAX_ENTRY_SKEW - math.radians(3)))
    if distance <= pinch[0] - staging[0]:
        return staging, None
    earlier = (pinch[0] - distance, staging[1], staging[2])
    revised = plan(sample, step, length, width, entry_yaw(earlier, pinch))
    return (earlier, revised) if revised else (staging, None)


async def carry(ctx, plan, safe, act):
    """Turn while crossing at clearance. Stop on loss of feedback, obstruction or slip."""
    arm = next(iter(ctx.grounding.limits))
    limits = ctx.grounding.limits[arm]
    cap = min(0.3, limits.get("max_delta_rot_rad", 0))
    bounds = xyz(limits.get("max_delta_pos_m"))
    if cap <= 0 or not bounds or min(bounds) <= 0 or safe < plan.target[2]:
        return "insufficient motion range", False
    initial = ctx.current_quat
    angle = math.pi/2
    lowering = False
    for _ in range(14):
        if not ctx.holding_likely or not ctx.effect.carry_supported:
            return "grip evidence lost", False
        if (ctx.recovery.remaining or 0) <= 1:
            return "insufficient release budget", False
        step = min(angle, cap)
        target = plan.target if lowering else (*plan.target[:2], safe)
        delta = [round(max(-b, min(b, goal-cur)), 4)
                 for goal, cur, b in zip(target, ctx.current_ee_pos, bounds, strict=True)]
        # During the latter half of a loaded turn the wrist sweeps along the
        # contour. Reduce simultaneous translation there, then let it settle.
        if step > cap/2 and angle-step < math.pi/4:
            along = np.array(plan.along)
            travel = float(along @ delta[:2])
            excess = travel - max(-0.012, min(0.012, travel))
            for i in (0, 1):
                delta[i] = round(max(-bounds[i], min(bounds[i], float(delta[i] - excess*along[i]))), 4)
        if lowering:
            delta[:2] = [max(-0.012, min(0.012, d)) for d in delta[:2]]
        command = {"gripper": 1.0, "delta_pos": delta}
        if step:
            x, y = plan.along
            s = math.sin(step/2)
            command["delta_quat"] = [math.cos(step/2), -y*s, x*s, 0.0]
        reply, done = await act(ctx, {"arms": {arm: command}}, phase="lower" if lowering else "transport")
        if done:
            return "episode ended before release", True
        if reply.get("outcome") == "rejected" or reply.get("collision_or_blocked"):
            return "inclined carry blocked", False
        if ctx.precondition_warning:
            return ctx.precondition_warning, False
        angle -= step
        if angle > 0:
            continue
        pos = ctx.current_ee_pos
        if lowering and math.dist(pos, plan.target) < 0.015:
            if not ctx.holding_likely or not ctx.effect.carry_supported:
                return "grip evidence lost", False
            if not plan.turned(initial, ctx.current_quat):
                return "unconfirmed laydown angle", False
            return None, False
        if math.dist(pos[:2], plan.target[:2]) < 0.035:
            lowering = True
    return "inclined placement stalled", False
