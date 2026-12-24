"""Evaluator-only feasibility checks. Never exports scene geometry to the controller."""

import math

import numpy as np


def scene_ids(roots, robot_geoms):
    """A robot mount attached to world body zero does not own every world fixture."""
    robot = {int(roots[g]) for g in robot_geoms} - {0}
    return [g for g, root in enumerate(roots) if g not in robot_geoms and root not in robot]


def reset_envelope(model, data, robot_geoms, *, held_body=None):
    """Offline vertical bounds at reset or at an independently observed grasp."""
    import mujoco

    roots = model.body_rootid[model.geom_bodyid]
    free = {int(b) for b, kind in zip(model.jnt_bodyid, model.jnt_type, strict=True)
            if kind == mujoco.mjtJoint.mjJNT_FREE}
    groups = {b: [] for b in free}
    tops = []
    bottoms = []
    for g in scene_ids(roots, robot_geoms):
        root = int(roots[g])
        if not (model.geom_contype[g] or model.geom_conaffinity[g]):
            continue
        pos = data.geom_xpos[g]
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            if data.geom_xmat[g, 8] < 1 - 1e-10:
                raise ValueError("nonhorizontal plane")
            tops.append(float(pos[2]))
            continue
        radius = float(model.geom_rbound[g])
        if not np.isfinite(pos).all() or not 0 < radius < math.inf:
            raise ValueError("unbounded geometry")
        vertical = data.geom_xmat[g, 6:9]
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            height = box_support(vertical, model.geom_size[g])
        elif model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            r, half, _ = model.geom_size[g]
            height = r * math.hypot(*vertical[:2]) + half * abs(vertical[2])
        else:
            height = radius
        if not 0 < height < math.inf:
            raise ValueError("invalid vertical extent")
        if held_body is not None and root in free and (model.body(root).name or str(root)) == held_body:
            bottoms.append(float(pos[2] - height))
        else:
            tops.append(float(pos[2] + height))
        if root in groups:
            groups[root].append((pos, radius))
    if not tops or any(not group for group in groups.values()):
        raise ValueError("incomplete collision coverage")
    if any(model.body_rootid[b] in free and b not in free for b in model.jnt_bodyid):
        raise ValueError("articulated load")
    if held_body is not None:
        if not bottoms:
            raise ValueError("missing load geometry")
        return {"other_top_m": max(tops), "load_bottom_m": min(bottoms),
                "vertical_gap_m": min(bottoms) - max(tops)}
    return {"reset_top_m": max(tops), "free_bodies": len(groups),
            "diameter_bound_m": max((diameter(group) for group in groups.values()), default=None)}


def diameter(group):
    """Triangle inequality over every pair of collision spheres, including self pairs."""
    return max(math.dist(a, b) + r + s for a, r in group for b, s in group)


def box_support(vertical, half_sizes):
    """Maximum vertical projection, including every sign combination of the corners."""
    return sum(abs(v) * h for v, h in zip(vertical, half_sizes, strict=True))


def lift_margin(lift, obstacle_height, radius, angle_deg, slip, tracking, calibration, stopping):
    """Screen a floor-supported grasp under explicit hypothetical bounds, never authorize motion.

    Every point initially above the floor rises by the measured translation less
    the worst rotational chord, relative slip, and the three execution margins.
    The rotation bound must cover the entire move for a swept-path claim.
    """
    values = (lift, obstacle_height, radius, angle_deg, slip, tracking, calibration, stopping)
    if (not all(math.isfinite(x) for x in values) or not 0 <= angle_deg <= 180
            or obstacle_height < 0 or min(radius, slip, tracking, calibration, stopping) <= 0):
        raise ValueError("missing or invalid lift bounds")
    chord = 2 * radius * math.sin(math.radians(angle_deg) / 2)
    return lift - obstacle_height - chord - slip - tracking - calibration - stopping
