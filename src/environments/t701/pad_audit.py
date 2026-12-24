"""Independent pad-goal scoring for a disposable T701 replay, never a policy input."""
import math

import numpy as np

SIDES = ("right", "left")


def assignments(spec):
    """Each single-cube request implicitly protects the other cube."""
    if spec == "exchange":
        return {0: 1, 1: 0}
    if spec == "matching":
        return {0: 0, 1: 1}
    if spec not in {f"{a}:{b}" for a in SIDES for b in SIDES}:
        raise ValueError("Use matching, exchange or cube:pad with right/left initial sides")
    a, b = spec.split(":")
    return {SIDES.index(a): SIDES.index(b)}


class PadAudit:
    def __init__(self, backend, spec):
        if len(backend._pad_pairs) != 2 or backend._disturbance:
            raise ValueError("Requires two fixed pads")
        self.spec = spec
        self.goal = assignments(spec)
        self.backend = backend
        self.pairs = backend._pad_pairs
        self.initial = self.centers()
        self.max_protected = 0.
        self.violation = None
        self.min_spacing = math.inf
        self.contacts = set()
        backend._pad_audit = self

    def centers(self):
        return np.array([self.backend._data.geom_xpos[c] for c, _, _ in self.pairs])

    def tick(self):
        b = self.backend
        d = b._data
        sites = [d.site_xpos[arm.site_id] for arm in b._arms.values()]
        self.min_spacing = min(self.min_spacing, math.dist(*sites))
        if self.min_spacing < .14:
            self.violation = self.violation or "hand_separation"
        self.contacts = {tuple(sorted((int(c.geom1), int(c.geom2)))) for c in d.contact if c.dist <= 0}
        for i, (cube, _, _) in enumerate(self.pairs):
            if i in self.goal:
                continue
            self.max_protected = max(self.max_protected, math.dist(self.initial[i], d.geom_xpos[cube]))
            if self.max_protected > .005 or self.held(cube):
                self.violation = self.violation or "protected_cube"
        for a, c in self.contacts:
            if a in b._robot_geom_ids and c in b._robot_geom_ids:
                self.violation = self.violation or "robot_collision"

    def held(self, cube):
        return any(tuple(sorted((cube, link))) in self.contacts for link in self.backend._robot_geom_ids)

    def failure(self):
        b = self.backend
        m, d = b._model, b._data
        if self.violation:
            return self.violation
        if not b._hands_open():
            return "hands_closed"
        for i, j in self.goal.items():
            cube, _, dof = self.pairs[i]
            pad = self.pairs[j][1]
            if self.held(cube):
                return "robot_contact"
            if any(math.dist(d.site_xpos[a.site_id], d.geom_xpos[cube]) < .065 for a in b._arms.values()):
                return "hands_not_withdrawn"
            if tuple(sorted((cube, pad))) not in self.contacts:
                return "missing_support"
            span = np.abs(d.geom_xmat[cube].reshape(3, 3)[:2]) @ m.geom_size[cube]
            if np.any(np.abs(d.geom_xpos[cube, :2]-d.geom_xpos[pad, :2])+span > m.geom_size[pad, :2]):
                return "overhang"
            if np.linalg.norm(d.qvel[dof:dof+3]) > .03 or np.linalg.norm(d.qvel[dof+3:dof+6]) > 1:
                return "not_at_rest"
        return None

    def finish(self):
        """Check the actual last pose first. The evaluator never releases or retracts for the agent."""
        b = self.backend
        d = b._data
        b._mj.mj_forward(b._model, d)
        self.tick()
        initial = self.centers()
        reason = self.failure()
        drift = 0.
        held = 0
        # Hold the final joint targets and gripper commands under the normal gravity compensation.
        joints = {k: d.ctrl[a.act_ids].copy() for k, a in b._arms.items()}
        gaps = {k: float(d.ctrl[a.grip_a_act]) for k, a in b._arms.items()}
        required = math.ceil(1 / b._model.opt.timestep)
        while not reason and held < required:
            b._apply_ctrl_and_bias(joints, gaps)
            b._mj.mj_step(b._model, d)
            b._mj.mj_forward(b._model, d)
            held += 1
            self.tick()
            drift = max(drift, *(math.dist(initial[i], d.geom_xpos[self.pairs[i][0]]) for i in self.goal))
            reason = "unstable" if drift > .005 else self.failure()
        return dict(goal=self.spec, passed=reason is None, reason=reason, hold_steps=held,
                    required_steps=required, max_drift_m=drift, min_hand_spacing_m=self.min_spacing,
                    max_protected_displacement_m=self.max_protected)
