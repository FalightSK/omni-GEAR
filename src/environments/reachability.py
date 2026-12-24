"""Local, fixed-orientation IK probes. No scene contacts or simulator stepping."""
import math

import numpy as np


def probe(model, live, site, joints, target_xyz):
    import mujoco as mj

    # Use only the robot chain and current encoder readings. Never forward the live data.
    data = mj.MjData(model)
    ids = np.asarray(joints, dtype=int)
    q = model.jnt_qposadr[ids]
    dofs = model.jnt_dofadr[ids]
    if not np.all(model.jnt_type[ids] == mj.mjtJoint.mjJNT_HINGE):
        return {"outcome": "unsupported"}
    data.qpos[:] = live.qpos
    body = model.site_bodyid[site]
    lo, hi = model.jnt_range[ids].T.copy()
    lo[~model.jnt_limited[ids].astype(bool)] = -np.inf
    hi[~model.jnt_limited[ids].astype(bool)] = np.inf
    jp, jr = np.zeros((2, 3, model.nv))
    local_rotation = np.empty(9)
    mj.mju_quat2Mat(local_rotation, model.site_quat[site])

    def pose():
        mj.mj_kinematics(model, data)
        rotation = data.xmat[body].reshape(3, 3)
        return (data.xpos[body] + rotation @ model.site_pos[site],
                rotation @ local_rotation.reshape(3, 3))

    start, fixed = pose()
    goal = np.asarray(target_xyz, dtype=float)
    count = min(24, max(1, math.ceil(np.linalg.norm(goal-start)/.025)))
    first_miss = None
    for i in range(1, count+1):
        desired = start + (goal-start)*(i/count)
        for iteration in range(33):
            pos, rot = pose()
            error = desired - pos
            angle = math.acos(float(np.clip((np.trace(fixed @ rot.T)-1)/2, -1, 1)))
            if iteration == 32 or (np.linalg.norm(error) < .0005 and angle < .003):
                break
            mj.mj_comPos(model, data)
            mj.mj_jac(model, data, jp, jr, pos, body)
            jac = np.vstack((jp[:, dofs], jr[:, dofs]))
            residual = np.r_[error, np.cross(rot.T, fixed.T).sum(axis=0)*.5]
            # A saturated wrist cannot contribute motion farther into its stop.
            # Re-solve with those columns disabled so the other joints can compensate.
            for _ in range(len(ids)+1):
                step = jac.T @ np.linalg.solve(jac @ jac.T + .002*np.eye(6), residual)
                blocked = (((data.qpos[q] >= hi-1e-7) & (step > 0))
                           | ((data.qpos[q] <= lo+1e-7) & (step < 0)))
                if not blocked.any():
                    break
                jac[:, blocked] = 0
            data.qpos[q] = np.clip(data.qpos[q]+step/max(1., np.max(np.abs(step))/.12), lo, hi)
        distance = float(np.linalg.norm(error))
        confirmed = distance <= .005 and angle <= .035
        if not confirmed and first_miss is None:
            first_miss = desired.round(5).tolist()

    margin = np.minimum(data.qpos[q]-lo, hi-data.qpos[q])
    return dict(outcome="completed", reachable=True if confirmed else None,
                reason="ik_solution" if confirmed else "local_ik_inconclusive",
                start_xyz=start.round(5).tolist(), solved_xyz=pos.round(5).tolist(),
                position_error_m=round(distance, 5), orientation_error_rad=round(angle, 5),
                near_joint_limit=bool(np.any(margin < .01)), samples=count,
                first_unconfirmed_xyz=first_miss, collision_checked=False)
