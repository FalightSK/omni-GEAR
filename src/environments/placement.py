"""Read-only MuJoCo measurements for the offline evaluator. Never sent over MCP."""

import numpy as np


def placement_snapshot(model, data, robot_geoms):
    """Measure all free bodies, including contacts carrying upward load.

    Read the existing state without mj_forward. Recomputing the constraint
    solver here could change the following integration step.
    """
    import mujoco

    free = {int(body) for body, kind in zip(model.jnt_bodyid, model.jnt_type, strict=True)
            if kind == mujoco.mjtJoint.mjJNT_FREE}
    bodies = {}
    for body in sorted(free):
        name = model.body(body).name or str(body)
        bodies[name] = {
            "xyz": data.xpos[body].tolist(),
            "quat": data.xquat[body].tolist(),
            "robot_contact": False,
            "supports": [],
        }
    force = np.zeros(6)
    for index in range(data.ncon):
        contact = data.contact[index]
        a, b = int(contact.geom1), int(contact.geom2)
        for obj, other, sign in ((a, b, -1), (b, a, 1)):
            body = int(model.body_rootid[model.geom_bodyid[obj]])
            if body not in free:
                continue
            stats = bodies[model.body(body).name or str(body)]
            if other in robot_geoms:
                stats["robot_contact"] = True
                continue
            other_body = int(model.geom_bodyid[other])
            if int(model.body_rootid[other_body]) == body or contact.efc_address < 0:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            # Normal points from geom1 to geom2. Exclude a side brush or
            # a non-load-bearing proximity contact from support evidence.
            if sign * float(contact.frame[2]) < 0.3 or force[0] <= 0.001:
                continue
            name = model.body(other_body).name or str(other_body)
            if name not in stats["supports"]:
                stats["supports"].append(name)
    # Exclude finger aperture joints along with the rest of the robot tree.
    roots = {int(model.body_rootid[model.geom_bodyid[g]]) for g in robot_geoms}
    slides = {str(i): float(data.qpos[model.jnt_qposadr[i]])
              for i, kind in enumerate(model.jnt_type)
              if kind == mujoco.mjtJoint.mjJNT_SLIDE
              and int(model.body_rootid[model.jnt_bodyid[i]]) not in roots}
    touching = any(c.dist <= 0 and ((int(c.geom1) in robot_geoms) != (int(c.geom2) in robot_geoms))
                   for c in data.contact)
    return {"seconds": float(data.time), "bodies": bodies, "slides": slides,
            "robot_contact": touching}
