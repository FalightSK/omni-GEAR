"""One exposure from a virtual parallel camera rail. No simulation step."""

import numpy as np


def render_slide(data, camera_id, right_mm, up_mm, render):
    origin = data.cam_xpos[camera_id].copy()
    axes = np.asarray(data.cam_xmat[camera_id]).reshape(3, 3)
    position = origin + (axes[:, 0] * right_mm + axes[:, 1] * up_mm) / 1000
    if not np.isfinite(position).all():
        raise ValueError("invalid_camera_pose")
    try:
        data.cam_xpos[camera_id] = position
        return render().copy(), position.tolist()
    finally:
        data.cam_xpos[camera_id] = origin
