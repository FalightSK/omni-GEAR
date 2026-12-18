# omnitec-bot in MuJoCo (`--env omnitec_mujoco`)

The omnitec-bot scenes from GPT-Gear-IsaacSim (two 5-DoF SO-101 arms, a table, the stack and
boxinbox tasks) rebuilt in MuJoCo. It is the same robot and the same tasks as
[`--env isaacsim`](isaacsim.md), but runs in one process: no ROS, no separate sim, no bridge.

## Architecture

```
pai run / drive / codex_drive  →  MCP server  →  Session  →  OmnitecMujocoBackend
                                                               │  (IsaacSimRosBackend logic)
                                                               ▼
                                                     OmnitecMujocoSim (MuJoCo, in-process)
```

- `src/environments/omnitec_mujoco/sim.py` builds the world from the omnitec-bot URDF and meshes
  and `gptgear_isaacsim.layout`: table, 4 cm boxes, the open-top tray, the scene camera and both
  wrist cameras (same poses and fields of view as the Isaac scene). It answers the same calls as
  the Isaac ROS client (reset, joints, command, wait, images, object poses, camera info) and the
  depth client. Physics advances only inside those calls.
- `src/environments/omnitec_mujoco/backend.py` subclasses the Isaac backend, so IK, the arm-plane
  yaw, the position-first retry, the joint bias, the gripper ratio, the success rules and
  `read_depth` are shared code. The subclass changes only the simulator-specific parts:
  - waits step the physics;
  - `--live` gets frames during each move (every 0.1 sim s), not only after it;
  - `read_depth` on_robot flags come from MuJoCo segmentation (`on_robot_source: segmentation`),
    not the Isaac link-distance estimate.
- The world frame is the robot base frame (table top at z = -0.01), so object poses, camera poses
  and proprio are in `robot_base` as in Isaac.

## Run

Conda env `mujoco_omnitec` (Python 3.12, `mujoco` ≥ 3.2, `scipy`, omni-GEAR):

```bash
conda create -n mujoco_omnitec python=3.12 -y
~/miniconda3/envs/mujoco_omnitec/bin/python -m pip install "mujoco>=3.2" scipy -e '.[dev]'
```

```bash
export MUJOCO_GL=egl
PY=~/miniconda3/envs/mujoco_omnitec/bin/python
$PY -m cli.main run --env omnitec_mujoco --task omnitec_mujoco_stackbox --out-dir outputs/<new-dir> --seed 0
$PY -m cli.main drive --env omnitec_mujoco --task omnitec_mujoco_boxinbox --out-dir outputs/<new-dir> --seed 0
```

The `pai` env has no MuJoCo. To drive from there, serve it over the usual bridge:
`$PY -m cli.main sim-serve --env omnitec_mujoco --task omnitec_mujoco_stackbox --port 8795`, then
`pai run --remote-url http://127.0.0.1:8795 ...`.

## Tasks

| Task | Scene | Same as |
|---|---|---|
| `omnitec_mujoco_stackbox` | red and blue boxes | `isaacsim_stackbox` (`gptgear_stackbox`) |
| `omnitec_mujoco_boxinbox` | red and green boxes, tray | `isaacsim_boxinbox` (`gptgear_boxinbox`) |

A seed gives the same layout, working arm and instruction as in Isaac Sim.

## Physics

The robot comes from the URDF: visual meshes are drawn, and the URDF collision meshes are used as
convex hulls, hidden. Contacts are excluded between the welded base and each shoulder, and
between the two fingers of one gripper, because their hulls overlap where the real parts nest.
Links are gravity-compensated, with position servos on every joint (`sim.physics` in
`configs/environments/omnitec_mujoco.yaml`). The grip is capped at the URDF servo effort
(2.94 Nm).

Contacts are MuJoCo's, not PhysX's, so grasps differ in detail. In the scripted check, the box
slips about 1 cm in the grip while being carried.

## Checks (no model)

- `tests/sim/test_omnitec_mujoco.py` covers:
  - scripted stacking on seeds 0, 25 and 31 (front, centre and centre_side layouts)
  - scripted boxinbox on seed 0
  - wrist-camera depth on the box top face (z within 3 mm)
  - segmentation on_robot flags
  - live frames during a move
- Scripted runs also succeeded on stack seeds 1, 2, 3, 21 and 35, and boxinbox seeds 1 and 4.
  Far-tray boxinbox seeds (seed % 3 == 2) need the other arm to drag the tray first, and were
  not scripted.
- Depth agrees with Isaac Sim (seed 0, same pixels): the box points measured 27/30/21/23 mm from
  the box centres in MuJoCo, against 27/30/21/23 mm in Isaac. Both see the box's visible faces.
- `pai run --env omnitec_mujoco` (MCP, in-process): the motion check completed, 22 acts.
- Unit tests: `tests/unit/test_omnitec_mujoco_backend.py` (fake sim, no MuJoCo).
