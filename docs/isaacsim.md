# Isaac Sim omnitec-bot over ROS 2 (`--env isaacsim`)

omni-GEAR drives the dual-arm omnitec-bot scenes from the
[GPT-Gear-IsaacSim](https://github.com/whaly-w/omni-gear-isaacsim.git) workspace. It uses the same ROS 2 topics as
that workspace's GPT-GEAR adapter, which keeps working unchanged. Only one controller may use a
sim namespace at a time. Run a second sim on its own namespace to use both harnesses at once.

```
pai drive / run / mcp ──HTTP──> pai sim-serve (ROS Python: /usr/bin/python3 + /opt/ros/jazzy)
  (pai conda env)                 environments/isaacsim/backend.py ── IK on the URDF
                                          │ ROS 2 topics under /omnitec_bot (or $OMNITEC_ROS_NAMESPACE)
                                          ▼
                     Isaac Sim 6.2: GPT-Gear-IsaacSim/scripts/omnitec_stack_env.py --scene <scene>
```

The backend imports `gptgear_isaacsim.layout`, `.kinematics` and `.ros_client` from the workspace
(`isaacsim_root` in `configs/environments/isaacsim.yaml`, or `$GPT_GEAR_ISAACSIM_ROOT`). The topic
contract, seed layouts, success checks and IK therefore match the GPT-GEAR runs. GPT-GEAR's own
adapter (`native.py`) is not used. `rclpy` exists only in the ROS Python, so the backend is
served through the HTTP sim bridge (D-067). The `pai` env stays free of simulator dependencies.

## Run one episode

Terminal 1: Isaac Sim. Wait for the `[stack_env] ready` line.

```bash
cd ~/omnitech_ws/GPT-Gear-IsaacSim
$ISAAC_SIM_DIR/python.sh scripts/omnitec_stack_env.py --headless --scene stack --depth   # or --scene boxinbox
```

Terminal 2: the bridge. It resets the sim to the seed, so the sim must be idle.

```bash
cd ~/omnitech_ws/omni-GEAR
scripts/isaacsim_sim_serve.sh --task isaacsim_stackbox --seed 0 --port 8795
# a sim started without --depth (e.g. one shared with GPT-GEAR runs): add --env isaacsim_rgb
```

Terminal 3: omni-GEAR in the `pai` env. Each client that connects (`pai run`/`drive`, `cli.codex_drive`)
resets the sim again (robot home, objects at the bridge's `--seed` layout), so runs can follow one another
on one bridge. The client's own `--seed` does not change the layout: restart the bridge for a new seed.
Stop the bridge with Ctrl+C: it ignores a plain `kill` (SIGTERM).

```bash
pai run   --remote-url http://127.0.0.1:8795 --out-dir outputs/isaac_motion_0 --seed 0   # no model: motion check
pai drive --remote-url http://127.0.0.1:8795 --out-dir outputs/isaac_drive_0 --seed 0   # model episode (paid)
python -m cli.codex_drive --remote-url http://127.0.0.1:8795 --out-dir outputs/isaac_codex_0 --seed 0 \
    --codex-model gpt-6-luna --codex-effort low --max-model-actions 40 --max-wall-seconds 900   # via `codex login`
```

`pai drive` and `cli.codex_drive` use the driver's generic multi-arm mode here, because the arms are
not `robot0`. The model must name both arms in every `act` (`{}` holds an arm), and the
LIBERO-tuned grasp helpers are off. With `isaacsim_rgb` (no depth budget), the driver hides `read_depth`
and tells the model to localize from the views and camera parameters. A $0 check through `cli.codex_drive`
with a scripted stand-in for the model completed three acts on the live sim: lift, close, then open
and lower. Local record: `outputs/isaac_codex_probe_0`.

## Tasks

| omni-GEAR task | Scene | Cameras | Goal (layouts by seed: GPT-Gear-IsaacSim docs/tasks.md) |
|---|---|---|---|
| `isaacsim_stackbox` | `stack` | scene + both wrists | red box on blue box |
| `isaacsim_stackbox_twohand` | `stack` | scene + both wrists | same; the other arm acts as a moving camera |
| `isaacsim_stackbox_wristcam` | `stack` | both wrists only | same |
| `isaacsim_boxinbox` | `boxinbox` | scene + both wrists | red and green boxes into the tray |

Success matches the GPT-GEAR adapter: the scene geometry holds after objects settle for 1 s of
sim time, and the working gripper is open. In `boxinbox`, both grippers must be open.

## Control mapping

- Arms `left` and `right`, frame `robot_base` (`base_link`: +x is the robot's left, -y points out
  over the table, the table top is at z = -0.01). Bounds are 3 cm per axis and 0.35 rad per act.
  Gripper ratio: 0 = open, 1 = closed, interpolated between the layout's finger targets.
- One `act` = one native step. IK solves each moving arm's target (least squares on the URDF) and
  publishes a `joint_command`. The backend then waits up to 1.5 s of sim time for the joints to settle
  and captures fresh images. Arms that are not moving keep their previous joint targets.
- 5-DoF arms: the gripper's yaw is set by the arm plane at each position. Before IK, the target yaw
  is turned with the plane (`yaw_follows_arm_plane`). Without this, IK trades 1 cm of position for
  the unreachable yaw on a 3 cm sideways move.
- Near a joint limit the exact orientation can cost centimetres of position. At home the wrist is
  at 1.617 of its 1.658 rad limit, so a 2 cm lift at the exact 45° pitch leaves 9.7 mm of error.
  When the normal solve misses by more than 8 mm, the backend retries position-first
  (`relaxed_rot_weight`: 0.02). The pitch then eases a few degrees, and
  `orientation_relaxed_last_step` is set.
- If the residual still exceeds 8 mm, the target is out of reach: that arm holds,
  `ik_failed_last_step` is set, and `status.last_error` names the arm.
- Steady joint error from gravity sag is corrected with a per-joint integral bias (≤ 0.06 rad).
- The briefing carries `camera_parameters` for each camera: pose, image axes and fovy from
  `camera_info`.

## Depth (`read_depth`)

The `isaacsim` env needs a sim started with `--depth`. The sim then publishes each camera's depth
(`<camera>/depth`, 32FC1 metres to the image plane) from the same render product as its RGB.
`environments/isaacsim/depth_client.py` subscribes to these, and each capture waits for a depth
frame newer than the last command.

- `read_depth(camera, region ≤ 32×32 px)` back-projects pixels with that camera's `camera_info`
  intrinsics and its pose at capture time (wrist cameras from forward kinematics). It returns
  `center_3d`, `closest_3d`, `fg_center_3d` (points above the table), `rel.per_arm.{left,right}`
  (offset from each gripper at the last observe), `z_summary`, sample `points` and `valid_fraction`.
  Budget: 24 queries per episode.
- Depth measures the **visible surface**. Live check on seed 0: the scene camera hit the boxes'
  front-top edge (about 2 cm toward the camera, 2 cm above the centre). The wrist camera hit the
  top face (z = 0.030 for 4 cm boxes centred at 0.010, x/y within 1.1 cm).
- `center_on_robot` / `closest_on_robot` are **estimated**: Isaac publishes no segmentation here,
  so a point within 4.5 cm of an arm's link chain counts as robot. The last 4 cm before the TCP are
  excluded, so an object between the fingertips is never flagged. In the live check, 8 of 10 points
  on the arms were flagged and no box was. Misses were on the gripper's upper body.
- `--depth-images` on `sim-serve` attaches colorized wrist-camera depth maps to each observe.
- Use `--env isaacsim_rgb` for a sim without `--depth`: no `read_depth`, and the driver tells the
  model to localize from the RGB views and camera parameters.

## Tests

- `tests/unit/test_isaacsim_backend.py` (`unit`) uses a fake ROS client, kinematics and layout.
  It covers command mapping, grippers, IK failure, success, budgets, camera parameters, the shipped
  configs and the HTTP bridge round trip. When the workspace is present, it also checks the
  real layout module against the backend's needs.
- `tests/sim/test_isaacsim_ros.py` (`sim`) is opt-in because it resets the live sim:

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=src:$PYTHONPATH
OMNI_GEAR_ISAACSIM_LIVE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest tests/sim/test_isaacsim_ros.py -q
```
