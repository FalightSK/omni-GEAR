# Step 21 | Can the two-arm controller transfer unequal parcels?

**Historical baseline.** [Step 22](verification-22.md) resolved the three recorded failures. Unequal boxes remain an offline regression for sorting. [Box on Box](testing.md#step-23-box-on-box-protocol) tests the distinct skill of building an ordered stack.

**0/3 parcel transfers completed.** The original matching cubes passed 3/3 in the same offline suite. All 13 existing T701-HT checks passed. These are scripted image selections in MuJoCo. No model calls were made.

![Both parcels lifted before the wrist check stopped the transfer](evidence/21/lift.gif)

## Test design

The [parcel task](../configs/tasks/t701_pack_parcels.yaml) replaces the two 40 mm cubes with a 36 × 34 × 54 mm upright carton and a 58 × 32 × 30 mm flat box. The arm controller, seed, horizontal placement jitter, camera setup, masses, pad layout and scoring rules stay fixed. Colors exchange sides in state 1. Both objects must lift, release and rest fully on matching pads for 60 ms. The trial budget is 40 actions and 180 seconds.

The driver is unchanged from `abebaec`. The offline stand-in pairs image regions by hue. It supplies no poses or simulator labels. This isolates manipulation given correct choices. It cannot measure Luna's recognition. The original same-side layout also leaves cross-arm planning untested.

| State | Initial yaw, right / left | Actions | Result |
|---|---|---:|---|
| 0 | 0° / 0° | 19 | Both lifted. Neither passed the wrist check. |
| 1 | 12° / −18° | 18 | Both lifted. The right wrist check failed. |
| 2 | −20° / 32° | 14 | The left gripper continued closing during the first lift command. |

## Failure analysis

The [driver](../src/driver/coordinated.py) requires more than 55% of a fixed central patch to match the selected hue after lifting. In states 0 and 1 the simulator independently recorded both objects rising at least 25 mm. The right and left wrist matches were 53.37% and 0.12% in state 0, then 2.25% and 79.06% in state 1. The wrist check rejected genuine lifts. The observations do not establish a secure carry.

In state 2 the left closure ratio went from 0.513 to 0.643, exceeding the allowed change of 0.10. The stop establishes an unsettled grip. It does not establish a drop. No episode reached transport or release. Position jitter, yaw and color vary together across states, so the last failure cannot be attributed to rotation alone.

[Measurements](evidence/21/parcel-results.json) and [action replay](evidence/21/replay.json) cover all 51 commands. Replay reproduced the three failures without measured pose, rotation or gripper drift. The three known stops are reported as expected failures in pytest. Any other failure still fails the test. A successful transfer must pass the original release and support checks.

## Next test

Check visual motion relative to the moving fingers over several frames, with measured height and gripper feedback. Include empty jaws over a same-color surface as a negative control. Before lifting, require closure to stabilize within a bounded interval. Keep the existing stop on unstable load. Test one factor at a time and reserve different shapes for verification after tuning.

Run from the repository root in WSL2 with the [T701-HT dependencies](environment-setup.md).

```bash
PYTHONPATH=src MUJOCO_GL=egl "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest tests/sim/test_t701_pick_place.py -k pack_parcels -q -rx
```
