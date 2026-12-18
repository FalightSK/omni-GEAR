# Step 22 | Verifying an off-center grasp

The three [previous failures](verification-21.md) now pass the original two-arm sorting evaluator. All six checks below use MuJoCo, scripted choices from camera images and the real MCP driver. They consume no model tokens. These are regression tests for one skill.

| Box dimensions | State | Closing actions | Total actions | Fully supported after release |
|---|---:|---:|---:|---:|
| Original pair | 0 | 3 | 33 | 78 ms |
| Original pair | 1 | 6 | 35 | 96 ms |
| Original pair | 2 | 7 | 36 | 70 ms |
| Changed dimensions | 0 | 3 | 37 | 92 ms |
| Changed dimensions | 1 | 3 | 39 | 80 ms |
| Changed dimensions | 2 | 8 | 37 | 96 ms |

The [measurements](evidence/22/regressions.json) include both wrist surface displacements, gripper readings, action counts and support intervals. The [original pair](../configs/tasks/t701_pack_parcels.yaml) uses a tall box on the right. The [regression fixture](../configs/tasks/regression/changed_grasp_dimensions.yaml) puts a shorter, wider box on the right and a taller box on the left. The starts, rotations, pad geometry and 40-action cap stay the same.

## What changed

The old verifier sampled one boundary pixel for hue and required the color to fill most of a fixed wrist crop. Both loads rose in the first two failures. Shadows, pixel blending and a partial view obscured that evidence. The [driver](../src/driver/coordinated.py) now takes the median hue of a connected region, then measures an interior patch near the hand before and after lift. A matching patch on a stationary pad cannot pass the motion check. Each transfer uses eight local depth queries.

The third failure came from closing jaws that were still moving as the lift began. The controller waits for successive grip readings to settle, with a limit of nine closing commands. When an open hand stalls near the surface, it can lift slightly and realign. After such a stall it also checks lateral motion before release.

The first test with changed dimensions passed 2/3. In state 1 the right-hand box overhung the pad. The revised approach and release passed the rerun. Both sets of dimensions have now informed development. Further generalization claims require new trials.

See the [capability coverage table](testing.md#capability-coverage) for how these checks relate to the main benchmark.
