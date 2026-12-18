# Step 19F | The bowl in an open drawer

**Both models stopped before moving.** The first state of the [registered benchmark](testing.md#step-19f-preregistration) exposed a failure in the transfer check even when Luna chose the correct source and destination. The run used revision `335c9bf` on 18 December 2026. The remaining eleven Luna episodes were skipped under the stop rule.

| Policy | Native | Actions | Depth reads | Tokens through first choice | Later tokens | Wall time | Mean model latency |
|---|---:|---:|---:|---:|---:|---:|---:|
| [GPT-6 Luna](evidence/19f/luna-and-check.json) | 0/1 | 0 | 14 | 2,635 | 2,876 | 8.676 s | 2,552 ms |
| [GPT-6.1 SOL](evidence/19f/sol/bench_summary.json) | 0/1 | 0 | 12 | 2,516 | 2,761 | 15.212 s | 4,767 ms |

There were no closures, releases or claims of success. Neither action latency nor median tokens per success is defined. The two attempts used **10,788 tokens**. Starting with the [original ledger](rollout-report.md), 33 paid episodes used 1,834,015 tokens. Episodes 28–33 account for 46,640 of the additional 1,275,000 tokens.

## What the cameras showed

| Initial front view | Lettered overhead view |
|---|---|
| ![Two bowls. The bowl near the front is inside a drawer pulled out to the right.](evidence/19f/initial-front.png) | ![H marks the drawer bowl, F the bowl on top of the cabinet and G the plate.](evidence/19f/initial-index.png) |

The language instruction described the bowl **in the top layer** of the cabinet. Checking the benchmark definition after the run confirmed that the target was inside the open drawer. The second bowl rested on the cabinet. The model received the instruction, images, measured depth and robot state. The evaluator's object identities were unavailable to it.

- Luna chose H and G twice. The pinch center was 273 mm above the tabletop. The hand was 46 mm above the highest point in the depth window and 102 mm above the surface at its center. Expanding the window from 23 to 31 pixels kept the same low center and mixed in other edges. Both attempts stopped with a clipped-edge warning. A second choice on the same view did not resolve the geometry.
- SOL chose F and G. It interpreted the uppermost surface as the top layer. An uneven depth window blocked F and SOL finished without substituting a different bowl. This single diagnostic is separate from the Luna gate.

## Reproduction

[Offline checks](evidence/19f/offline.json) passed before launch. The [Luna replay](evidence/19f/luna-replay.json) and [SOL replay](evidence/19f/sol-replay.json) matched all eight recorded camera streams across the two episodes, all 26 depth queries and both zero-motion results. The stills show the full extent of the robot motion in this test. The task is now development data.

## Offline drawer checks

After both replays, a scripted H-to-G request reproduced the original block. The measured drawer edge was about 11 mm higher than the bowl rim. In state 1 the original fit gave a 72 mm radius and the open finger struck the edge. Two centered windows put the inner radius near 50 mm. The revised approach leaves additional space for the fingers. Two grasps needed a third vertical segment to confirm lift while the bowl tilted.

![The revised controller lifts the drawer bowl and carries it to the plate using scripted H and G selections](evidence/19f/drawer-scripted.gif)

This GIF is a **controller test with scripted selection** on state 0. LIBERO returned native success in 34 actions. The other two states took 37 and 33 actions. All three episodes ended while the bowl was still gripped. None proves a stable release or adds to the autonomous streak. A later visual check also recovered the missing second bowl in the state 2 overhead index.
