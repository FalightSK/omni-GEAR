# Step 19D | Center bowl to plate

**18 December 2026. The holdout failed before motion.** Frozen revision `473fb20` ran the [registered protocol](testing.md#step-19d-preregistration). Both models identified the center bowl. The overhead index combined the destination plate with a second bowl. Neither model could resolve the conflict. The stop rule left states 1 and 2 and all three sample tasks unattempted.

| Model | Native | Accepted actions | Tokens through first selection | Later tokens | Wall time | Mean model latency |
|---|---:|---:|---:|---:|---:|---:|
| [GPT-6 Luna](evidence/19d/luna-and-check.json) | 0/1 | 0 | 2,216 | 2,503 | 7.131 s | 2,109 ms |
| [GPT-6.1 SOL diagnostic](evidence/19d/sol/bench_summary.json) | 0/1 | 0 | 2,045 | 5,256 | 15.269 s | 3,616 ms |

Both episodes stopped with `unresolved_selection`, eight depth queries, zero closes, zero releases and no false completion. No motion latency or median tokens per success is available. The two calls after SOL's initial selection used 5,256 tokens. Total reported usage was **12,020 tokens** across seven model requests. This brought the campaign ledger to 29 paid episodes and 1,799,395 reported tokens, including the [prior verification](verification-19a.md).

## What the models saw

The task was to move the black bowl at the center of the table onto the plate. These are still frames because neither arm moved. The index was regenerated from the saved initial overhead image with the frozen code.

| Front view | Labeled overhead scene and crops |
|---|---|
| ![Two black bowls, a package and a red-rimmed plate](evidence/19d/initial-front.png) | ![H marks the center bowl. Crop I contains the plate and the other bowl.](evidence/19d/initial-index.png) |

1. Both models proposed H for the center bowl, I for the destination and I for the closest rival. The region I spanned two physical objects. The selection check excluded the destination as a rival and offered only K, a package.
2. Luna repeated the conflicting pair after inspection. SOL tried K as the contrast and reached the depth check. The destination window hit an edge. The measured foreground was displaced by 22 pixels horizontally and 8 vertically. The final SOL request again used I for both roles.
3. The arm stayed still. No evidence from this run evaluates the grasp controller. A larger model could describe the ambiguity but had no separate letter for the plate.

## Offline diagnosis

Scripted choices on the three now-exposed states reproduced a merged candidate or a clipped window in every state. A fourth check changed the contrast to the package on state 0 and reproduced SOL's edge warning. All four checks failed on the frozen policy. The original action replay command rejected these recordings because there were no accepted commands.

The subsequent [sensor replay](evidence/19d/sensors.json) matched all four initial frames per model and all eight depth queries per model. Maximum depth error was 0 mm. Both native failures were preserved. This check made no model calls.

The offline gate before launch passed Ruff, 198 unit and mock tests, 53 LIBERO checks and 6 T701-HT baseline tests. The 28 scripted LIBERO transfers exercised motion with supplied choices. They did not test whether all neighboring objects were individually addressable in an unseen image.

## Step 19E offline follow-up

![Reprocessed overhead view with separate center bowl H, neighboring bowl I, plate K and package L](evidence/19d/revised-index.png)

The revised index uses the same initial pixels. H marks the center bowl, I the bowl at the right, K the plate and L the package. After the first split, the larger depth window still pulled the landing point roughly 9 cm toward the other bowl. Separating the depth windows and checking the shallow central surface removed that error.

Offline motion exposed two further issues. A close command could end as soon as the wrist reached its target, with the fingers barely moving. And a [three-axis calibration test](testing.md#libero-orientation-calibration) showed that orientation feedback could contradict the physical wrist camera. Both are corrected under D-072. The controller still stops lateral motion when the grasp becomes uncertain.

All three exposed states subsequently reached native success with scripted image choices across development checks. This is regression evidence. The original two paid failures remain 0/1 each, and this task is retired as a holdout.
