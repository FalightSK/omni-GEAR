# Step 19E | Bowl on a cookie box

**18 December 2026. Luna stopped before motion. SOL placed the correct bowl on the plate.** This was the first state of the [registered benchmark](testing.md#step-19e-preregistration) on revision `f42d938`. The failure stopped the streak. The other two states and all nine sample episodes were skipped. SOL's single diagnostic is separate.

| Model | Native | Actions | Depth queries | Tokens through first choice | Later tokens | Wall time | Mean model / action time |
|---|---:|---:|---:|---:|---:|---:|---:|
| [GPT-6 Luna](evidence/19e/luna-and-check.json) | 0/1 | 0 | 8 | 2,200 | 17,425 | 17.598 s | 2,390 ms / — |
| [GPT-6.1 SOL](evidence/19e/sol/bench_summary.json) | 1/1 | 27 | 10 | 2,033 | 2,174 | 41.762 s | 3,882 ms / 1,038 ms |

There were no wrong-object closes or false claims of completion. Luna had no successful episode for a median. SOL used 4,207 tokens on its single success. The two runs used **23,832 tokens**. Including [Step 19D](verification-19d.md), 31 paid episodes used 1,823,227 reported tokens. Episodes 28–31 account for 35,852 of the additional 1,275,000 tokens.

## Where the decisions diverged

| Initial front view | Current overhead index |
|---|---|
| ![A high bowl on the left cabinet and a lower bowl with a colorful packet visible underneath](evidence/19e/initial-front.png) | ![E covers the cabinet and upper bowl. G covers the bowl on the cookie package. F is the plate.](evidence/19e/initial-index.png) |

The instruction was to pick up the black bowl **on the cookie box** and place it on the plate. Both models chose plate F. The front view shows drawer handles on the dark cabinet and a sliver of packaging below the lower bowl. The overhead view hides that packaging. The task definition confirmed the intended bowl after the run. The policy received no object identifiers or true poses.

- Luna called the cabinet the cookie box and selected E four times. The source window spanned a steep height change. The harness returned advice about a destination instead of identifying the source problem. The same view yielded no new evidence. After the short selection phase expired, two larger requests used 11,385 tokens. The next request needed a reserve of 59,984 against 55,375 remaining, so the guard stopped the episode at 19,625 tokens.
- SOL selected G on its first try and contrasted it with E. The harness excluded E as a rival because of its uneven depth. SOL kept G and compared it to D instead. That extra request cost 2,174 tokens. The transfer used ten approach actions, three closes, thirteen transport actions and one release. LIBERO returned native success on the release action. There was no independent post-release settling interval.

![SOL picks the bowl off the small package at center and releases on the plate at right](evidence/19e/sol/placement.gif)

## Reproduction and limits

Ruff, 232 unit/mock checks, 60 LIBERO checks and 6 T701-HT baseline checks passed before launch. Scripted selections verified motion and left semantic selection to the live test. [Luna sensor replay](evidence/19e/luna-replay.json) matched all eight depth samples, three camera streams and the failed outcome. Strict replay failed on front RGB with mean absolute pixel error 0.0000191 on the 0–255 scale. [SOL replay](evidence/19e/sol-replay.json) matched all 27 actions and the native success. The same small initial front-image difference was recorded separately.

This is one comparison on one state. It cannot establish a general difference between models. The scene is now development data. The next checks should expose visual evidence under and around a candidate, accept a visual rival even when the robot cannot grasp it, and bound repeated requests on unchanged observations.

## Step 19F regression checks

All five new scripted cases initially failed. Two reproduced the misleading source warning, two rejected the cabinet as a comparison and one stopped with a changing grip. After accepting the comparison, another state exposed the same grip problem.

With the revised checks, a scripted switch to the correct source after inspection completed state 0. Repeating the blocked choice stopped with no motion. With the correct choice supplied at the start, all three exposed states passed in development checks with 27, 28 and 28 actions. In the latter two, the first lift needed a second vertical depth check before travel. These results do not measure Luna's ability to identify the package.

### Front view after the correction

![Full front image followed by two magnified areas below G and E. The colorful package is visible beneath G.](evidence/19e/context.png)

This image comes from the offline state 0 test. Each view in the bottom strip is associated with a current overhead letter through camera calibration and a depth check. All objects remain eligible for selection. The strip uses the same image slot as the original front view. The larger image may still cost more tokens. It is absent from the original paid run.
