# Landing-window validation, 2026-12-01

The optimized teacher estimates how many horizontal metres the landing moves per 20 ms of timing error. All five first contacts use their own ball position, face and surface velocity. The nominal aim uses 0.30 m as its scale and timing sensitivity uses 0.10 m. The teacher also prices the projected joint angle one control tick ahead inside a 0.02 rad margin from the hard limit. These scales specify an engineering tradeoff. The nonlinear fit is local and the real arrival-error distribution has not been identified.

## Independent teacher replay

Each count below requires three legal returns with the worst planar displacement from the nominal bounce at most 20 cm. The first number uses the previous ±20 ms objective, commit cb1c7a3e5539. The second uses the multi-offset objective. The nominal landing and conditional median use horizontal coordinates.

| Source | Rows | ±20 ms | ±40 ms | Nominal legal | Median aim error (cm) | Modeled peak motor utilization P95 |
| --- | --- | --- | --- | --- | --- | --- |
| Recorded | 256 | 252 → 254 | 195 → 235 | 253 → 255 | 7.6 → 5.4 | 0.942 → 0.924 |
| Direct, 300 ms | 256 | 141 → 152 | 67 → 114 | 250 → 250 | 10.7 → 9.2 | 1.995 → 1.997 |
| Direct, 400 ms | 256 | 187 → 190 | 108 → 148 | 255 → 254 | 9.1 → 7.6 | 1.714 → 1.703 |
| Separate recorded sample | 128 | 125 → 127 | 99 → 115 | 125 → 128 | 7.6 → 4.9 | 0.932 → 0.921 |

On the separately sampled strokes with legal mesh returns and predicted contact in all three conditions, the median worst drift at ±20 ms was 2.3 cm from the analytic contact/flight model and 6.1 cm from the mesh replay (127 shots). Median absolute error in the predicted drift was 3.9 cm. At ±40 ms the corresponding values were 7.2 cm, 12.6 cm and 4.4 cm (126 shots). The optimization still has substantial surrogate-model error.

The 128-row sample (seed 15621, 32 per family) shares no rows with the 256-row recorded sample or the earlier 64-row weight sweep. At the intermediate ±30 ms offset, absent from the fitted loss, the passing count was 115 → 127 and the median displacement among legal triples was 11.6 → 9.5 cm. An alternative assigning equal weight to mean and worst-side squared displacement under the original ±20 ms window gave 123/128 at ±20 ms and 82/128 at ±40 ms. The previous solver gave 125/128 and 99/128 respectively.

The evaluator uses cubic interpolation of poses, the signed finite racket mesh at 1 ms, local contact-point velocity, and 2 ms ballistics with drag, spin, net and far-side table bounds. See [teacher generation and mesh-check commands](landing_window_ik.md).

## Four continuous native gates

The three columns of each comparison below follow FT89 (159000), the previous IK-distilled head and the multi-offset IK-distilled head. All policies used identical frozen inputs and six continuous shards per suite. The new head ran 12 fresh gates (8,568 simulated launches). Each nominal, 20 ms early and 20 ms late condition ran independently. Baseline scores were reused after matching library, model, configuration, READY-state and dataset hashes. A shift occurred only after the actor had received the committed shot. Unapplied shifts and all failures stayed in the denominator. Mixed-long overlaps main and outer, giving 2,142 distinct launch conditions in 2,856 presentations.

| Suite | Presentations | Robust at 20 cm | Three legal | Nominal hard-limit audit | Nominal torque demand over rating | Nominal jerk P95 (rad/s³) |
| --- | --- | --- | --- | --- | --- | --- |
| main | 1200 | 956 → 954 → 946 | 1008 → 1013 → 1013 | 0 → 0 → 0 | 185 → 168 → 172 | 477 → 467 → 473 |
| outer | 402 | 317 → 310 → 317 | 341 → 337 → 339 | 130 → 152 → 155 | 47 → 43 → 45 | 730 → 713 → 717 |
| slow-tail | 54 | 52 → 52 → 53 | 52 → 54 → 53 | 0 → 0 → 0 | 0 → 0 → 0 | 415 → 402 → 399 |
| mixed-long | 1200 | 948 → 949 → 953 | 1004 → 1005 → 1003 | 89 → 112 → 110 | 179 → 166 → 173 | 722 → 702 → 710 |

The new candidate used 278 fitted development strokes and 8,003 causal histories. The same preselected 0.15 interpolation was applied to ten output rows of the FT89 last layer (2,560 coefficients). This gate does not measure a full policy retrain with the differentiable learner. Model SHA-256 values are `f81243fecfb7a3c7356a89dce2e8df53b4bfa7b52e1a984c7d2d1cb2c76e4d8f` (FT89) and `a9c847f8f75282fefe16c3971d74bfabbf6c5110f6aac64ac8206a0b5136c4e8` (candidate).

The candidate failed the policy admission condition. On nominal outer it triggered the actual-angle audit in 155 shots against 130 for FT89. Of those 155 shots, 138 had waist pitch as the worst axis. In the 5 ms joint trace, none of those 155 had an exceedance in the ±40 ms contact window. The median first logged exceedance was 213 ms after the planned strike. The audit uses the deploy contract’s physical angle limits with a 0.002 rad tolerance. This identifies recovery as the part of the sequence needing closed-loop attention. The feature branch publishes the teacher, the optional training objective and teacher samples. FT89 remains the policy baseline.

The CPU regression run passed 31 tests. A GPU policy/critic update through the seven-frame cost returned finite gradients and completed CUDA graph capture and replay. The teacher outputs were regenerated with the final source and verified identical coefficient by coefficient.

## Reproduction

Build a 128-row independent adapter with `python tools/supergate/build_window_adapter.py --out /tmp/hold.npz --per-family 32 --seed 15621`. Run `python tools/supergate/check_window_landing.py --net-x 1.87 --adapter /tmp/hold.npz --offset-ms 10 20 30 40` from the package directory with the versioned A3 assets. For the published samples use the commands in the [usage notes](landing_window_ik.md). The fixture used a requested 400 ms preparation time, 0.5 s flight time, HOME (−0.58, −0.7625) and the 0.847 kg left hand.
