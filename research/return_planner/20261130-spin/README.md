# Contact-aware reception and return-spin replay

The HDU computes the strike point and deadline using the field flight predictor. For each immutable packet it filters orientation over 18, 40 and 85 ms and uses the predicted flight and table contact to estimate spin at impact. Only the return-target input is changed. The FT48 and FT89 planner profiles enable this implementation. The operator's speed multiplier is applied after the target solve.

The fitted coefficients use human-versus-human USB takes 1–6. Takes 7–8 select the correction and 9–10 supply the held-out comparison. The USB and field packet decision table is included to reproduce fitting and scoring. The original USB file digests are recorded in validation/c3d_hashes.json. The field cutoff and policy execution tables distinguish the initial target from the revision accepted by the Runner. Cutoffs are measured from predicted impact.

| Held-out USB, 30 scoreable balls | Median landing miss, field baseline | Median landing miss, v1 | Cleared net and landed within 10 cm, v1 |
| --- | ---: | ---: | ---: |
| First packet, 405 ms scheduling budget | 72.9 cm | 15.7 cm | 10/30 |
| Updates until 200 ms before impact | 59.5 cm | 14.5 cm | 7/30 |
| Updates until 40 ms before impact | 43.9 cm | 9.7 cm | 16/30 |

On the November 30 robot recordings, 72 of 112 balls had an independent strike-plane crossing and 18 had a usable impact-spin reference. All 18 were FT48 and 5 had a strictly verified reference. With the recorded power multiplier, the first-packet median miss over 17 modeled landings fell from 79.9 to 48.7 cm. Both methods had 0/18 net-clearing returns within 10 cm. Only two USB test balls had predominantly strong positive sidespin and none had predominantly strong negative sidespin. The replay cannot establish physical landing accuracy for those groups. The selection objective in scores.csv assigns a 300 cm penalty to missing simulated landings.

Run `bash rerun.sh` with a C++17 compiler, Eigen3, yaml-cpp, NumPy and SciPy. It rebuilds the scoring executable against this repository, refits from the decision table and checks the committed coefficients and reference scores. The working directory is temporary.

## Decision-level results

The reports directory contains the November 30 studies in chronological context: coverage of the 112 field balls by the USB data, sidespin and handle contact, the earlier single-packet fit, spin tracking, freeze timing and the contact-region evaluation. The solver shipped from this directory is identified by the coefficients in `validation/params.json`.

- `validation/by_spin.csv` groups results by spin direction, magnitude, dataset partition, solver and cutoff.
- `validation/per_packet_scores.csv` retains paired trajectory, spin and landing scores per decision. The miss penalty and missing-reference counts matter when comparing the groups.
- `validation/field_cuts.csv` records the simulated results at each cutoff on field packets.
- `validation/execution.csv`, `revision_steps.csv` and `command_changes.csv` cover the recorded Runner revision and racket execution, and the recomputed command changes.
- `validation/coverage.csv` records whether an independent strike-plane crossing was available for each recorded flight.
