# 2026-12-07 · SuperMimic checkpoint 35866 on nightly_built

The review branch `feature/supermimic-35866-nightly` starts at `hitchopen/HOPE:nightly_built` commit `91aecabfd44cb258ac998158e724be9017d883a7`. Commit `c9fa90431341f685697b583f3309e1af72840cdd` imports the standalone training and evaluation entry points, four-stroke bank, licenses, checkpoint, EMA export, and selected evaluation records from the published experiment at `ec94dcece51e5d5baaceaa26afef077b61662047`. The [English experiment guide](../../hope_training/supermimic_hope/README.md) documents the training recipe and links the original native evaluation harness.

| Verification on the review branch | Result |
| --- | --- |
| Compare imported Git objects with the experiment archive | All imported source, dataset and evidence blobs matched. The Gate3 MJCF already present on nightly matches the training SHA-256 with LF checkout. |
| Run the archived CPU checkpoint verifier | Run `supermimic-long-a050-s17-20261124-01`, iteration 35,866, seed 17, 6,144 environments. The checkpoint and optimizer states passed verification. [Checkpoint proof](evidence/supermimic-4090-a050-s17-35866/checkpoint/final_35866.proof.json) |
| Resolve the archived launch arguments against the trainer defaults | All configuration fields matched both the checkpoint and [training/config.json](evidence/supermimic-4090-a050-s17-35866/training/config.json). |
| Initialize the released MJCF, clips, bank and adapters on CPU, then draw 32 questions with seed 17 | The bank admitted 543,395 rows and the draw included all four stroke families. |
| Check SHA-256 bindings in deploy.yaml and compare 12 seeded ONNX CPU inputs with the checkpoint EMA actor | Both hashes matched. Maximum absolute action error was 0.00000668 against a tolerance of 0.0001. |
| Run `python -m pytest -q tests` from the training package | Eight tests passed and the opt-in CUDA gradient audit was skipped. |

The handoff reused the archived weights and physical-ball results. The documented one-update continuation was performed on the original RTX 4090. The 100-serve run recorded 100 contacts, 99 legal landings and zero falls, with a failed formal Gate3 verdict. [Archived continuation](evidence/supermimic-4090-a050-s17-35866/checkpoint/resume_35866_to_35867.json) · [100-ball summary](evidence/supermimic-4090-a050-s17-35866/gate3/fixed-home-100/physical_summary.json)
