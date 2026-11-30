# Landing-window teacher and training objective

The teacher fits a four-stroke arm trajectory against the sensitivity of the return landing point to incoming timing errors. The training entry point reuses the same objective. The evaluated robot policy is the frozen FT89 export.

Start with [the cost and its inputs](docs/landing_window_ik.md), [timing validation](docs/landing_window_validation.md) and [the frozen FT89 comparison](docs/fixed_ft89_recovery.md). The teacher samples and mesh calibration are in `assets/landing_window/`. Run `python -m pytest tests/test_window_ik.py` here with compatible NumPy, PyTorch, SciPy and pytest installations plus the dependencies in `requirements.txt`.

For the full recorded-clip and direct-bank evaluations, supply the data listed in [replay_inputs.json](replay_inputs.json). The paths are relative to the root of the original dongc1/nohope checkout at commit `134ff16b86b33cd9db2ab482b5c8e61a35a1ce4a`. Fetch the Git LFS contents in that checkout. Pass the four-stroke asset folder to `--assets` and the steady1 question bank to the direct-window scripts. The manifest gives the unpacked content sizes and SHA-256 values. The validation documents give the evaluation commands.
