# Portable retargeting examples

Follow [the general guide](../../RETARGETING_REPRODUCE.md) for setup and commands.
These files do not contain video selections, personal paths, or a previous motion bank.

| File | Purpose |
| --- | --- |
| `run_gvhmr.py` | Launch the pinned GVHMR demo from its checkout with compatibility loading for trusted checkpoints |
| `gvhmr-compat.patch` | Add inference-only operation and defer optional rendering/KNN imports at GVHMR revision `6ec3ca39336c50492c0fae65fba2fb831fc7d866` |
| `gvhmr_to_npz.py` | Explicit-input baseline SMPL-X → GMR → resampling → FK export |
| `render_npz.py` | Replay the exported NPZ and check position FK consistency |
| `smplx_to_a3.json` | HOPE's A3 adaptation of the GMR mapping; tune against the selected model/person |
| `a3_motion_contract.json` | Ordered A3 joint/body names; contains no motion samples |
| `requirements-reference.txt` | Recorded pip pins excluding torch, torchvision, PyTorch3D, and editable source packages; includes optional packages |

The mapping is supplied explicitly to GMR rather than relying on A3 support in its
built-in registry. GMR is available at https://github.com/YanjieZe/GMR; GVHMR is available
at https://github.com/zju3dv/GVHMR. Keep their upstream licenses with their source trees.
The native PyTorch3D wheel, checkpoints, and licensed SMPL-X body model are separate inputs.

The exporter produces `RAW_REQUIRES_REVIEW` motion. It does not implement planted-foot
IK, tool-face correction, a shared HOLD, or a dynamics test. The guide explains how to
design and validate those task-specific refinements. Never rename a raw export to a
validated training reference without performing the applicable checks.
