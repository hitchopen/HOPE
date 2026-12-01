# Frozen FT89 input and teacher timing checks

The IK solve times are CPU measurements of the teacher on the sampled clip and direct rows. The cached spline timing measures only spline evaluation. The fixed FT89 ONNX paired-input check varied the teacher reference while holding the actual 110-dimensional policy observation history constant. See the separate files for sample counts, timing percentiles and output differences. These measurements use policy 159000 and the landing-window code at upstream commit 94124b79873adbae80020c579361265ea0ea775d.

To rerun these checks use Python with NumPy, PyTorch, SciPy, MuJoCo, ONNX and ONNX Runtime. Pass the four-stroke assets and steady1 bank listed in `hope_training/supermimic_hope/replay_inputs.json`. For the paired-input check pass the frozen FT89 ONNX export. The scripts write new measurements under the supplied output directory.

```sh
python bench.py --assets "$ASSETS" --bank "$BANK" --output-dir "$RESULTS"
python io_check.py --assets "$ASSETS" --bank "$BANK" --actor "$FT89" --output-dir "$RESULTS"
```
