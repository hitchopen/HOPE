# Frozen FT89 input and teacher timing checks

The IK solve times are CPU measurements of the teacher on the sampled clip and direct rows. The cached spline timing measures only spline evaluation. The fixed FT89 ONNX paired-input check varied the teacher reference while holding the actual 110-dimensional policy observation history constant. See the separate files for sample counts, timing percentiles and output differences. These measurements use policy 159000 and the landing-window code at upstream commit 94124b79873adbae80020c579361265ea0ea775d.
