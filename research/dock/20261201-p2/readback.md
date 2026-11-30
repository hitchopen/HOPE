# December 1 P2 dock readback

The target was the software table centerline at y = −0.7625 m. The sign below is the physical lateral displacement as seen by the robot facing the table. The Foxglove DONE panel retains the errors at completion. The live XYZ panel continues reporting the rigid-body origin. The URDF hip midpoint is derived from the measured pose and the two hip joints.

| Observation (Shanghai time) | Result |
| --- | --- |
| 02:45 completed dock | Rigid body finished 0.53 mm from the centerline. Median offset over 10–60 s of standing was 0.37 mm. |
| 03:00:53 aborted dock | Pose update gap reached 196 ms against a 150 ms limit. The body stopped 78.5 mm left of the centerline. |
| 03:18:20 completed dock | The rigid-body origin was 9.0 mm left and the reconstructed hip midpoint 7.4 mm left. The final planar error was 11.5 mm, inside the 20 mm completion limit. |
| 03:31:48 Foxglove readback | The DONE panel showed Δx −0.007 m, Δy −0.009 m and planar error 0.012 m. The live XYZ read −0.573, −0.753, 0.332 m. |

The 17 reported P2 markers matched the local rigid template over 227 complete sample groups, with a maximum observed pointwise 3-D discrepancy of approximately 0.024 mm. This verifies the template and its origin. An independent physical pelvis-to-marker measurement would be needed to calibrate a hardware offset.
