# Timing-robust stroke retargeting

The offline fit adds a compact waist and right-arm correction to a recorded stroke. A cubic spline with five control coefficients per joint has zero position, rate and acceleration outside the 240 ms on either side of the strike. The moving root and legs stay on their source motion. Corrected rows interpolate the preparation clock between clip frames. The unperturbed trajectory and every source row remain available.

For delays of −20, 0 and +20 ms the fitter finds the intersection of the incoming flight with the moving playing surface. Each contact gets its own position, normal, playing-surface velocity and incoming velocity. The task's paddle impulse and flight integrator predict the outgoing spin and first table-height crossing. The landing residual measures displacement from the **nominal landing of this candidate** in horizontal metres. A nominal aim term and a radial and plane contact penalty prevent a consistently inaccurate or missed shot from appearing stable. Native validation supplies the finite racket mesh, net, table boundaries and actual dynamics.

The default cost uses the mean squared early/late displacement divided by 0.10 m squared and the squared nominal landing error divided by 0.30 m squared. The nominal position, face and velocity residuals have dimensionless weights 0.25, 0.15 and 0.12. The pose term uses half the permitted angular excursion, speed uses the strike-speed budget and the inverse-dynamics estimate uses the motor torque limit. Quartic speed and effort terms and an additional quartic penalty on the busiest motor penalize peak utilization. The cost includes the change in normalized effort per 20 ms. These values are starting points for paired simulation. Earth-frame translation, radians and newton-metres must use the scales expected by the builder.

Run from the SuperMimic package directory in the training environment. The paths in these examples refer to local files.

```sh
python tools/supergate/build_window_adapter.py --out /tmp/clip-landing.npz --per-family 64
python tools/supergate/build_direct_window.py "$BANK" /tmp/direct-landing.npz --per-family 64 --notices .30 .40 --aim-xy 2.635 0
```

The clip builder reads the original per-row intended landing. A direct bank can supply a station-relative aim through the command line. Its default derives the aim from the commissioned shot. Omit the per-family sample size to process every eligible row. Direct-bank fits apply only at the generated control ticks. Direct candidates retain previously satisfied nominal strike tolerances and must improve the fitted outcome before admission. Missing rows or notice ticks continue using their original reference. Source bank digests and clock settings are checked at load time.

Set `task.window_adapter=/tmp/clip-landing.npz` in the normal training command. For direct strokes also supply the same `task.extra_bank`, an active `task.extra_probability` and `task.direct_window_adapter=/tmp/direct-landing.npz`. The teacher optimizer uses linearized articulated inertia around the source motion. Its landing approximation uses a circular playing area and a locally accelerated incoming ball. A new policy needs a separate closed-loop test on matched flights with timing perturbations.
