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

### Training on the executed follow-through

The differentiable policy loss and both IK builders call the same contact, flight and residual functions in `supermimic_hope/core/landing_timing.py`. To train with the supplied example banks, run from the package directory:

```sh
python train.py task.window_adapter=/tmp/clip-landing.npz \
  task.extra_bank=assets/general_questions_v1_g1234_urdf2_home058_split034_steady1.npz \
  task.extra_probability=0.5 task.direct_window_adapter=/tmp/direct-landing.npz \
  task.landing_timing_weight=2.0 'task.landing_timing_direct_aim_xy=[2.635,0]' \
  task.landing_timing_drift_m=0.10 task.landing_timing_aim_m=0.30
```

The policy learner uses five consecutive racket poses around an announced strike, from −40 to +40 ms. Each complete window incurs the cost once. The actor receives gradients through its imagined states and the critic receives the same penalized reward. The collector reports the equivalent penalty on observed states. The actor inputs remain causal. Episode cuts, incomplete clocks and holds exclude the affected window. The policy uses the explicit direct-bank aim when supplied, then a recorded per-row aim where available, then the landing implied by the commissioned stroke. Use matching scales and direct-bank aims when building and training.

The policy event penalty is `dt * landing_timing_weight * J / (1 + J)`, where `J` is the sum of squared shared landing and contact residuals. This bounds the penalty from a missed shot and preserves its minimum. The value 2.0 is an initial policy reward weight. The default value 0.0 preserves the previous training recipe. The IK builder minimizes the unsaturated objective with the mechanical terms. The paired Supergate policy was distilled from IK labels on FT89 trajectories. The differentiable policy loss was tested on a CUDA policy update and graph replay.
