# Table-tennis scene components for Isaac Lab

This directory contains the table, net, ball, contact materials and aerodynamics used to construct an Isaac Lab scene. The [registered A3 task](../tracking/config/agibot_a3/__init__.py) is `HOPE-HitterPingPong-AgibotA3-v0`. Follow the [Isaac Lab training guide](../../../../../README.md) to run the retained model14600 task. The older standalone match scene and its visualization script are absent from this checkout.

For FT48 or FT166 use [SuperMimic](../../../../../../supermimic_hope/README.md). Its MuJoCo-Warp training recipe and the [field Planner](../../../../../../../hope_ws/src/hope_planner_cpp/README.md) have separate physics settings. Changing a PhysX material here cannot tune a deployed policy or its incoming spin estimates.

## Coordinate frame

The local scene uses the canonical table frame after [source-frame conversion](../../../../../../../hope_ws/README.md#managed-field-inputs).

| Axis | Direction | Range on the table |
|------|-----------|--------------------|
| **X** | toward Player Two (P2), along the table length | `0 → +2.74 m` |
| **Y** | left, from P1's perspective, along the table width | `0 → −1.525 m` |
| **Z** | up; **z = 0 is the table surface** | floor at `z = −0.76 m` |

Origin = the **near-side left corner of the table surface** (P1 perspective). Each parallel environment
is an independent court whose local origin coincides with this HOPE origin, so an asset's
environment-local position *is* its HOPE-frame position. Landmarks (net center `(1.37, −0.7625, 0)`,
P1/P2 half centers, floor at `−0.76`) all match the reference docs — see [`geometry.py`](geometry.py),
which is the single source of truth and is regression-tested against the ITTF/HOPE constants in
`tests/test_table_tennis_geometry.py`.

## Physics model

* **Gravity + all rigid-body contacts** (ball↔table / net / floor / racket) are handled natively by
  PhysX, with per-surface contact materials defined in `geometry.BounceMaterials`. Material values follow
  **Purdue PACE**: ball `restitution 0.9 / friction 0.1`, table `0.95 / 0.4`, ball mass `3.4 g`. Combine
  mode is `multiply`, so effective ball↔table normal restitution is `0.9 × 0.95 = 0.855`. Unlike Purdue
  (one bouncy material for the whole table+net), we keep a **separate low-restitution net** (`0.1`) so the
  ball dies on a net touch — more correct for match play.
* **Aerodynamic drag** defaults off in [the scene configuration](table_tennis_env_cfg.py). With `ball_aerodynamics.enabled=True`, [the aerodynamic force model](ball.py) uses `a_drag = −k|v|v` with a default coefficient of 0.5. A nonzero `magnus_coefficient` adds lift from angular velocity. The default is zero.
* Physics runs at **400 Hz** (`sim.dt = 0.0025`), control at **100 Hz** (`decimation = 4`). The high
  physics rate keeps the small, fast ball from tunnelling through the thin racket blade / net.

## Modularity / extension points

| Concern | Where |
|---|---|
| Table / net / ball dimensions, landmarks, materials, serve, bounds | [`geometry.py`](geometry.py) |
| Ball aerodynamics (drag / Magnus) math + config | [`ball.py`](ball.py) |
| Scene assets (one `build_*` helper per prim) + MDP managers | [`table_tennis_env_cfg.py`](table_tennis_env_cfg.py) |
| Per-substep force application / env class | [`table_tennis_env.py`](table_tennis_env.py) |
| Realistic table+net USD mesh (visual overlay) | [`table_usd/`](table_usd/) |
| Ball/robot observations, serve event, rewards, terminations | [`mdp/`](mdp/) |
| Registered A3 training task | [Tracking configuration](../tracking/config/agibot_a3/) |

### Table visuals (USD overlay)

The table / net / posts / center line are kept as **invisible cuboid colliders** (`visible=False`) that
own all bounce physics, and a realistic **USD mesh** (Purdue PACE, ICRA 2026, MIT — see
[`table_usd/LICENSE-PACE-ICRA2026-MIT.txt`](table_usd/LICENSE-PACE-ICRA2026-MIT.txt)) is overlaid for
looks via `build_table_usd_visual_cfg` (`scene.table_visual`). Only the USD's
*base* geometry layer is referenced, which carries **no PhysX colliders**, so physics is unchanged. The
USD frame is aligned to the HOPE frame by translating its local origin to
`(TABLE_LENGTH/2, −TABLE_WIDTH/2, FLOOR_Z)` (floor at its local z = 0, surface at 0.76, net top 0.9125).
The USD is ~1.76 m wide vs the ITTF/cuboid 1.525 m, so the visual table is slightly wider than its
collider — cosmetic only. To go back to plain boxes, drop `table_visual` and flip the cuboids'
`visible=False` back to `True`; for memory-tight headless training set `scene.table_visual = None`.

To add a second robot (P2), add an articulation to the scene cfg. To add real match rewards
(return-over-net, landing in the opponent half, racket-to-ball tracking), add terms in `RewardsCfg` /
`mdp/rewards.py`.

## Verification and limits

[Geometry tests](../../../../../tests/test_table_tennis_geometry.py) cover frame constants and aerodynamic math. They do not establish live paddle contact accuracy. The scene's multiplicative PhysX materials differ from the field [PPQ004 ball profile](../../../../../../../hope_ws/src/hope_planner_cpp/config/ball_physics_ppq004_20261020.yaml) and [return contact model](../../../../../../../hope_ws/src/hope_planner_cpp/config/return_physics.yaml). Use the configuration for the engine being evaluated.
