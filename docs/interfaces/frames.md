# Frames

HOPE uses a single right-handed, ROS 2 REP-103 world frame shared by mocap, the
planner, training, evaluation, and deploy. The frame is a named contract —
**`table_p1_to_p2_v1`** — pinned, together with the frame names, landmarks, and
calibrated transforms, in
[`hope_ws/src/hope_bringup/config/hope_world_frame.yaml`](../../hope_ws/src/hope_bringup/config/hope_world_frame.yaml).
Its provenance is the real ball-capture fit recorded in
[`configs/ball_physics.yaml`](../../configs/ball_physics.yaml); the geometry
module
[`tasks/table_tennis/geometry.py`](../../hope_training/whole_body_tracking/source/whole_body_tracking/whole_body_tracking/tasks/table_tennis/geometry.py)
derives every dimension and landmark from that file, so nothing below is
duplicated by hand.

## World / table frame (`table_p1_to_p2_v1`)

| Axis | Direction | Range over the table |
|------|-----------|----------------------|
| +x | forward, from P1 toward the opponent (P2) | `[0, 2.74]` m |
| +y | left, from the robot's (P1) perspective | table occupies `[-1.525, 0]` m |
| +z | up | `0` **is the table surface** |

- **Origin**: the near-side **left** corner of the table *surface*, from P1's
  perspective (at the venue this is Motive's manually aligned table-surface
  origin; the `PPT` table rigid body is not a runtime dependency).
- The floor is at `z = -0.76` m; the net plane is at `x = 1.37` m.
- Landmarks (net center `(1.37, -0.7625, 0)`, `p1_half_center`
  `(0.685, -0.7625, 0)`, `p2_half_center` `(2.055, -0.7625, 0)`, …) are also
  published as named static-transform frames. The frame names are the
  contract's P1/P2 vocabulary — `p1_half_center` / `p2_half_center`, not
  "robot half" / "opponent half".
- Units are SI (metres, seconds) throughout.

## `policy_z_offset` — table z vs policy z

Mocap streams in the table frame (`z = 0` at the table **surface**); the
policy/training world puts `z = 0` on the **floor**. The bridge is the contract
value `planner.policy_z_offset: 0.76` in `hope_world_frame.yaml`: the deploy
chain adds it **exactly once** (in the planner/relay layer) when converting
table-frame mocap into policy-frame quantities. Applying it twice — or not at
all — shifts every racket target by a table height; treat it as part of the
frame contract, not a tunable.

## Mocap frame and calibrated transforms

In Motive our robot's rigid body is named after the robot, `UCB_A3` (launch
argument `robot_body_name`, env `HOPE_ROBOT_BODY_NAME` for the managed
receiver). P1 / P2 is a table end, not a body name: the driver renames
`UCB_A3` to the canonical body of the selected end (`UCB_P1` or `UCB_P2`, the
names every downstream topic, TF frame and robot-side check still uses), and
the relays apply that end's coordinate transform. A body that is still named
exactly `UCB_P1` / `UCB_P2` keeps working. The VRPN relay accepts a tracker
called `robot_object` (default `UCB_A3`) the same way.

HOPE bringup canonicalizes robot names to `UCB_P1` and `UCB_P2`. The driver
applies `motive_to_world` once to published world poses and live points; local
ModelDef coordinates remain in the rigid-body frame. P2's table-side transform
is applied downstream.

### Selectable source frame (`world_frame`)

The lifecycle config field `world_frame` (Console: 本场设置 → 坐标系) says
which frame the mocap stream itself is expressed in. Everything downstream of
the Laptop mocap bridge (Planner, policy, HDU) always sees the canonical HOPE
frame above; only the source transform changes.

| `world_frame` | Stream origin | Our robot stands on | Yaw applied | Translation applied |
| --- | --- | --- | --- | --- |
| `hope` (default) | our near-left table-surface corner | — | `motive_to_world` from `hope_world_frame.yaml` | same |
| `center_xneg` | table-surface centre (HITTER origin) | stream −X side | 0° | (L/2, −W/2, 0) |
| `center_ypos` | table-surface centre | stream +Y side | +90° | (L/2, −W/2, 0) |
| `center_xpos` | table-surface centre | stream +X side | 180° | (L/2, −W/2, 0) |
| `center_yneg` | table-surface centre | stream −Y side | −90° | (L/2, −W/2, 0) |

The Console offers only `hope` and the table centre, and for the table centre
starts from `center_xneg` (X along the table). P1 / P2 then works the same way
in both frames (+X leaves P1): P1 stands at the origin / −X end and P2 at the
far / +X end. With Motive the managed receiver is launched with `table_side`
set to the selection, so for P2 the relays turn every relayed robot and ball
pose half a turn about the table centre (`table_side_transform.py`); with VRPN
the relay latches the physical end from the live pose instead.

A venue's table-centre stream need not have X along the table (the lab stream
of 2026-12-11 has Y along it, our robot on +Y). When the Motive check finds
the selected body away from its end line and its position fits exactly one
other `center_*` layout, the Console offers 「按实测位置校正朝向」, which
selects that layout (`centerFrameFromPosition` in `configRuntime.ts`); it is
saved on Confirm like any other choice.

`canonical = Rz(yaw) · p_stream + t`, with L = 2.74 m and W = 1.525 m, so the
table centre lands at canonical (1.37, −0.7625, 0) and our robot at x < 0. The
centre frames assume a Z-up stream whose origin lies on the table surface.
With Motive the driver applies the selected yaw/translation in place of
`motive_to_world`; with VRPN the relay applies it before the pants/table-side
contract. The selection reaches the launch files through
`HOPE_LIFECYCLE_WORLD_FRAME` in the Laptop receipt (absent = `hope`); the
implementation is `hope_bringup/scripts/world_frame_selection.py`.

With Motive the Console checks the selected body against its own end line in
the unrotated table frame (P1: x < 0, P2: x > 2.74 m) and shows a red warning
under the selector otherwise. Do not start in that state.

Default `motive_live` localization assumes the imported body already has the
pelvis origin and axes, so its nominal local correction is identity. It does
not bind to a file hash, marker count or reference layout, and needs no saved
JSON. It retains source timestamps, tracking validity and pose freshness.
The wire digest identifies the selected live body; it is not a physical
calibration or file checksum.

Explicit `motive_asset` mode checks the supplied 17-marker asset. Explicit
`calibration` mode loads the measured JSON at
`calibration/ucb_robot_to_pelvis.json`. Only measured mode uses the following
receipt rules:

- The values are **never** hand-typed identities. P1's approved marker/CAD
  receipt is written atomically and the relay derives its wire ID from the
  exact file SHA-256. The `stickers_v3` profile requires the 17-station layout ID,
  canonical optical-centre table hash and asset-frame revision. All earlier
  12-point (including pelvis-aligned), old 24-station and ten-marker sticker receipts are rejected.
  The checked-in P1 YAML is uncalibrated pending a new live receipt.
  The supplied pelvis-aligned native asset targets an identity **local**
  P1-to-pelvis correction with Motive Streaming Up Axis Z. That expected
  identity must be verified, not hand-approved; live world-to-P1 still moves.
  Historical evidence remains under
  [`hope_ws/calibration_receipts/`](../../hope_ws/calibration_receipts).
- The production route is `p1_marker_cad_calibrator`, which registers live
  Motive MODELDEF centres against the
  [v3 sticker table](../../agibot/mocap_sticker_shell_v3/documents/marker_transforms_pelvis_link_stickers.csv).
  Those points are already in ROS `pelvis_link` metres including sticker
  thickness; no second axis/thickness correction is allowed. The legacy
  `p1_pelvis_calibrator` is an independent pose-pair audit requiring a genuine
  independent `world → pelvis_link` source; it does not approve runtime receipts.
  `p1_pelvis_tf_publisher` shares the production relay's receipt checks.
  Never stack two corrections or publish competing TF authorities. See
  [`docs/OPTITRACK.md`](../OPTITRACK.md) for the operational walkthrough.

Each ROS 2 pose contains position `(x, y, z)` and quaternion orientation
`(qx, qy, qz, qw)`; the planner consumes Ball positions and, when enabled,
valid orientation-derived spin estimates. The
the base-pose relay forwards the full calibrated P1 pose (position + quaternion,
with validity flags) to the runner — which signal feeds which observation term
is pinned per contract in [POLICY_INTERFACE.md](../POLICY_INTERFACE.md). The
authoritative mocap topic contract is [`mocap/README.md`](../../mocap/README.md);
the preserved arena design document
[`mocap/HOPE_Motion_Capture_System_and_Coordinates_Reference_Setup.md`](../../mocap/HOPE_Motion_Capture_System_and_Coordinates_Reference_Setup.md)
covers rig setup (camera layout, marker placement, vendor frame conversions) and
predates the current stack — where the two differ, this contract wins.

## Training / evaluation placement

- Each Isaac Lab environment's local origin sits at the table-surface height, so
  an asset's environment-local position **is** its world-frame position; with
  multiple environments, every environment is an independent court anchored at
  its own origin.
- The robot stands on the P1 side, on the floor (`z = -0.76` m), centered on the
  table width (`y = -0.7625` m) at `x = -0.5` m (behind the near table end),
  facing +x toward P2. The root body is `pelvis_link`.
- The racket is mounted on the right wrist (`right_wrist_yaw_Link`); the
  dedicated racket body is `pingpang_red_Link` where the asset keeps it (URDF
  import usually merges fixed joints into the wrist body — the code falls back
  accordingly). See [`A3_ASSETS.md`](../../A3_ASSETS.md).
- All planner quantities (`RacketCommand` position/velocity and the flat wire)
  and all policy racket-target observation terms are expressed in this world
  frame — see [POLICY_INTERFACE.md](../POLICY_INTERFACE.md) and
  [PLANNER_INTERFACE.md](../PLANNER_INTERFACE.md).
