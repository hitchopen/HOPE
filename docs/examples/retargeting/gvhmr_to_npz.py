#!/usr/bin/env python3
"""Portable baseline example: GVHMR global SMPL-X parameters -> GMR -> FK NPZ.

All video/model inputs are explicit. This does not add contact constraints,
racket corrections, a shared HOLD, or dynamic feasibility certification.
See ../../RETARGETING_REPRODUCE.md before using an exported motion for training.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sys


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(8 << 20), b''):
            h.update(block)
    return h.hexdigest()


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prediction', type=Path, required=True)
    parser.add_argument('--body-models', type=Path, required=True,
                        help='Directory containing smplx/SMPLX_NEUTRAL.npz')
    parser.add_argument('--mjcf', type=Path, required=True)
    parser.add_argument('--ik-config', type=Path, default=here / 'smplx_to_a3.json')
    parser.add_argument('--contract', type=Path, default=here / 'a3_motion_contract.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--input-fps', type=float, default=30)
    parser.add_argument('--output-fps', type=int, default=50)
    parser.add_argument('--start', type=float, default=0, help='Seconds relative to the preprocessed clip')
    parser.add_argument('--end', type=float, help='Last sample time relative to the preprocessed clip')
    parser.add_argument('--betas', type=Path, help='Optional .npy body shape, shared only within one person')
    parser.add_argument('--human-height', type=float, help='Measured height in meters; otherwise use the GMR beta proxy')
    parser.add_argument('--lower-body-scale', type=float, help='Optional calibrated override for pelvis/hip/knee/foot scales')
    parser.add_argument('--heading-deg', type=float, default=0, help='World Z rotation applied before FK')
    parser.add_argument('--ground-offset', type=float, default=0, help='Constant root Z correction in meters')
    parser.add_argument('--smooth-window', type=int, default=5, help='Odd Savitzky-Golay window; 0 disables it')
    args = parser.parse_args()
    if args.output.suffix != '.npz':
        parser.error('--output must end in .npz')
    outputs = [args.output, args.output.with_suffix('.json'), args.output.with_suffix('.qpos.npy')]
    if any(p.exists() for p in outputs):
        parser.error('Output already exists; use a new clip/version directory')
    if args.input_fps <= 0 or args.output_fps <= 0:
        parser.error('Frame rates must be positive')

    import mujoco
    import numpy as np
    import smplx
    import torch
    from scipy.interpolate import PchipInterpolator
    from scipy.signal import savgol_filter
    from scipy.spatial.transform import Rotation, Slerp
    from general_motion_retargeting import GeneralMotionRetargeting
    from general_motion_retargeting.params import IK_CONFIG_DICT, ROBOT_XML_DICT
    from general_motion_retargeting.utils.smpl import get_gvhmr_data_offline_fast

    torch.set_num_threads(4)
    # Checkpoint files can contain pickled objects: use only trusted inputs.
    params = torch.load(args.prediction, map_location='cpu', weights_only=False)['smpl_params_global']
    n = len(params['body_pose'])
    if n < 3:
        parser.error('At least three human-estimation frames are required')
    duration = (n - 1) / args.input_fps
    end = duration if args.end is None else args.end
    if not 0 <= args.start < end <= duration + 1e-8:
        parser.error(f'Expected 0 <= start < end <= {duration:.8f}')
    count = int(np.floor((end - args.start) * args.output_fps + 1e-8)) + 1
    if count < 3:
        parser.error('Selected interval must contain at least three output samples')
    if args.smooth_window and (args.smooth_window < 3 or args.smooth_window % 2 == 0 or args.smooth_window > n):
        parser.error('--smooth-window must be 0 or an odd integer between 3 and the input frame count')
    beta_values = np.load(args.betas, allow_pickle=False).reshape(-1) if args.betas else np.median(
        params['betas'].detach().cpu().numpy().reshape(-1, params['betas'].shape[-1]), axis=0)
    betas = torch.as_tensor(beta_values, dtype=torch.float32)[None]
    height = args.human_height if args.human_height is not None else 1.66 + .1 * float(betas[0, 0])
    if height <= 0 or (args.lower_body_scale is not None and args.lower_body_scale <= 0):
        parser.error('Height and scale must be positive')
    bm = smplx.create(str(args.body_models), 'smplx', gender='neutral', use_pca=False,
                      batch_size=n, num_betas=betas.shape[-1])
    with torch.no_grad():
        human = bm(betas=betas.expand(n, -1), body_pose=params['body_pose'].float(),
                   global_orient=params['global_orient'].float(), transl=params['transl'].float(),
                   left_hand_pose=torch.zeros(n, 45), right_hand_pose=torch.zeros(n, 45),
                   jaw_pose=torch.zeros(n, 3), leye_pose=torch.zeros(n, 3), reye_pose=torch.zeros(n, 3),
                   expression=torch.zeros(n, 10), return_full_pose=True)
    frames, _ = get_gvhmr_data_offline_fast(
        dict(pose_body=params['body_pose'].numpy(), mocap_frame_rate=torch.tensor(args.input_fps)),
        bm, human, tgt_fps=args.input_fps)

    # Register explicit assets instead of relying on GMR's built-in robot paths.
    robot = 'documented_target'
    ROBOT_XML_DICT[robot] = args.mjcf.resolve()
    IK_CONFIG_DICT['smplx'][robot] = args.ik_config.resolve()
    retarget = GeneralMotionRetargeting(src_human='smplx', tgt_robot=robot,
        actual_human_height=height, solver='daqp', use_velocity_limit=False, verbose=False)
    if args.lower_body_scale is not None:
        for name in ['pelvis', 'left_hip', 'right_hip', 'left_knee', 'right_knee', 'left_foot', 'right_foot']:
            retarget.human_scale_table[name] = args.lower_body_scale
    model = retarget.model
    contract = json.loads(args.contract.read_text())
    names, bodies = contract['joint_names'], contract['body_names']
    if len(set(names)) != len(names) or len(set(bodies)) != len(bodies):
        parser.error('Contract contains duplicate names')
    joints = [model.joint(k).id for k in names]
    bids = [model.body(k).id for k in bodies]
    if any(model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE for j in joints):
        parser.error('This example exports scalar hinge joints only')
    roots = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
             and model.jnt_bodyid[j] == bids[0]]
    if len(roots) != 1:
        parser.error('The first contract body must own the robot free joint')
    root = int(model.jnt_qposadr[roots[0]])
    qa = model.jnt_qposadr[joints]
    for _ in range(10):
        retarget.retarget(copy.deepcopy(frames[0]))
    raw = np.stack([retarget.retarget(copy.deepcopy(frame)) for frame in frames])
    if not np.isfinite(raw).all():
        raise ValueError('Non-finite GMR output')
    filtered = raw.copy()
    # Root rotations are interpolated on SO(3), not as scalar joint angles.
    columns = np.r_[np.arange(root, root + 3), qa]
    if args.smooth_window:
        filtered[:, columns] = savgol_filter(raw[:, columns], args.smooth_window, 2, axis=0)
    times = np.arange(n) / args.input_fps
    selected_times = args.start + np.arange(count) / args.output_fps
    qpos = np.tile(model.qpos0, (count, 1))
    qpos[:, columns] = PchipInterpolator(times, filtered[:, columns], axis=0)(selected_times)
    rotation = Slerp(times, Rotation.from_quat(raw[:, root+3:root+7], scalar_first=True))(selected_times)
    yaw = Rotation.from_euler('z', args.heading_deg, degrees=True)
    qpos[:, root+3:root+7] = (yaw * rotation).as_quat(scalar_first=True)
    qpos[:, root:root+3] = yaw.apply(qpos[:, root:root+3])
    qpos[:, root:root+2] -= qpos[0, root:root+2].copy()
    qpos[:, root+2] += args.ground_offset
    limits = model.jnt_range[joints]
    limited = model.jnt_limited[joints].astype(bool)
    limit_violation = float(np.maximum(0, np.maximum(
        limits[limited, 0] - qpos[:, qa[limited]], qpos[:, qa[limited]] - limits[limited, 1])).max(initial=0))
    qpos[:, qa[limited]] = np.clip(qpos[:, qa[limited]], limits[limited, 0], limits[limited, 1])
    data = mujoco.MjData(model)
    positions, quaternions = [], []
    for row in qpos:
        data.qpos[:] = row
        mujoco.mj_forward(model, data)
        positions.append(data.xpos[bids].copy())
        quaternions.append(data.xquat[bids].copy())
    pos = np.asarray(positions, dtype=np.float32)
    quat = np.asarray(quaternions, dtype=np.float32)
    jp = qpos[:, qa].astype(np.float32)
    dt = 1 / args.output_fps
    # R_next * R_previous^-1 gives angular velocity in the world frame.
    rotations = Rotation.from_quat(quat.reshape(-1, 4), scalar_first=True).as_matrix().reshape(count, len(bodies), 3, 3)
    relative = rotations[2:] @ rotations[:-2].swapaxes(-1, -2)
    omega = Rotation.from_matrix(relative.reshape(-1, 3, 3)).as_rotvec().reshape(count-2, len(bodies), 3) / (2*dt)
    omega = np.concatenate([omega[:1], omega, omega[-1:]])
    arrays = dict(fps=np.array([args.output_fps], dtype=np.int64), joint_pos=jp,
        joint_vel=np.gradient(jp, dt, axis=0).astype(np.float32), body_pos_w=pos, body_quat_w=quat,
        body_lin_vel_w=np.gradient(pos, dt, axis=0).astype(np.float32), body_ang_vel_w=omega.astype(np.float32))
    if not all(np.isfinite(a).all() for a in arrays.values()):
        raise ValueError('Non-finite export')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(args.output, **arrays)
    np.save(args.output.with_suffix('.qpos.npy'), qpos)
    report = dict(status='RAW_REQUIRES_REVIEW', frames=count, fps=args.output_fps,
        sample_duration_s=(count-1)*dt, source_sample_times_s=[float(selected_times[0]), float(selected_times[-1])],
        joint_names=names, body_names=bodies, shared_smpl_betas=beta_values.tolist(),
        human_height_m=height, limits_clipped_max_rad=limit_violation,
        max_joint_speed_rad_s=float(np.abs(arrays['joint_vel']).max()),
        velocity_limits_checked=False, contacts_checked=False, dynamic_tracking='NOT_TESTED',
        arguments={k:str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
        hashes={k:digest(v) for k,v in dict(prediction=args.prediction, mjcf=args.mjcf,
            ik_config=args.ik_config, contract=args.contract, output=args.output).items()},
        versions={k:importlib.metadata.version(k) for k in ['torch','smplx','mujoco','mink','qpsolvers','daqp','numpy','scipy']})
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(dict(output=str(args.output), frames=count, status=report['status'])))


if __name__ == '__main__':
    main()
