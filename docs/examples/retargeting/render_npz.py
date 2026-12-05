#!/usr/bin/env python3
"""Render named-joint NPZ motion through MuJoCo FK; no dynamics or training."""
import argparse
import json
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--npz', type=Path, required=True)
    parser.add_argument('--mjcf', type=Path, required=True)
    parser.add_argument('--contract', type=Path, default=Path(__file__).with_name('a3_motion_contract.json'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    parser.add_argument('--azimuth', type=float, default=-145)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output exists; choose a new path')
    os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco
    import numpy as np

    model = mujoco.MjModel.from_xml_path(str(args.mjcf))
    data = mujoco.MjData(model)
    contract = json.loads(args.contract.read_text())
    motion = dict(np.load(args.npz, allow_pickle=False))
    fps = float(np.asarray(motion['fps']).reshape(-1)[0])
    qa = model.jnt_qposadr[[model.joint(n).id for n in contract['joint_names']]]
    root_body = model.body(contract['body_names'][0]).id
    roots = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
             and model.jnt_bodyid[j] == root_body]
    if len(roots) != 1:
        parser.error('Expected one free joint on the first contract body')
    root = model.jnt_qposadr[roots[0]]
    bids = [model.body(n).id for n in contract['body_names']]
    camera = mujoco.MjvCamera()
    camera.azimuth = args.azimuth; camera.elevation = -15; camera.distance = 3
    camera.lookat[:] = motion['body_pos_w'][:, 0].mean(axis=0)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    process = subprocess.Popen([args.ffmpeg, '-v', 'error', '-n', '-f', 'rawvideo',
        '-pix_fmt', 'rgb24', '-s', '640x480', '-r', str(fps), '-i', '-', '-an',
        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(args.output)], stdin=subprocess.PIPE)
    max_error = 0.
    try:
        with mujoco.Renderer(model, height=480, width=640) as renderer:
            for i, joints in enumerate(motion['joint_pos']):
                data.qpos[:] = model.qpos0
                data.qpos[root:root+3] = motion['body_pos_w'][i, 0]
                data.qpos[root+3:root+7] = motion['body_quat_w'][i, 0]
                data.qpos[qa] = joints
                mujoco.mj_forward(model, data)
                error = float(np.linalg.norm(data.xpos[bids]-motion['body_pos_w'][i], axis=1).max())
                if error > 2e-5:
                    raise ValueError(f'NPZ/model FK mismatch at frame {i}: {error} m')
                max_error = max(max_error, error)
                renderer.update_scene(data, camera)
                process.stdin.write(renderer.render().tobytes())
    finally:
        process.stdin.close()
        code = process.wait()
    if code:
        raise RuntimeError(f'FFmpeg exited with {code}')
    print(json.dumps(dict(output=str(args.output), frames=len(motion['joint_pos']), fps=fps, max_fk_error_m=max_error)))


if __name__ == '__main__':
    main()
