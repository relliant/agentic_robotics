"""Capture one synchronized, read-only G1 RGB-D observation on the robot.

Timestamps are host dequeue/receipt times, not sensor exposure times. This tool
only subscribes to existing streams; it never arms or publishes robot commands.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
from pathlib import Path
from threading import Lock
import time
import uuid

import numpy as np

from atlas_harness.adapters.g1_real.body_dds import G1BodyDDS
from atlas_harness.adapters.g1_real.camera_zmq import decode_camera_packet
from atlas_harness.app.composition import read_config
from atlas_harness.core.geometry import quaternion_multiply, quaternion_rotate, slerp
from atlas_harness.storage.tasks import load_execution_config

ROOT = Path(__file__).resolve().parents[2]


def bracket(samples, timestamp):
    for a, b in zip(samples, samples[1:]):
        if a['timestamp_s'] <= timestamp <= b['timestamp_s']:
            dt = b['timestamp_s'] - a['timestamp_s']
            if dt > 0:
                return a, b, (timestamp - a['timestamp_s']) / dt
    return None


def interpolate(a, b, fraction, key):
    return (np.asarray(a[key]) * (1 - fraction) + np.asarray(b[key]) * fraction).tolist()


def pose(position, quaternion):
    return {'position_m': np.asarray(position).tolist(), 'quaternion_wxyz': np.asarray(quaternion).tolist()}


def compute_poses(q, quat, robot, control, hands, camera):
    import torch
    from scipy.spatial.transform import Rotation
    from atlas_harness.adapters.scalebfm.features import KinematicTree, quat_apply, quat_mul
    names = tuple(robot['joint_names'])
    bodies = tuple(control['selected_body_names'])
    tree = KinematicTree.from_xml(ROOT / control['robot_xml'], names, bodies, device='cpu', dtype=torch.float64)
    with torch.inference_mode():
        p, r = tree.selected_fk(torch.tensor([q], dtype=torch.float64))
        root = torch.tensor(quat, dtype=torch.float64).reshape(1, 1, 4).expand(-1, len(bodies), -1)
        p, r = quat_apply(root, p)[0].numpy(), quat_mul(root, r)[0].numpy()
    links = {name: (p[i], r[i]) for i, name in enumerate(bodies)}
    result = {'pelvis': pose([0, 0, 0], quat)}
    for side in ('left', 'right'):
        h = hands['hands'][side]
        mount, tcp = h['mount'], h['tcp']
        xyzw = Rotation.from_euler('xyz', mount['rpy_rad']).as_quat()
        mq = xyzw[[3, 0, 1, 2]]
        offset = np.asarray(mount['xyz_m']) + quaternion_rotate(mq, np.asarray(tcp['xyz_m']))
        wp, wr = links[mount['parent_link']]
        result[side + '_tcp'] = pose(wp + quaternion_rotate(wr, offset),
                                      quaternion_multiply(wr, quaternion_multiply(mq, tcp['quat_wxyz'])))
    ext = camera['extrinsics']
    cp, cr = links[ext['parent_link']]
    optical = pose(cp + quaternion_rotate(cr, ext['position_m']), quaternion_multiply(cr, ext['quaternion_wxyz']))
    return result, optical


def capture(settings, timeout):
    import zmq
    robot = read_config(settings['body_config'])
    low, odom, lock = deque(maxlen=1024), deque(maxlen=1024), Lock()

    def receive_odom(msg):
        t = time.monotonic()
        try:
            p, v = np.asarray(msg.position, dtype=float), np.asarray(msg.velocity, dtype=float)
            if p.shape != (3,) or v.shape != (3,) or not np.isfinite(p).all() or not np.isfinite(v).all():
                raise ValueError('invalid odometry position or velocity')
            row = {'timestamp_s': t, 'position': p.tolist(), 'velocity': v.tolist()}
        except Exception:
            with lock:
                odom.clear()
            return
        with lock:
            odom.append(row)

    class ReadOnlyBody(G1BodyDDS):
        def _on_state(self, msg):
            super()._on_state(msg)
            with self._lock:
                s = self._state
                if s is not None:
                    row = {'timestamp_s': s.timestamp, 'tick': s.tick, 'q_rad': s.joint_position.tolist(),
                           'dq_rad_s': s.joint_velocity.tolist(), 'quaternion_wxyz': s.quaternion_wxyz.tolist(),
                           'gyro_rad_s': s.angular_velocity_body.tolist()}
                    with lock:
                        if not low or row['tick'] != low[-1]['tick']:
                            low.append(row)
                else:
                    with lock:
                        low.clear()

    body = ReadOnlyBody(robot['joint_names'], robot['stiffness'], robot['damping'],
                        interface=settings['network_interface'], domain_id=settings['dds_domain_id'],
                        odom_topic=settings['odom']['topic'], odom_callback=receive_odom)
    camera = settings['camera']
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    pending = deque(maxlen=32)
    try:
        body.start()
        with zmq.Context() as context, context.socket(zmq.SUB) as sub:
            sub.setsockopt(zmq.LINGER, 0)
            sub.setsockopt(zmq.SUBSCRIBE, b'')
            sub.setsockopt(zmq.CONFLATE, 1)
            sub.connect(camera['endpoint'])
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if sub.poll(10):
                    sample = decode_camera_packet(sub.recv(), rgb_key=camera['rgb_key'],
                                                  depth_key=camera['depth_key'], intrinsics=camera['intrinsics'])
                    if sample.metadata['host_boot_id'] != boot:
                        raise ValueError('camera boot identity differs from local host')
                    pending.append(sample)
                with lock:
                    ls, os = tuple(low), tuple(odom)
                for sample in tuple(pending):
                    t = sample.metadata['host_monotonic_ns'] * 1e-9
                    lb, ob = bracket(ls, t), bracket(os, t)
                    if lb is None or ob is None:
                        continue
                    a, b, f = lb
                    q = interpolate(a, b, f, 'q_rad')
                    quat = slerp(np.asarray(a['quaternion_wxyz']), np.asarray(b['quaternion_wxyz']), f)
                    control = read_config(settings['tracker_config'])
                    hands = read_config(settings['hand_config'])
                    poses, optical = compute_poses(q, quat, robot, control, hands, camera)
                    valid = np.isfinite(sample.depth) & (sample.depth > 0)
                    if not valid.any():
                        raise ValueError('camera depth contains no valid pixels')
                    info = {'schema_version': 1, 'capture_id': uuid.uuid4().hex,
                            'frame_id': sample.metadata['frame_number'], 'timestamp_s': t,
                            'host_boot_id': boot, 'camera_metadata': sample.metadata,
                            'K': sample.intrinsic.tolist(), 'image_size_wh': [sample.rgb.shape[1], sample.rgb.shape[0]],
                            'rgb_file': 'rgb.png', 'depth_file': 'depth_m.npy',
                            'depth': {'units': 'm', 'aligned_to': camera['rgb_key'], 'invalid_value': 0,
                                      'valid_pixels': int(valid.sum())},
                            'clock_provenance': 'camera host monotonic after dequeue; DDS host monotonic callback receipt; not sensor exposure/acquisition times',
                            'coordinate_frame': 'capture-local pelvis origin, IMU gravity-aligned Z-up; horizontal yaw follows IMU heading; floor and world alignment unknown',
                            'calibration': 'nominal configured torso optical extrinsics and virtual hand TCP offsets; neither physically calibrated',
                            'lowstate': {'before': a, 'after': b, 'fraction': f, 'interpolated_q_rad': q,
                                         'interpolated_quaternion_wxyz': quat.tolist(), 'joint_names': list(robot['joint_names'])},
                            'odom': {'before': ob[0], 'after': ob[1], 'fraction': ob[2]},
                            'timing_skew_s': {'lowstate_before': a['timestamp_s'] - t, 'lowstate_after': b['timestamp_s'] - t,
                                              'odom_before': ob[0]['timestamp_s'] - t, 'odom_after': ob[1]['timestamp_s'] - t},
                            'measured_poses': poses, 'camera_optical_pose': optical}
                    return sample, info
            raise TimeoutError('no camera frame bracketed by valid lowstate and odometry receipt samples')
    finally:
        body.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execution-config', default='configs/execution/g1_edu_29dof_real.yaml')
    parser.add_argument('--output', required=True, help='new output directory on the board')
    parser.add_argument('--timeout', type=float, default=10)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be finite and positive')
    _, settings = load_execution_config(args.execution_config, project_root=ROOT)
    if settings['backend'] != 'g1_edu_real':
        parser.error('select a g1_edu_real execution configuration')
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=False)
    sample, info = capture(settings, args.timeout)
    import cv2
    if not cv2.imwrite(str(output / 'rgb.png'), sample.rgb[..., ::-1]):
        raise RuntimeError('failed to write RGB image')
    np.save(output / 'depth_m.npy', sample.depth, allow_pickle=False)
    (output / 'observation.json').write_text(json.dumps(info, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'capture_id': info['capture_id'], 'output': str(output), 'frame_id': info['frame_id']}))


if __name__ == '__main__':
    main()
