"""Inspect a single physical sensor stream on the robot using subscriptions only."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time
from threading import Lock

import numpy as np

from atlas_harness.app.composition import read_config
from atlas_harness.storage.tasks import load_execution_config
from atlas_harness.adapters.g1_real.body_dds import G1BodyDDS
from atlas_harness.adapters.g1_real.camera_zmq import decode_camera_packet
from atlas_harness.adapters.g1_real.hand_revo2_zmq import decode_feedback


ROOT = Path(__file__).resolve().parents[2]


def body_sample(settings, timeout):
    robot = read_config(settings["body_config"])
    latest_odom = None
    odom_error = None
    lock = Lock()

    def receive_odom(message):
        nonlocal latest_odom, odom_error
        try:
            position = np.asarray(message.position, dtype=float)
            velocity = np.asarray(message.velocity, dtype=float)
            if not (position.shape == velocity.shape == (3,) and np.isfinite(position).all()
                    and np.isfinite(velocity).all()):
                raise ValueError("invalid odometry position or velocity")
            sample = (time.monotonic(), position.tolist(), velocity.tolist())
            error = None
        except Exception as exc:
            sample, error = None, f"invalid odometry: {exc}"
        with lock:
            latest_odom, odom_error = sample, error

    body = G1BodyDDS(robot["joint_names"], robot["stiffness"], robot["damping"],
                     interface=settings["network_interface"], domain_id=settings["dds_domain_id"],
                     odom_topic=settings["odom"]["topic"], odom_callback=receive_odom)
    try:
        body.start()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                sample = body.latest_state()
            except RuntimeError:
                sample = None
            with lock:
                odom = latest_odom
            if sample is not None and odom is not None:
                return {"tick": sample.tick, "joint_names": sample.joint_names,
                        "q_rad": sample.joint_position.tolist(), "dq_rad_s": sample.joint_velocity.tolist(),
                        "imu_quaternion_wxyz": sample.quaternion_wxyz.tolist(),
                        "imu_gyroscope": sample.angular_velocity_body.tolist(),
                        "odom_position": odom[1], "odom_velocity": odom[2],
                        "lowstate_receipt_s": sample.timestamp, "odom_receipt_s": odom[0],
                        "lowstate_age_s": time.monotonic() - sample.timestamp,
                        "odom_age_s": time.monotonic() - odom[0],
                        "lowstate_minus_odom_receipt_s": sample.timestamp - odom[0]}
            time.sleep(.005)
        try:
            body.latest_state()
            lowstate_detail = "valid sample received"
        except RuntimeError as exc:
            lowstate_detail = str(exc)
        with lock:
            odom_detail = "valid sample received" if latest_odom is not None else (odom_error or "odometry unavailable: no sample received")
        raise TimeoutError(f"no valid lowstate and odometry pair: {lowstate_detail}; {odom_detail}")
    finally:
        body.close()


def zmq_sample(source, settings, timeout):
    import zmq
    camera = settings["camera"]
    endpoint = camera["endpoint"] if source == "camera" else settings["hand_transport"]["feedback_endpoint"]
    with zmq.Context() as context, context.socket(zmq.SUB) as subscriber:
        subscriber.setsockopt(zmq.LINGER, 0)
        subscriber.setsockopt(zmq.SUBSCRIBE, b"")
        subscriber.setsockopt(zmq.CONFLATE, 1)
        subscriber.connect(endpoint)
        if not subscriber.poll(math.ceil(timeout * 1000)):
            raise TimeoutError(f"no {source} packet received before timeout")
        payload = subscriber.recv()
    if source == "hands":
        feedback = decode_feedback(payload)
        return {"feedback_seq": feedback["feedback_seq"], "agent_boot_id": feedback["agent_boot_id"],
                "position_norm": {side: hand["position_norm"] for side, hand in feedback["hands"].items()}}
    frame = decode_camera_packet(payload, rgb_key=camera["rgb_key"], depth_key=camera["depth_key"],
                                 intrinsics=camera["intrinsics"])
    valid_depth = frame.depth[np.isfinite(frame.depth) & (frame.depth > 0)]
    return {"height": frame.rgb.shape[0], "width": frame.rgb.shape[1], "intrinsics": frame.intrinsic.tolist(),
            "valid_depth_pixels": int(valid_depth.size),
            "depth_range_m": [float(valid_depth.min()), float(valid_depth.max())] if valid_depth.size else None,
            "frame_number": frame.metadata["frame_number"], "host_monotonic_ns": frame.metadata["host_monotonic_ns"],
            "camera_on_this_boot": frame.metadata["host_boot_id"] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, choices=("body", "camera", "hands"))
    parser.add_argument("--execution-config", default="configs/execution/g1_edu_29dof_real.yaml")
    parser.add_argument("--timeout", type=float, default=5, help="seconds to wait for the requested sample")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    _, settings = load_execution_config(args.execution_config, project_root=ROOT)
    if settings["backend"] != "g1_edu_real":
        parser.error("select a g1_edu_real execution configuration")
    result = (body_sample(settings, args.timeout) if args.source == "body"
              else zmq_sample(args.source, settings, args.timeout))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
