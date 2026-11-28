"""Compose the physical G1 port. Only an active episode opens robot transports."""
from __future__ import annotations

from collections import deque
from contextlib import ExitStack, contextmanager
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np

from atlas_harness.core.execution import RobotStateSample
from atlas_harness.core.geometry import quaternion_multiply, quaternion_rotate, slerp
from .body_dds import G1BodyDDS
from .camera_zmq import ZmqCameraClient
from .hand_revo2_zmq import Revo2ZmqHand
from .state_estimator import G1OdomEstimator


class G1RealAdapter:
    deferred_feedback = True
    episode_seed = None  # A physical robot does not have a randomized reset.

    def __init__(self, root, settings, *, cancel=None):
        self.root = Path(root)
        self.settings = settings
        self.cancel = cancel
        self._resources = None
        self._configured = False
        self._closed = False
        self._history = deque(maxlen=128)
        self.last_hand_feedback = None

    def configure_tracker(self, tracker, control, robot):
        if self._resources is not None or self._closed:
            raise RuntimeError("cannot configure a running or closed G1 backend")
        odom = self.settings["odom"]
        self.transport = self.settings["body_transport"]
        self.estimator = G1OdomEstimator(
            tracker.reference_fk, tracker.joint_names, tracker.body_names,
            velocity_frame=odom["velocity_frame"], frames_aligned=odom["frames_aligned"],
            odom_timeout_s=odom["timeout_s"], state_timeout_s=self.transport["state_timeout_s"],
            max_skew_s=odom["max_skew_s"],
        )
        extrinsics = self.settings["camera"]["extrinsics"]
        if not extrinsics or extrinsics.get("parent_link") not in tracker.body_names:
            raise ValueError("camera extrinsics must name a tracked parent link")
        self._parent = extrinsics["parent_link"]
        self._offset = np.asarray(extrinsics["position_m"], dtype=float)
        self._rotation = np.asarray(extrinsics["quaternion_wxyz"], dtype=float)
        if (self._offset.shape != (3,) or not np.isfinite(self._offset).all()
                or self._rotation.shape != (4,) or not np.isclose(np.linalg.norm(self._rotation), 1.0)):
            raise ValueError("camera extrinsics require a finite translation and unit optical quaternion")
        xml = ET.parse(self.root / control["robot_xml"]).getroot()
        compiler = xml.find("compiler")
        if compiler is None or compiler.get("angle") != "radian":
            raise ValueError("expected the G1 kinematics model's joint ranges in radians")
        self._limits = {j.get("name"): tuple(map(float, j.attrib["range"].split()))
                        for j in xml.findall(".//worldbody//joint[@range]")}
        self.joint_limits(tracker.joint_names)
        self._robot = robot
        self._boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self._configured = True

    def joint_limits(self, names):
        limits = np.asarray([self._limits[name] for name in names], dtype=float)
        if (len(set(names)) != len(names) or limits.shape != (len(names), 2)
                or not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1])):
            raise ValueError("invalid named G1 kinematic joint ranges")
        return limits

    def _camera_time(self, metadata):
        if metadata["host_boot_id"] == self._boot_id:
            return metadata["host_monotonic_ns"] * 1e-9
        return None

    def _camera_pose(self, state):
        position, rotation = state.body_pose_w[self._parent]
        return (position + quaternion_rotate(rotation, self._offset),
                quaternion_multiply(rotation, self._rotation))

    def _state_at(self, timestamp):
        """Interpolate bracketed measured poses on the local receipt/dequeue clock."""
        after = None
        for before in reversed(self._history):
            if before.sim_time_s == timestamp:
                return before
            if before.sim_time_s < timestamp:
                if after is None:
                    return None
                dt = after.sim_time_s - before.sim_time_s
                if dt > self.transport["state_timeout_s"]:
                    return None
                fraction = (timestamp - before.sim_time_s) / dt

                def lerp(a, b):
                    return a + fraction * (b - a)

                poses = {name: (lerp(p, after.body_pose_w[name][0]), slerp(r, after.body_pose_w[name][1], fraction))
                         for name, (p, r) in before.body_pose_w.items()}
                return RobotStateSample(
                    sim_time_s=timestamp, joint_names=before.joint_names,
                    joint_position=lerp(before.joint_position, after.joint_position),
                    joint_velocity=lerp(before.joint_velocity, after.joint_velocity),
                    root_position_w=lerp(before.root_position_w, after.root_position_w),
                    root_quaternion_wxyz=slerp(before.root_quaternion_wxyz, after.root_quaternion_wxyz, fraction),
                    root_angular_velocity_body=lerp(before.root_angular_velocity_body, after.root_angular_velocity_body),
                    body_pose_w=poses, fell=before.fell or after.fell,
                    root_linear_velocity_w=lerp(before.root_linear_velocity_w, after.root_linear_velocity_w),
                )
            after = before
        return None

    def begin_episode(self):
        if self._closed or self._resources is not None or not self._configured:
            raise RuntimeError("G1 episode requires an idle, configured backend")
        self._history.clear()
        self.estimator.reset()
        self._frame = 0
        self.last_hand_feedback = None
        self._armed = False
        self._resources = ExitStack()
        try:
            self.body = G1BodyDDS(
                self._robot["joint_names"], self._robot["stiffness"], self._robot["damping"],
                interface=self.settings["network_interface"], domain_id=self.settings["dds_domain_id"],
                odom_topic=self.settings["odom"]["topic"], odom_callback=self.estimator.update_odom,
                send_hz=self.transport["send_hz"], command_timeout_s=self.transport["command_timeout_s"],
                state_timeout_s=self.transport["state_timeout_s"], health_check=self.estimator.healthy,
            )
            self._resources.callback(self.body.close)
            self.body.start()
            deadline = time.monotonic() + self.transport["startup_timeout_s"]
            while True:
                self._check_cancel()
                try:
                    low_state = self.body.latest_state()
                    if self.estimator.healthy():
                        state = self.estimator.estimate(low_state)
                        break
                except RuntimeError as exc:
                    if time.monotonic() >= deadline:
                        raise TimeoutError("no paired lowstate and odometry during G1 initialization") from exc
                if time.monotonic() >= deadline:
                    raise TimeoutError("no current G1 odometry during initialization")
                time.sleep(.005)
            if state.fell:
                raise RuntimeError("G1 pelvis at or below fall height at episode start")
            self._history.append(state)
            camera = self.settings["camera"]
            self.camera = ZmqCameraClient(
                camera["endpoint"], rgb_key=camera["rgb_key"], depth_key=camera["depth_key"],
                intrinsics=camera["intrinsics"], clock_mapper=self._camera_time,
                state_at=self._state_at, optical_pose=self._camera_pose,
            )
            self._resources.callback(self.camera.close)
            self.camera.start()
            self.hand = Revo2ZmqHand(**self.settings["hand_transport"])
            self.hand.start()
            self._resources.callback(self.hand.close)
            # Stop the faster body sender before closing the hand and camera.
            self._resources.callback(self.body.disarm)
            return state
        except BaseException:
            self.end_episode()
            raise

    def _check_cancel(self):
        if self.cancel is not None and self.cancel.is_set():
            raise InterruptedError("G1 episode cancelled")

    def read_state(self):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        if self.body.fault:
            raise RuntimeError(f"G1 body transport fault: {self.body.fault}")
        low_state = self.body.latest_state()
        state = self.estimator.estimate(low_state)
        if not self._history or state.sim_time_s > self._history[-1].sim_time_s:
            self._history.append(state)
        feedback = self.hand.latest_feedback()
        if feedback is not None:
            self.last_hand_feedback = feedback
        return state

    def send_command(self, command):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        try:
            self._check_cancel()
            if not self._armed:
                self.body.arm()
                self._armed = True
            if not self.hand.send_command(command.hand_normalized, control_frame_index=self._frame):
                raise RuntimeError("could not publish the current Revo2 command")
            sent_at = self.body.set_command(command.body_targets)
            self._frame += 1
            return sent_at
        except BaseException:
            self.end_episode()
            raise

    def latest_capture(self, *, episode_id, spec_version):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        return self.camera.latest_capture(episode_id=episode_id, spec_version=spec_version)

    def evaluate_task_geometry(self):
        return {"status": "unknown", "geometry_success": None}

    def end_episode(self):
        resources, self._resources = self._resources, None
        if resources is not None:
            resources.close()
        self._history.clear()

    def close(self):
        self._closed = True
        self.end_episode()


@contextmanager
def launch_g1_real(root, *, raw_task_config, cancel=None, **_):
    adapter = G1RealAdapter(root, raw_task_config, cancel=cancel)
    try:
        yield adapter
    finally:
        adapter.close()
