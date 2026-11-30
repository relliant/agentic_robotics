"""Compose the physical G1 port. Only an active episode opens robot transports."""
from __future__ import annotations

from collections import deque
from copy import deepcopy
from contextlib import ExitStack, contextmanager
from pathlib import Path
import threading
import xml.etree.ElementTree as ET

import numpy as np

from atlas_harness.core.execution import RobotStateSample
from atlas_harness.core.geometry import quaternion_multiply, quaternion_rotate, slerp
from .body_lcm import G1BodyLCM
from .camera_zmq import ZmqCameraClient
from .hand_revo2_zmq import Revo2ZmqHand
from .state_estimator import G1OdomEstimator


class G1RealAdapter:
    deferred_feedback = True
    episode_seed = None  # A physical robot does not have a randomized reset.

    def __init__(self, root, settings, *, cancel=None, body_factory=G1BodyLCM):
        self.root = Path(root)
        self.settings = settings
        self.cancel = cancel
        self._body_factory = body_factory
        self._control_owner = None
        self.body_calibration = None
        self._resources = None
        self._configured = False
        self._closed = False
        self._history = deque(maxlen=128)
        self.last_hand_feedback = None
        self._task_lock = threading.Lock()
        self._task_resources = None
        self.camera = self.hand = None
        self.last_lowstate_tick = None
        self.body_send_count = 0
        self._hand_commanded = False

    def bind_control_owner(self, channel):
        if self._resources is not None or self._closed:
            raise RuntimeError("cannot bind owner to an active or closed adapter")
        self._control_owner = channel

    def configure_tracker(self, tracker, control, robot):
        if self._resources is not None or self._closed:
            raise RuntimeError("cannot configure a running or closed G1 backend")
        odom = self.settings["odom"]
        self.transport = self.settings["body_transport"]
        self.estimator = G1OdomEstimator(
            tracker.reference_fk, tracker.joint_names, tracker.body_names,
            velocity_frame=odom["velocity_frame"], frames_aligned=odom["frames_aligned"],
            vertical_velocity=odom.get("vertical_velocity"),
            odom_to_imu_yaw_rad=odom.get("odom_to_imu_yaw_rad"),
        )
        self._tracker_body_names = tuple(tracker.body_names)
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
        for before in reversed(tuple(self._history)):
            if before.sim_time_s == timestamp:
                return before
            if before.sim_time_s < timestamp:
                if after is None:
                    return None
                dt = after.sim_time_s - before.sim_time_s
                if dt <= 0:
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

    def begin_episode(self, *, body_only=False):
        if self._closed or self._resources is not None or not self._configured:
            raise RuntimeError("G1 episode requires an idle, configured backend")
        self._history.clear()
        self.estimator.reset()
        self._frame = 0
        self.last_hand_feedback = None
        self._armed = False
        self._resources = ExitStack()
        try:
            if self._control_owner is None and self._body_factory is G1BodyLCM:
                raise RuntimeError("native body requires an exclusive control owner")
            self.body = self._body_factory(
                self._robot["joint_names"], self._robot["stiffness"], self._robot["damping"],
                root=self.root, executable=self.transport["native_executable"],
                process_factory=(self._control_owner.start_low_level if self._control_owner is not None else None),
                backend=self.transport.get("backend", "unitree"),
                interface=self.settings["network_interface"], domain_id=self.settings["dds_domain_id"],
                odom_topic=self.settings["odom"]["topic"],
            )
            self._resources.callback(self.body.close)
            self.body.start()
            self._check_cancel()
            low_state = self.body.wait_for_state(cancel_event=self.cancel)
            state = self.body.estimate(self.estimator, low_state)
            if state.fell:
                raise RuntimeError("G1 pelvis at or below fall height at episode start")
            self.last_lowstate_tick = low_state.tick
            self.body_send_count = 0
            self._history.append(state)
            self._resources.callback(self.body.disarm)
            if not body_only:
                self.attach_task_transports()
            return state
        except BaseException:
            self.end_episode()
            raise

    def attach_task_transports(self, *, cancel_event=None):
        """Prepare task I/O outside the control thread, then publish it atomically."""
        with self._task_lock:
            if self._resources is None or self._task_resources is not None or getattr(self, '_attaching', False):
                raise RuntimeError("G1 task transports require an active unattached episode")
            self._attaching = True
            episode_resources = self._resources
        resources = ExitStack()
        try:
            camera_config = self.settings["camera"]
            extrinsics = camera_config["extrinsics"]
            if not extrinsics or extrinsics.get("parent_link") not in self._tracker_body_names:
                raise ValueError("camera extrinsics must name a tracked parent link")
            self._parent = extrinsics["parent_link"]
            self._offset = np.asarray(extrinsics["position_m"], dtype=float)
            self._rotation = np.asarray(extrinsics["quaternion_wxyz"], dtype=float)
            if (self._offset.shape != (3,) or not np.isfinite(self._offset).all()
                    or self._rotation.shape != (4,) or not np.isfinite(self._rotation).all()
                    or not np.isclose(np.linalg.norm(self._rotation), 1.0)):
                raise ValueError("camera extrinsics require a finite translation and unit optical quaternion")
            camera = ZmqCameraClient(
                camera_config["endpoint"], rgb_key=camera_config["rgb_key"], depth_key=camera_config["depth_key"],
                intrinsics=camera_config["intrinsics"], clock_mapper=self._camera_time,
                state_at=self._state_at, optical_pose=self._camera_pose,
            )
            resources.callback(camera.close)
            camera.start()
            hand = Revo2ZmqHand(**self.settings["hand_transport"])
            resources.callback(lambda: hand.close(send_stop=self._hand_commanded))
            hand.start()
            self._check_cancel()
            if cancel_event is not None and cancel_event.is_set():
                raise InterruptedError("G1 task preparation cancelled")
            with self._task_lock:
                if self._resources is not episode_resources or self._closed:
                    raise RuntimeError("G1 episode ended while preparing task transports")
                self._hand_commanded = False
                self.camera, self.hand = camera, hand
                self._task_resources = resources.pop_all()
        finally:
            resources.close()
            with self._task_lock:
                self._attaching = False

    def detach_task_transports(self):
        """Discard prepared task resources without interrupting the body hold."""
        with self._task_lock:
            if getattr(self, '_attaching', False):
                raise RuntimeError("G1 task transports are being prepared or discarded")
            resources, self._task_resources = self._task_resources, None
            self.camera = self.hand = None
            self._attaching = True
        try:
            if resources is not None:
                resources.close()
        finally:
            with self._task_lock:
                self._hand_commanded = False
                self._attaching = False

    def _check_cancel(self):
        if self.cancel is not None and self.cancel.is_set():
            raise InterruptedError("G1 episode cancelled")

    @property
    def body_phase(self):
        body = getattr(self, 'body', None)
        if body is None:
            return 'idle'
        if body.fault:
            raise RuntimeError(f'G1 body transport fault: {body.fault}')
        return body.telemetry_snapshot()['phase']

    @property
    def body_write_ms(self):
        """Elapsed time of the last successful synchronous DDS Write, when available."""
        return getattr(getattr(self, 'body', None), 'last_write_ms', None)

    def has_new_lowstate(self):
        """Report a new valid sample without waiting or advancing the consumer."""
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        if self.body.fault:
            raise RuntimeError(f"G1 body transport fault: {self.body.fault}")
        sample = self.body.latest_state()
        return (self.last_lowstate_tick is None or
                0 < ((sample.tick - self.last_lowstate_tick) & 0xffffffff) < 0x80000000)

    def read_state(self, *, new_tick=False):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        if self.body.fault:
            raise RuntimeError(f"G1 body transport fault: {self.body.fault}")
        low_state = (self.body.wait_for_state(after_tick=self.last_lowstate_tick, cancel_event=self.cancel)
                     if new_tick else self.body.latest_state())
        if new_tick:
            self.last_lowstate_tick = low_state.tick
        state = self.body.estimate(self.estimator, low_state)
        if not self._history or state.sim_time_s > self._history[-1].sim_time_s:
            self._history.append(state)
        with self._task_lock:
            if self.hand is not None:
                feedback = self.hand.latest_feedback()
                if feedback is not None:
                    self.last_hand_feedback = feedback
        return state

    def prepare_body_takeover(self, *, cancel_event=None, progress_callback=None):
        """Acquire low-level control before deriving commands from a fresh state."""
        if self._resources is None or self._armed:
            raise RuntimeError("G1 takeover requires an active unarmed episode")
        self._check_cancel()
        class _Cancellation:
            def is_set(inner):
                return ((self.cancel is not None and self.cancel.is_set()) or
                        (cancel_event is not None and cancel_event.is_set()))
        event = _Cancellation()
        try:
            self.body.arm(cancel_event=event, progress_callback=progress_callback)
            self._check_cancel()
            self.body_calibration = self.body.calibration_state(self.estimator)
            if self.body_calibration is None:
                raise RuntimeError("native body did not provide the first-R2 calibration")
            self.last_lowstate_tick = self.body.latest_state().tick
            self._armed = True
        except BaseException:
            self.end_episode()
            raise

    def send_command(self, command):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        try:
            self._check_cancel()
            if not self._armed:
                raise RuntimeError("G1 body takeover must be prepared before computing a command")
            with self._task_lock:
                if self.hand is None:
                    raise RuntimeError("G1 task hand transport is not attached")
                self._check_cancel()
                # A failed send may still have reached the transport; stop on close.
                self._hand_commanded = True
                if not self.hand.send_command(command.hand_normalized, control_frame_index=self._frame):
                    raise RuntimeError("could not publish the current Revo2 command")
            sent_at = self.body.set_command(command.body_targets, cancel_event=self.cancel)
            self.body_send_count += 1
            self._frame += 1
            return sent_at
        except BaseException:
            self.end_episode()
            raise

    def send_body_command(self, targets):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        try:
            self._check_cancel()
            if not self._armed:
                raise RuntimeError("G1 body takeover must be prepared before computing a command")
            sent_at = self.body.set_command(targets, cancel_event=self.cancel)
            self.body_send_count += 1
            return sent_at
        except BaseException:
            self.end_episode()
            raise

    def telemetry_snapshot(self):
        """Nonconsuming transport snapshot for a separate monitor thread."""
        body = getattr(self, "body", None)
        with self._task_lock:
            hand, camera = self.hand, self.camera
            hand_snapshot = None if hand is None else {
                "transmitted": deepcopy(hand.last_transmitted),
                "feedback": deepcopy(hand.last_feedback),
                "feedback_received_monotonic_s": hand.last_feedback_received_monotonic_s,
            }
        return {"body": None if body is None else body.telemetry_snapshot(),
                "hand": hand_snapshot,
                "camera": None if camera is None else camera.telemetry_snapshot()}

    def camera_preview_snapshot(self):
        with self._task_lock:
            camera = self.camera
        return None if camera is None else camera.preview_snapshot()

    def camera_receipt_watermark(self):
        with self._task_lock:
            camera = self.camera
        return None if camera is None else camera.receipt_watermark()

    def latest_capture(self, *, episode_id, spec_version, after_receipt_watermark=None):
        if self._resources is None:
            raise RuntimeError("G1 episode is inactive")
        with self._task_lock:
            camera = self.camera
            if camera is None:
                return None
            if after_receipt_watermark is None:
                return camera.latest_capture(episode_id=episode_id, spec_version=spec_version)
            return camera.latest_capture(episode_id=episode_id, spec_version=spec_version,
                                         after_receipt_watermark=after_receipt_watermark)

    def evaluate_task_geometry(self):
        return {"status": "unknown", "geometry_success": None}

    def end_episode(self):
        with self._task_lock:
            resources, self._resources = self._resources, None
            task_resources, self._task_resources = self._task_resources, None
            self.camera = self.hand = None
        try:
            if resources is not None:
                resources.close()
        finally:
            try:
                if task_resources is not None:
                    task_resources.close()
            finally:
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
