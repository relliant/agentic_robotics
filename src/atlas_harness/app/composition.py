"""Concrete composition of measured robot state, references and frozen control.

The control loop has no network/perception waits. Scene creation and task-level
reference selection are explicit entry points, not import-time side effects.
"""
from __future__ import annotations

from collections import deque
from pathlib import Path
from time import monotonic, perf_counter
from typing import Any, Mapping
import numpy as np
import yaml

from atlas_harness.core.geometry import quaternion_conjugate, quaternion_multiply, quaternion_rotate, quaternion_yaw, rotate_se2
from atlas_harness.core.reference_entry import StartupEntryConfig, build_startup_entry
from atlas_harness.core.reference_manager import ReferenceFrame, align_motion_se2
from atlas_harness.core.grounding import RgbdFrame
from atlas_harness.core.execution import ControlCommand
from atlas_harness.core.reference_editor import PlannedTcpOffset, TcpReferenceBias


def project_root() -> Path:
    return Path(__file__).resolve().parents[3]


def read_config(path: str | Path) -> dict:
    with Path(path).open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError(f"configuration must be a mapping: {path}")
    return config


def project_path(value: str | Path, root: Path | None = None) -> Path:
    path = Path(value)
    return path if path.is_absolute() else (root or project_root()) / path


def frame_from_observation(observation, *, episode_id: int, spec_version: int) -> RgbdFrame:
    image = observation.rgbd
    # A sensor may recycle its storage while a background worker is running.
    return RgbdFrame(image.frame_id, episode_id, spec_version, image.sim_time_s,
                     np.array(image.rgb, copy=True), np.array(image.distance_to_image_plane, copy=True),
                     np.array(image.intrinsic_matrix, copy=True), np.array(image.camera_position_w, copy=True),
                     np.array(image.camera_quaternion_ros_wxyz, copy=True))


class TrackingLoop:
    """One measured transition per physical tick, with named body/hand separation.

    Task-level code must begin/finish attempts and select safe reference segments.
    Pending transitions are bounded in memory and labelled only on completion of
    an attempt, not prematurely labelled failures on every tick. This low-level
    composition alone is not an autonomous task application.
    """
    def __init__(self, simulator, tracker, references, hands: Mapping[str, Any],
                 hand_config: Mapping[str, Any], actor_controller, learner_worker,
                 *, pending_capacity: int = 4096,
                 startup_entry: StartupEntryConfig | None = None, startup_fk=None):
        import torch
        if pending_capacity < 1:
            raise ValueError("pending transition capacity must be positive")
        if set(hands) != {"left", "right"}:
            raise ValueError("both named hand controllers are required")
        self.torch = torch
        self.simulator, self.tracker, self.references = simulator, tracker, references
        if callable(getattr(simulator, "begin_episode", None)):
            self.execution = simulator
        else:
            from atlas_harness.adapters.sim_execution import SimExecution
            self.execution = SimExecution(simulator)
        self._deferred_transition = None
        self._control_mode = getattr(tracker, "mode", 7)
        self.targets = None
        if self.control_mode in (1, 2):
            from atlas_harness.core.sparse_targets import SparseTargets
            if references is not None or startup_entry is not None or startup_fk is not None:
                raise ValueError("sparse control must not own a motion catalog or startup bridge")
            self.targets = SparseTargets(self.control_mode)
        elif self.control_mode != 7 or references is None:
            raise ValueError("control requires mode 1/2 targets or mode 7 references")
        self._bias_anchor = None
        self._calibration_quaternion = None
        self._last_nominal_tcp = None
        if startup_entry is not None and not callable(startup_fk):
            raise ValueError("startup reference interpolation requires an explicit FK callable")
        self.startup_entry, self.startup_fk = startup_entry, startup_fk
        self._initial_reference_pending = False
        self.hands, self.hand_config = hands, hand_config
        self.actor, self.worker = actor_controller, learner_worker
        self.pending = deque(maxlen=pending_capacity)
        self.observation = None
        self.attempt_id = 0
        self.attempt_kind = ""
        self.attempt_index = 0
        self.dropped_transitions = 0
        self._active_attempt = False
        self._control_fault = False
        self._last_commanded_tcp = None
        self._last_effective_poses = None
        self._last_hand_command = None
        self._holding = False
        self.last_policy_timing = None
        self._last_policy_completed = None
        self._wrist_names = tuple(
            hand_config["hands"][s].get("mount", hand_config["hands"][s]["tcp"])["parent_link"]
            for s in ("left", "right"))
        self._wrist_tcp_offsets = np.stack([self._offset(s) for s in ("left", "right")])
        self._wrist_tcp_quaternions = np.stack([self._tcp_rotation(s) for s in ("left", "right")])
        self.bias = TcpReferenceBias()
        self.planned_offset = PlannedTcpOffset()

    @property
    def control_mode(self) -> int:
        return self._control_mode

    @property
    def planned_tcp_state(self) -> dict:
        if self.targets is not None:
            return self.targets.status
        return self.planned_offset.state(tick=self.tick_index)

    @property
    def target_status(self) -> dict:
        if self.targets is None:
            return {}
        bias = self.bias.world_offsets(self._bias_anchor[None], np.asarray([self.tick_index]))[0]
        return {**self.targets.status, "bias_world_m": bias.tolist(),
                "last_nominal_tcp_world_m": (None if self._last_nominal_tcp is None
                                             else self._last_nominal_tcp.reshape(2, 3).tolist()),
                "residual_world_m": (np.zeros((2, 3)).tolist() if self.actor is None else
                                     self.actor.residual.detach().cpu().reshape(2, 3).tolist()),
                "last_commanded_tcp_world_m": (None if self.commanded_tcp is None
                                               else self.commanded_tcp.reshape(2, 3).tolist()),
                "last_command_tick": None if self.commanded_tcp is None else self.tick_index - 1}

    def pause_hold(self) -> None:
        """Freeze the effective command, retaining the running control clock and history."""
        if self.targets is None:
            raise RuntimeError("pause hold requires sparse control")
        poses = self._last_effective_poses
        if poses is None:
            poses = self.targets.future(1)[0]
        self.targets.hold(poses)
        self.bias.reset()
        if self.actor is not None:
            self.actor.reset_residual()
        for hand in self.hands.values():
            hand.hold()
        self._holding = True

    def resume_commands(self) -> None:
        """Allow a newly activated action to replace the held hand commands."""
        self._holding = False

    def set_world_targets(self, targets: Mapping, *, duration_s: float | None = None) -> None:
        if self.targets is None:
            raise ValueError("world targets require a sparse control mode")
        self.targets.set_targets(targets, duration_s=duration_s)

    def set_planned_tcp_offset(self, target: np.ndarray) -> None:
        """Called at actual skill entry, never when the model merely queues it."""
        if self.targets is not None:
            raise ValueError("sparse world targets cannot mix reference-local offsets")
        self.planned_offset.set_target(target, tick=self.tick_index)

    @property
    def tick_index(self) -> int:
        return (self.references if self.targets is None else self.targets).elapsed_ticks

    @property
    def commanded_tcp(self) -> np.ndarray | None:
        return None if self._last_commanded_tcp is None else self._last_commanded_tcp.copy()

    def _offset(self, side: str) -> np.ndarray:
        from scipy.spatial.transform import Rotation
        hand = self.hand_config["hands"][side]
        tcp = hand["tcp"]
        if "mount" not in hand:
            return np.asarray(tcp["xyz_m"], dtype=float)
        mount = hand["mount"]
        rotation = Rotation.from_euler("xyz", mount["rpy_rad"])
        return np.asarray(mount["xyz_m"]) + rotation.apply(np.asarray(tcp["xyz_m"]))

    def _tcp_rotation(self, side: str) -> np.ndarray:
        from scipy.spatial.transform import Rotation
        hand = self.hand_config["hands"][side]
        quaternion = TcpReferenceBias._normalized_quaternions(
            np.asarray(hand["tcp"]["quat_wxyz"], dtype=float)[None])[0]
        if "mount" in hand:
            xyzw = Rotation.from_euler("xyz", hand["mount"]["rpy_rad"]).as_quat()
            quaternion = quaternion_multiply(xyzw[[3, 0, 1, 2]], quaternion)
        return quaternion

    def measured_poses_world(self, observation) -> dict:
        """Robot link/TCP poses only, tied to the supplied observation, never object GT."""
        poses = {}
        points = self._tcp(observation).reshape(2, 3)
        for index, (side, name) in enumerate(zip(("left", "right"), self._wrist_names)):
            rotation = quaternion_multiply(observation.body_pose_w[name][1], self._wrist_tcp_quaternions[index])
            rotation = TcpReferenceBias._normalized_quaternions(rotation[None])[0]
            poses[f"{side}_tcp"] = {"position_m": points[index].tolist(),
                                     "quaternion_wxyz": rotation.tolist()}
        root_quat = TcpReferenceBias._normalized_quaternions(
            np.asarray(observation.root_quaternion_wxyz)[None])[0]
        poses["pelvis"] = {"position_m": np.asarray(observation.root_position_w).tolist(),
                           "quaternion_wxyz": root_quat.tolist()}
        return poses

    def _state(self, observation):
        from atlas_harness.adapters.scalebfm.types import RobotState
        indices = [observation.joint_names.index(name) for name in self.tracker.joint_names]
        tensor = lambda value: self.torch.as_tensor(np.asarray(value).copy(), dtype=self.torch.float32).unsqueeze(0)
        return RobotState(tensor(observation.root_position_w), tensor(observation.root_quaternion_wxyz),
                          tensor(observation.root_angular_velocity_body), tensor(observation.joint_position[indices]),
                          tensor(observation.joint_velocity[indices]), self.tracker.joint_names)

    def _tcp(self, observation) -> np.ndarray:
        points = []
        for name, offset in zip(self._wrist_names, self._wrist_tcp_offsets):
            position, quaternion = observation.body_pose_w[name]
            points.append(position + quaternion_rotate(quaternion, offset))
        return np.asarray(points).reshape(6)

    def perception_capture(self, *, episode_id: int, spec_version: int, include_poses: bool = False,
                           after_receipt_watermark: tuple[int, float] | None = None):
        """Copy camera and measured TCP from one observation, never current targets."""
        if self.observation is None:
            raise RuntimeError("start_episode must precede perception capture")
        options = {"episode_id": episode_id, "spec_version": spec_version}
        if after_receipt_watermark is not None:
            options["after_receipt_watermark"] = after_receipt_watermark
        packet = self.execution.latest_capture(**options)
        if packet is None:
            return None
        image = packet.frame
        frame = RgbdFrame(image.frame_id, image.episode_id, image.spec_version, image.timestamp,
                          np.array(image.rgb, copy=True), np.array(image.depth, copy=True),
                          np.array(image.intrinsic, copy=True), np.array(image.camera_position, copy=True),
                          np.array(image.camera_quaternion_wxyz, copy=True))
        capture = (frame, self._tcp(packet.state).reshape(2, 3).copy())
        return (*capture, self.measured_poses_world(packet.state)) if include_poses else capture

    def start_episode(self, *, body_only: bool = False, cancel_event=None, progress_callback=None) -> None:
        if body_only and (self.control_mode != 2 or not callable(getattr(self.execution, "send_body_command", None))):
            raise ValueError("body-only hold requires a physical mode 2 execution port")
        if self.pending or self._active_attempt:
            raise RuntimeError("finish the active attempt before resetting an episode")
        self._initial_reference_pending = False
        self._deferred_transition = None
        self._calibration_quaternion = None
        self.last_policy_timing = None
        self._last_policy_completed = None
        self.observation = (self.execution.begin_episode(body_only=True) if body_only
                            else self.execution.begin_episode())
        prepare_takeover = getattr(self.execution, "prepare_body_takeover", None)
        self.tracker.reset(self._state(self.observation))
        self._initial_reference_pending = self.targets is None
        if self.targets is not None:
            poses = self.measured_poses_world(self.observation)
            self._bias_anchor = np.asarray(poses["pelvis"]["quaternion_wxyz"]).copy()
            if self.control_mode == 1:
                del poses["pelvis"]
            self.targets.reset(poses)
        if callable(prepare_takeover):
            # Warm the actual inference engine without publishing, then anchor the
            # hold to a fresh measurement and discard warmup action history.
            from atlas_harness.adapters.scalebfm.types import FutureReference
            names = tuple(self.tracker.body_names)
            if self.targets is None:
                poses = [self.observation.body_pose_w[name] for name in names]
                positions = np.broadcast_to(np.stack([pose[0] for pose in poses]), (6, len(names), 3)).copy()
                rotations = np.broadcast_to(np.stack([pose[1] for pose in poses]), (6, len(names), 4)).copy()
            else:
                positions, rotations = self._sparse_window(names)
            future = FutureReference(self.torch.as_tensor(positions, dtype=self.torch.float32).unsqueeze(0),
                                     self.torch.as_tensor(rotations, dtype=self.torch.float32).unsqueeze(0), names)
            self.tracker.act(self._state(self.observation), future)
            prepare_takeover(cancel_event=cancel_event, progress_callback=progress_callback)
            calibration = getattr(self.execution, "body_calibration", None)
            if calibration is not None:
                self._calibration_quaternion = TcpReferenceBias._normalized_quaternions(
                    np.asarray(calibration.root_quaternion_wxyz, dtype=float)[None])[0].copy()
            self.observation = self.execution.read_state(new_tick=True)
            if self.observation.fell:
                raise RuntimeError("G1 fell before body takeover")
            self.tracker.reset(self._state(self.observation))
            if self.targets is not None:
                poses = self.measured_poses_world(self.observation)
                self._bias_anchor = (np.asarray(poses["pelvis"]["quaternion_wxyz"]).copy()
                                     if self._calibration_quaternion is None else self._calibration_quaternion.copy())
                if self.control_mode == 1:
                    del poses["pelvis"]
                self.targets.reset(poses)
        if not body_only:
            for hand in self.hands.values():
                hand.reset()
        if self.actor is not None:
            self.actor.reset_residual()
        self.bias.reset()
        self.planned_offset.reset()
        self._control_fault = False
        self._last_commanded_tcp = None
        self._last_nominal_tcp = None
        self._last_effective_poses = None
        self._last_hand_command = None
        self._holding = False
        # Learner/worker and replay intentionally survive this reset. The task
        # starts its initial reference explicitly; attempts never call start().

    def start_standing(self, height_m: float, *, cancel_event=None, progress_callback=None) -> None:
        """Warm the body policy and interpolate from fresh state to upright FK."""
        from math import cos, sin
        if isinstance(height_m, bool) or not np.isfinite(height_m) or height_m <= 0:
            raise ValueError("standing height must be finite and positive")
        if self.control_mode != 2:
            raise ValueError("standing requires mode 2")
        self.start_episode(body_only=True, cancel_event=cancel_event, progress_callback=progress_callback)
        position = np.asarray(self.observation.root_position_w, dtype=float).copy()
        position[2] = height_m
        anchor = self.observation.root_quaternion_wxyz if self._calibration_quaternion is None else self._calibration_quaternion
        yaw = float(quaternion_yaw(anchor))
        rotation = np.array([cos(yaw / 2), 0., 0., sin(yaw / 2)])
        q = self.tracker.default_joint_pos.detach().cpu().numpy().reshape(1, -1)
        positions, rotations = self.tracker.reference_fk(q, position[None], rotation[None])
        targets = {"pelvis": {"position_m": position.tolist(), "quaternion_wxyz": rotation.tolist()}}
        for side, name, offset, tcp_rotation in zip(
                ("left", "right"), self._wrist_names, self._wrist_tcp_offsets, self._wrist_tcp_quaternions):
            index = self.tracker.body_names.index(name)
            wrist_pos, wrist_quat = positions[0, index], rotations[0, index]
            targets[f"{side}_tcp"] = {
                "position_m": (wrist_pos + quaternion_rotate(wrist_quat, offset)).tolist(),
                "quaternion_wxyz": quaternion_multiply(wrist_quat, tcp_rotation).tolist(),
            }
        self.set_world_targets(targets)

    def start_initial_reference(self, motion_id: str) -> None:
        """Prepare an episode-local entry once, before any physical control tick."""
        if not self._initial_reference_pending or self.observation is None or self._active_attempt:
            raise RuntimeError("initial reference entry is only allowed immediately after episode reset")
        hold = self.references.catalog()[motion_id]
        if not self.references.is_hold(motion_id):
            raise ValueError("initial reference must be a declared hold")
        observed = self.observation
        root = hold.body_index(str(hold.metadata.get("root_body", "pelvis")))
        yaw = float(quaternion_yaw(observed.root_quaternion_wxyz) - quaternion_yaw(hold.body_quat[0, root]))
        xy = observed.root_position_w[:2] - rotate_se2(hold.body_pos[0, root], yaw)[:2]
        entry = None
        if self.startup_entry is not None:
            velocities = observed.body_velocity_w
            if velocities is None or observed.root_linear_velocity_w is None:
                raise ValueError("startup entry needs measured link-origin velocities, not assumed zeros")
            order = [observed.joint_names.index(name) for name in hold.joint_names]
            poses = [observed.body_pose_w[name] for name in hold.body_names]
            twists = [velocities[name] for name in hold.body_names]
            start = ReferenceFrame(
                "measured_episode_start", 0, observed.sim_time_s,
                observed.joint_position[order], observed.joint_velocity[order],
                np.stack([pose[0] for pose in poses]), np.stack([pose[1] for pose in poses]),
                np.stack([twist[0] for twist in twists]), np.stack([twist[1] for twist in twists]), "unknown",
            )
            if not np.allclose(start.body_lin_vel[root], observed.root_linear_velocity_w, rtol=0, atol=1e-5):
                raise ValueError("root and named pelvis link-origin velocities disagree")
            entry = build_startup_entry(start, align_motion_se2(hold, xy, yaw),
                                        fk=self.startup_fk, config=self.startup_entry)
        # Alignment belongs to this episode boundary, never to feedback correction.
        self.references.start(motion_id, align_xy=xy, align_yaw=yaw, entry_motion=entry)
        self._initial_reference_pending = False

    def prepare_reference_entry(self, preview):
        """Build a reference-only bridge; never blend actor outputs or reset state."""
        if not preview.entry_required:
            return None
        from atlas_harness.core.reference_entry import build_reference_entry
        if self.startup_fk is None or self.startup_entry is None:
            raise RuntimeError("reference entry needs the configured stateless FK")
        limits = self.execution.joint_limits(preview.aligned_target.joint_names)
        return build_reference_entry(preview.source_endpoint, preview.aligned_target,
                                     fk=self.startup_fk, config=self.startup_entry,
                                     joint_position_limits=limits)

    def begin_attempt(self, attempt_id: int, *, attempt_kind: str, attempt_index: int) -> None:
        if self.observation is None:
            raise RuntimeError("start_episode must precede attempts")
        if self._active_attempt or self.pending:
            raise RuntimeError("finish the previous attempt first")
        if attempt_id < 0 or attempt_index < 0 or not isinstance(attempt_kind, str) or not attempt_kind:
            raise ValueError("attempt identity must be nonnegative with a nonempty kind")
        self.attempt_id, self.attempt_kind, self.attempt_index = attempt_id, attempt_kind, attempt_index
        self.actor.begin_attempt(self.worker.snapshot())
        self._active_attempt = True

    def finish_attempt(self, success: bool) -> None:
        from atlas_harness.learning.replay import Transition
        if not self._active_attempt:
            raise RuntimeError("no active attempt to finish")
        # An unresolved asynchronous sample cannot be assigned a fabricated successor.
        if self._deferred_transition is not None:
            self.dropped_transitions += 1
            self._deferred_transition = None
        while self.pending:
            c, n, control, c_next, phase, tick = self.pending[0]
            transition = Transition(c, n, control.u, control.x, c_next, bool(success),
                                    self.attempt_id, phase, tick, control.actor_version, control.exploratory)
            if not self.worker.submit(transition):
                self.dropped_transitions += 1
            self.pending.popleft()
        self._active_attempt = False

    def absorb_adaptation_residual(self) -> None:
        """Transfer bias ownership without changing the current wrist command."""
        if self.actor is None:
            return
        residual = self.actor.residual.detach().cpu().numpy().reshape(2, 3)
        if not np.any(residual):
            return
        if self.targets is None:
            motion = self.references.motion
            root_index = motion.body_names.index(str(motion.metadata.get("root_body", "pelvis")))
            root_quat = self.references.current().body_quat[root_index]
        else:
            root_quat = self._bias_anchor
        self.bias.absorb(residual, root_quat, tick=self.tick_index)
        # Clearing is safe only after the same offset is owned by the reference.
        self.actor.reset_residual()

    def release_reference_bias(self, *, duration_ticks: int) -> None:
        """Absorb the residual and smoothly remove its reference-space bias."""
        self.absorb_adaptation_residual()
        self.bias.release(tick=self.tick_index, duration_ticks=duration_ticks,
                          max_step_m=self.actor.config.residual_rate_limit)

    def _sparse_window(self, names):
        window = self.targets.future(6)
        # Unselected slots are finite tensor placeholders, not body targets.
        positions = np.zeros((6, len(names), 3))
        rotations = np.zeros((6, len(names), 4))
        rotations[..., 0] = 1.0
        for side, name, offset, rotation in zip(
                ("left", "right"), self._wrist_names, self._wrist_tcp_offsets, self._wrist_tcp_quaternions):
            index = names.index(name)
            tcp_pos = np.asarray([frame[f"{side}_tcp"]["position_m"] for frame in window])
            tcp_quat = np.asarray([frame[f"{side}_tcp"]["quaternion_wxyz"] for frame in window])
            rotations[:, index] = quaternion_multiply(tcp_quat, quaternion_conjugate(rotation))
            positions[:, index] = tcp_pos - quaternion_rotate(rotations[:, index], offset)
        if self.control_mode == 2:
            index = names.index("pelvis")
            positions[:, index] = [frame["pelvis"]["position_m"] for frame in window]
            rotations[:, index] = [frame["pelvis"]["quaternion_wxyz"] for frame in window]
        return positions, rotations

    def _complete_deferred_transition(self, observation):
        pending = self._deferred_transition
        if pending is None or observation.sim_time_s <= pending[0]:
            return
        _, c, n, control, phase, tick = pending
        if len(self.pending) == self.pending.maxlen:
            self.dropped_transitions += 1
        self.pending.append((c, n, control, self.torch.as_tensor(self._tcp(observation), dtype=self.torch.float32),
                             phase, tick))
        self._deferred_transition = None

    def tick(self, *, adaptation_enabled: bool, hand_stages: Mapping[str, str] | None, body_only: bool = False):
        from atlas_harness.adapters.scalebfm.types import FutureReference
        cycle_start = perf_counter()
        if self.observation is None:
            raise RuntimeError("start_episode must precede physical control")
        if getattr(self.execution, "deferred_feedback", False):
            if callable(getattr(self.execution, "send_body_command", None)):
                self.observation = self.execution.read_state(new_tick=True)
            else:
                self.observation = self.execution.read_state()
            self._complete_deferred_transition(self.observation)
            if self.observation.fell and not self._control_fault:
                return self.observation
        state_ready = perf_counter()
        if self.observation.fell or self._control_fault:
            raise RuntimeError("fallen/faulted episode cannot continue tracking")
        self._initial_reference_pending = False
        if body_only:
            if adaptation_enabled or hand_stages is not None or not callable(getattr(self.execution, "send_body_command", None)):
                raise ValueError("body-only hold requires no hand stages or adaptation")
        elif hand_stages is None or set(hand_stages) != {"left", "right"} or any(not isinstance(stage, str) or not stage for stage in hand_stages.values()):
            raise ValueError("hand_stages must provide nonempty left and right commands")
        adaptation = bool(adaptation_enabled) and (
            self.targets is not None or not self.references.waiting_for_continuation)
        if adaptation and not self._active_attempt:
            raise RuntimeError("residual adaptation requires an active attempt")
        names = tuple(self.tracker.body_names)
        if self.targets is None:
            window = self.references.future(6)
            if len(window) != 6:
                raise RuntimeError("reference manager must provide a complete six-frame control window")
            motion = self.references.motion
            if set(motion.body_names) != set(names) or len(motion.body_names) != len(names):
                raise ValueError("reference and tracker must name the same bodies")
            order = [motion.body_names.index(name) for name in names]
            positions = np.stack([f.body_pos[order] for f in window]).copy()
            rotations = np.stack([f.body_quat[order] for f in window]).copy()
            root_index = names.index(str(motion.metadata.get("root_body", "pelvis")))
            bias_rotations = rotations[:, root_index]
        else:
            positions, rotations = self._sparse_window(names)
            bias_rotations = np.broadcast_to(self._bias_anchor, (6, 4))
        wrist_indices = [names.index(name) for name in self._wrist_names]
        if not adaptation:
            self.absorb_adaptation_residual()
        clocks = self.tick_index + np.arange(6)
        offsets = self.bias.world_offsets(bias_rotations, clocks)
        if self.targets is None:
            offsets = offsets + self.planned_offset.world_offsets(bias_rotations, clocks)
        for side, idx in enumerate(wrist_indices):
            positions[:, idx] += offsets[:, side]
        nominal = np.stack([positions[0, idx] + quaternion_rotate(rotations[0, idx], offset)
                            for idx, offset in zip(wrist_indices, self._wrist_tcp_offsets)]).reshape(6)
        c = self.torch.as_tensor(self._tcp(self.observation), dtype=self.torch.float32)
        n = self.torch.as_tensor(nominal, dtype=self.torch.float32)
        control = None
        if adaptation:
            control = self.actor.command(c, n, attempt_index=self.attempt_index,
                                         adaptation_enabled=True, exploration_enabled=True)
            residual = control.u.detach().cpu().numpy().reshape(2, 3)
            for idx, delta in zip(wrist_indices, residual):
                positions[:, idx] += delta
        # Non-adaptation execution does not inherit residual projection or random
        # exploration. Existing edits travel in the reference root frame.
        commanded = nominal if control is None else control.x.detach().cpu().numpy()
        effective_poses = None
        if self.targets is not None:
            effective_poses = {}
            for side, idx, offset, rotation in zip(("left", "right"), wrist_indices,
                                                    self._wrist_tcp_offsets, self._wrist_tcp_quaternions):
                wrist_q = rotations[0, idx]
                effective_poses[f"{side}_tcp"] = {
                    "position_m": (positions[0, idx] + quaternion_rotate(wrist_q, offset)).copy(),
                    "quaternion_wxyz": quaternion_multiply(wrist_q, rotation).copy(),
                }
            if self.control_mode == 2:
                root = names.index("pelvis")
                effective_poses["pelvis"] = {"position_m": positions[0, root].copy(),
                                              "quaternion_wxyz": rotations[0, root].copy()}
        future = FutureReference(self.torch.as_tensor(positions, dtype=self.torch.float32).unsqueeze(0),
                                 self.torch.as_tensor(rotations, dtype=self.torch.float32).unsqueeze(0), names)
        try:
            # Do not attribute a later measurement to an older action after
            # another command has been sent against the same stale sample.
            if self._deferred_transition is not None:
                self.dropped_transitions += 1
                self._deferred_transition = None
            inference_start = perf_counter()
            output = self.tracker.act(self._state(self.observation), future)
            inference_end = perf_counter()
            targets = dict(zip(output.joint_names, output.q_target[0].detach().cpu().tolist()))
            hand_targets, normalized = {}, {}
            occupied = set(targets)
            send_start = perf_counter()
            if body_only or (self._holding and self._last_hand_command is None
                             and callable(getattr(self.execution, "send_body_command", None))):
                sent_at = self.execution.send_body_command(targets)
            else:
                if self._holding and self._last_hand_command is not None:
                    hand_targets, normalized = self._last_hand_command
                else:
                    for side, hand in self.hands.items():
                        hand.set_stage(hand_stages[side])
                        command = hand.step()
                        hand_targets[side] = dict(command.all_revolute_joints)
                        normalized[side] = dict(getattr(command, "normalized", {}))
                        if occupied & set(hand_targets[side]):
                            raise ValueError("body and hand joint targets overlap")
                        occupied.update(hand_targets[side])
                sent_at = self.execution.send_command(ControlCommand(targets, hand_targets, normalized))
                self._last_hand_command = ({side: dict(values) for side, values in hand_targets.items()},
                                           {side: dict(values) for side, values in normalized.items()})
            send_end = perf_counter()
            if getattr(self.execution, "deferred_feedback", False):
                if sent_at is None or not np.isfinite(sent_at) or sent_at < self.observation.sim_time_s:
                    raise ValueError("asynchronous command needs a post-send time in the state clock")
            following = self.execution.read_state()
        except Exception:
            # Tracker history or physics may already have advanced: do not retry
            # a failed tick as though it were an unchanged world.
            self._control_fault = True
            raise
        if adaptation:
            if getattr(self.execution, "deferred_feedback", False):
                if self._deferred_transition is None:
                    self._deferred_transition = (sent_at, c, n, control,
                                                 self.attempt_kind, self.tick_index)
                    self._complete_deferred_transition(following)
                else:
                    self.dropped_transitions += 1
            else:
                if len(self.pending) == self.pending.maxlen:
                    self.dropped_transitions += 1
                self.pending.append((c, n, control, self.torch.as_tensor(self._tcp(following), dtype=self.torch.float32),
                                     self.attempt_kind, self.tick_index))
        self.observation = following
        self._last_commanded_tcp = commanded.copy()
        self._last_nominal_tcp = nominal.copy()
        self._last_effective_poses = effective_poses
        (self.references if self.targets is None else self.targets).tick()
        cycle_end = perf_counter()
        completed_at = monotonic()
        interval = None if self._last_policy_completed is None else completed_at - self._last_policy_completed
        self._last_policy_completed = completed_at
        self.last_policy_timing = {
            "monotonic_s": completed_at,
            "interval_ms": None if interval is None else interval * 1000,
            "frequency_hz": None if interval is None or interval <= 0 else 1 / interval,
            "state_wait_ms": (state_ready - cycle_start) * 1000,
            "reference_ms": (inference_start - state_ready) * 1000,
            "tracker_ms": (inference_end - inference_start) * 1000,
            "command_ms": (send_end - send_start) * 1000,
            "post_command_ms": (cycle_end - send_end) * 1000,
            "total_ms": (cycle_end - cycle_start) * 1000,
        }
        return following
