"""Concrete composition of measured robot state, references and frozen control.

The control loop has no network/perception waits. Scene creation and task-level
reference selection are explicit entry points, not import-time side effects.
"""
from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Any, Mapping
import numpy as np
import yaml

from atlas_harness.core.geometry import quaternion_rotate, quaternion_yaw, rotate_se2
from atlas_harness.core.reference_entry import StartupEntryConfig, build_startup_entry
from atlas_harness.core.reference_manager import ReferenceFrame, align_motion_se2
from atlas_harness.core.grounding import RgbdFrame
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
                 *, pending_capacity: int = 4096, max_reference_bias_m: float | None = None,
                 startup_entry: StartupEntryConfig | None = None, startup_fk=None):
        import torch
        if pending_capacity < 1:
            raise ValueError("pending transition capacity must be positive")
        if set(hands) != {"left", "right"}:
            raise ValueError("both named hand controllers are required")
        self.torch = torch
        self.simulator, self.tracker, self.references = simulator, tracker, references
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
        self._wrist_names = tuple(hand_config["hands"][s]["mount"]["parent_link"] for s in ("left", "right"))
        self._wrist_tcp_offsets = np.stack([self._offset(s) for s in ("left", "right")])
        # Actor bounds are per coordinate; editing bounds are per-hand norms.
        limit = np.sqrt(3) * self.actor.config.residual_limit if max_reference_bias_m is None else max_reference_bias_m
        self.bias = TcpReferenceBias(max_displacement=limit)
        self.planned_offset = PlannedTcpOffset()

    @property
    def planned_tcp_state(self) -> dict:
        return self.planned_offset.state(tick=self.tick_index)

    def set_planned_tcp_offset(self, target: np.ndarray) -> None:
        """Called at actual skill entry, never when the model merely queues it."""
        self.planned_offset.set_target(target, tick=self.tick_index)

    @property
    def tick_index(self) -> int:
        return self.references.elapsed_ticks

    @property
    def commanded_tcp(self) -> np.ndarray | None:
        return None if self._last_commanded_tcp is None else self._last_commanded_tcp.copy()

    def _offset(self, side: str) -> np.ndarray:
        from scipy.spatial.transform import Rotation
        mount = self.hand_config["hands"][side]["mount"]
        tcp = self.hand_config["hands"][side]["tcp"]
        rotation = Rotation.from_euler("xyz", mount["rpy_rad"])
        return np.asarray(mount["xyz_m"]) + rotation.apply(np.asarray(tcp["xyz_m"]))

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

    def perception_capture(self, *, episode_id: int, spec_version: int) -> tuple[RgbdFrame, np.ndarray]:
        """Copy camera and measured TCP from one observation, never current targets."""
        if self.observation is None:
            raise RuntimeError("start_episode must precede perception capture")
        if abs(self.observation.sim_time_s - self.observation.rgbd.sim_time_s) > 1e-9:
            raise ValueError("camera and measured robot state must share capture time")
        frame = frame_from_observation(self.observation, episode_id=episode_id, spec_version=spec_version)
        return frame, self._tcp(self.observation).reshape(2, 3).copy()

    def start_episode(self) -> None:
        if self.pending or self._active_attempt:
            raise RuntimeError("finish the active attempt before resetting an episode")
        self._initial_reference_pending = False
        self.observation = self.simulator.reset_episode()
        self.tracker.reset(self._state(self.observation))
        self._initial_reference_pending = True
        for hand in self.hands.values():
            hand.reset()
        self.actor.reset_residual()
        self.bias.reset()
        self.planned_offset.reset()
        self._control_fault = False
        self._last_commanded_tcp = None
        # Learner/worker and replay intentionally survive this reset. The task
        # starts its initial reference explicitly; attempts never call start().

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
        limits = self.simulator.reference_joint_position_limits(preview.aligned_target.joint_names)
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
        residual = self.actor.residual.detach().cpu().numpy().reshape(2, 3)
        if not np.any(residual):
            return
        motion = self.references.motion
        root_index = motion.body_names.index(str(motion.metadata.get("root_body", "pelvis")))
        root_quat = self.references.current().body_quat[root_index]
        self.bias.absorb(residual, root_quat, tick=self.tick_index)
        # Clearing is safe only after the same offset is owned by the reference.
        self.actor.reset_residual()

    def release_reference_bias(self, *, duration_ticks: int) -> None:
        """Absorb the residual and smoothly remove its reference-space bias."""
        self.absorb_adaptation_residual()
        self.bias.release(tick=self.tick_index, duration_ticks=duration_ticks,
                          max_step_m=self.actor.config.residual_rate_limit)

    def tick(self, *, adaptation_enabled: bool, hand_stages: Mapping[str, str]):
        from atlas_harness.adapters.scalebfm.types import FutureReference
        if self.observation is None:
            raise RuntimeError("start_episode must precede physical control")
        if self.observation.fell or self._control_fault:
            raise RuntimeError("fallen/faulted episode cannot continue tracking")
        self._initial_reference_pending = False
        if set(hand_stages) != {"left", "right"} or any(not isinstance(stage, str) or not stage for stage in hand_stages.values()):
            raise ValueError("hand_stages must provide nonempty left and right commands")
        adaptation = bool(adaptation_enabled) and not self.references.waiting_for_continuation
        if adaptation and not self._active_attempt:
            raise RuntimeError("residual adaptation requires an active attempt")
        window = self.references.future(6)
        if len(window) != 6:
            raise RuntimeError("reference manager must provide a complete six-frame control window")
        motion = self.references.motion
        names = tuple(self.tracker.body_names)
        if set(motion.body_names) != set(names) or len(motion.body_names) != len(names):
            raise ValueError("reference and tracker must name the same bodies")
        order = [motion.body_names.index(name) for name in names]
        positions = np.stack([f.body_pos[order] for f in window]).copy()
        rotations = np.stack([f.body_quat[order] for f in window]).copy()
        root_index = names.index(str(motion.metadata.get("root_body", "pelvis")))
        wrist_indices = [names.index(name) for name in self._wrist_names]
        if not adaptation:
            self.absorb_adaptation_residual()
        clocks = self.tick_index + np.arange(6)
        offsets = (self.bias.world_offsets(rotations[:, root_index], clocks)
                   + self.planned_offset.world_offsets(rotations[:, root_index], clocks))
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
        future = FutureReference(self.torch.as_tensor(positions, dtype=self.torch.float32).unsqueeze(0),
                                 self.torch.as_tensor(rotations, dtype=self.torch.float32).unsqueeze(0), names)
        try:
            output = self.tracker.act(self._state(self.observation), future)
            targets = dict(zip(output.joint_names, output.q_target[0].detach().cpu().tolist()))
            for side, hand in self.hands.items():
                hand.set_stage(hand_stages[side])
                hand_targets = hand.step().all_revolute_joints
                if set(hand_targets) & set(targets):
                    raise ValueError("body and hand joint targets overlap")
                targets.update(hand_targets)
            following = self.simulator.control_tick(targets)
        except Exception:
            # Tracker history or physics may already have advanced: do not retry
            # a failed tick as though it were an unchanged world.
            self._control_fault = True
            raise
        if adaptation:
            if len(self.pending) == self.pending.maxlen:
                self.dropped_transitions += 1
            self.pending.append((c, n, control, self.torch.as_tensor(self._tcp(following), dtype=self.torch.float32),
                                 self.attempt_kind, self.tick_index))
        self.observation = following
        self._last_commanded_tcp = commanded.copy()
        self.references.tick()
        return following
