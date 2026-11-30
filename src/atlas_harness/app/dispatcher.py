"""Model-selected skills over the existing nonblocking tracking composition.

No fixed stage progression, contact detector, simulator GT, or network client
lives here. The injected worker reviews captured sequences and proposes actions.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, replace
from typing import Any, Mapping
import math
import time
import numpy as np

from atlas_harness.core.geometry import quaternion_yaw
from atlas_harness.core.model_decision import DecisionContext, FrameSource, ModelAction, parse_decision, parse_review
from atlas_harness.core.reference_manager import ReferenceExhausted
from atlas_harness.core.navigation import LocalNavigator
from atlas_harness.core.session import SessionState
from atlas_harness.core.slow_revision import SlowRevision
from atlas_harness.core.task_compiler import CompiledTask
from .workers import WorkTag


@dataclass(frozen=True)
class DispatcherConfig:
    capture_every_ticks: int = 5
    observation_window_s: float = 2.0

    def __post_init__(self) -> None:
        if type(self.capture_every_ticks) is not int or self.capture_every_ticks < 1:
            raise ValueError("capture cadence must be a positive integer")
        value = self.observation_window_s
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError("observation cache window must be finite and positive")


@dataclass
class _Execution:
    action: ModelAction
    trace_context: Mapping[str, Any] | None = None
    activated: bool = False
    ticks: int = 0


@dataclass(frozen=True)
class _Proposal:
    action: ModelAction
    context: DecisionContext
    sources: tuple[FrameSource, ...]
    trace_context: Mapping[str, Any] | None = None



class ModelDispatcher:
    """An explicitly started application; only TrackingLoop advances physics.

    Worker protocol: submit/poll/close as BackgroundWorker. A job contains only
    captured robot RGB-D/TCP, task/reference facts, prior model evidence and
    execution status. Its decision is primary; review/revision are optional
    analysis, never action permissions. See model_decision.py.
    """
    def __init__(self, tracking, compiled: CompiledTask, worker, *, initial_hold_id: str | None,
                 config: DispatcherConfig | None = None, session: SessionState | None = None,
                 trace_event=None):
        self.tracking, self.compiled, self.worker = tracking, compiled, worker
        self._trace_event = trace_event
        self.config = config or DispatcherConfig()
        self.session = session or SessionState()
        self.initial_hold_id = initial_hold_id
        self.control_mode = compiled.definition.control_mode
        self.sparse = self.control_mode in (1, 2)
        if getattr(tracking, "control_mode", 7) != self.control_mode:
            raise ValueError("tracking mode and compiled task differ")
        if self.sparse and (tracking.references is not None or initial_hold_id is not None):
            raise ValueError("sparse control cannot own reference motions or an initial hold")
        for motion_id, motion in ({} if self.sparse else tracking.references.catalog()).items():
            binding = motion.metadata.get("task_binding")
            expected_binding = {"task_id": compiled.definition.task_id,
                                "definition_digest": compiled.definition.definition_digest}
            if binding is None:
                # The configured startup hold is an explicit shared compatibility
                # reference; every task-executable catalog entry must be bound.
                if motion_id != initial_hold_id:
                    raise ValueError("prepared reference catalog entry lacks a task binding")
            elif binding != expected_binding:
                raise ValueError("prepared reference catalog belongs to a different task definition")
        self.frames = deque()
        self.definition = compiled.definition
        identity = (self.definition.task_id, self.definition.definition_digest)
        existing_identity = (self.session.task_id, self.session.definition_digest)
        if existing_identity == ("", ""):
            if self.session.episode_id or self.session.attempt_id or self.session.active_kind is not None or self.session.recent_summaries():
                raise ValueError("cannot bind a task identity to a reused session")
            self.session.task_id, self.session.definition_digest = identity
        elif existing_identity != identity:
            raise ValueError("session task identity is incompatible with compiled task")
        self.revision = SlowRevision()
        self.stage = str(self.definition.execution["initial_stage"])
        self.hand_stages = dict(self.definition.execution["initial_hand_stages"])
        self.execution_profile = "tracking"
        self.active: _Execution | None = None
        self.proposal: _Proposal | None = None
        self._committed: _Proposal | None = None
        self._next_execution: _Execution | None = None
        self.review = ()
        self.pending = None
        self.sequence = 0
        self._attempt_indices: dict[str, int] = {}
        self.hold_ticks = 0
        self.terminal = False
        self.success = False
        self.reason = "not started"
        self._started = False
        self._closed = False
        self._last_capture_tick = -1
        self._pending_retry: ModelAction | None = None
        self._revision_requested = False
        self.revisions_proposed = 0
        self.revisions_staged = 0
        self.revisions_activated = 0
        self.model_requests = 0
        self.model_errors = 0
        self.last_model_error: str | None = None
        self.actions_accepted = 0
        self.actions_activated = 0
        self.actions_rejected = 0
        self.auxiliary_errors = 0
        self.last_auxiliary_error: str | None = None
        self.last_action_error: str | None = None
        self.model_declared_finish = False
        self.pause_state = "running"
        self._resume_watermark = None
        self._hold_until_action = False
        self._decision_trace = None

    def pause(self) -> None:
        """Cut off task work before the next control tick; never wait for a worker."""
        if not self._started or self.terminal or not self.sparse:
            raise RuntimeError("pause requires an active sparse task")
        if self.pause_state == "paused":
            return
        self.tracking.pause_hold()
        self.worker.restart()
        self.pending = self.proposal = self._committed = self._next_execution = None
        self.active = self._pending_retry = None
        self.frames.clear()
        self.review = ()
        self._revision_requested = False
        self._last_capture_tick = -1
        self._resume_watermark = None
        self._hold_until_action = True
        self.pause_state = "paused"
        self.reason = "holding last commanded pose"

    def resume(self) -> None:
        if self.pause_state != "paused":
            raise RuntimeError("resume requires a paused task")
        self._resume_watermark = self.tracking.execution.camera_receipt_watermark()
        if self._resume_watermark is None:
            self._resume_watermark = (0, time.monotonic())
        self.frames.clear()
        self._last_capture_tick = -1
        self.pause_state = "waiting_for_frame"
        self.reason = "waiting for a post-resume paired camera frame"

    @property
    def context(self) -> DecisionContext:
        return DecisionContext(
            self.session.episode_id, self.session.attempt_id, self.compiled.task_spec.version,
            self.definition.task_id, self.definition.definition_digest,
        )

    def _trace(self, kind: str, public: Mapping[str, Any]) -> None:
        if self._trace_event is not None:
            self._trace_event(kind, dict(public))

    @property
    def now_s(self) -> float:
        return float(self.tracking.observation.sim_time_s)

    def start(self, *, tracking_initialized: bool = False, cancel_event=None, progress_callback=None) -> None:
        if self._started:
            raise RuntimeError("dispatcher has already started")
        refs = self.tracking.references
        if not self.sparse:
            if self.initial_hold_id not in refs.catalog():
                raise ValueError("initial hold is missing")
            if not refs.is_hold(self.initial_hold_id):
                raise ValueError("episode must start in a declared hold")
        if tracking_initialized:
            if not self.sparse or self.tracking.observation is None or self.tracking._active_attempt:
                raise RuntimeError("dispatcher attachment requires initialized idle sparse tracking")
            for hand in self.tracking.hands.values():
                hand.reset()
        else:
            if cancel_event is None and progress_callback is None:
                self.tracking.start_episode()
            else:
                self.tracking.start_episode(cancel_event=cancel_event, progress_callback=progress_callback)
            if not self.sparse:
                self.tracking.start_initial_reference(self.initial_hold_id)
        self.session.start_episode()
        self._begin_attempt(str(self.definition.execution["default_attempt_kind"]))
        self._started = True
        self.reason = "waiting for model observation and planning"

    def _begin_attempt(self, kind: str) -> None:
        version = self.compiled.task_spec.version
        attempt = self.session.start_attempt(kind, spec_version=version, actor_version=0)
        attempt_index = self._attempt_indices.get(kind, 0)
        self._attempt_indices[kind] = attempt_index + 1
        self.tracking.begin_attempt(attempt, attempt_kind=kind, attempt_index=attempt_index)
        self.session.active_actor_version = self.tracking.actor.actor_version
        self.frames.clear()
        self.review = ()
        self.pending = None
        self.hold_ticks = 0
        self._last_capture_tick = -1

    def _finish_attempt(self, success: bool, reason: str) -> None:
        self.tracking.finish_attempt(success)
        self.session.finish_attempt("success" if success else "failure", reason)

    def _action_error(self, phase: str, exc: Exception) -> None:
        self.actions_rejected += 1
        self.last_action_error = f"{phase}: {type(exc).__name__}: {exc}"[:512]
        self.reason = self.last_action_error

    def _auxiliary_error(self, role: str, error) -> None:
        self.auxiliary_errors += 1
        self.last_auxiliary_error = f"{role}: {error}"[:512]

    def _navigation_candidates(self) -> tuple:
        """Preview the exact deferred schedule alignment without selecting a skill."""
        refs = self.tracking.references
        observed = self.tracking.observation
        root_position = getattr(observed, "root_position_w", None)
        root_quaternion = getattr(observed, "root_quaternion_wxyz", None)
        if root_position is None or root_quaternion is None:
            return ()
        catalog = refs.catalog()
        aligned = {motion_id: refs.aligned_at_current_endpoint(motion_id) for motion_id in catalog}
        current = refs.current()
        return LocalNavigator(list(catalog.values())).enumerate_candidates(
            np.asarray(root_position[:2], dtype=float), float(quaternion_yaw(root_quaternion)),
            previous_motion=str(refs.current_motion_id),
            support_phase=current.support_phase if refs.waiting_for_continuation else str(refs.motion.support_phase[-1]),
            carrying=False, aligned_motions=aligned,
        )

    @property
    def execution_status(self) -> dict:
        if self.sparse:
            return {"control_mode": self.control_mode, "reference_id": None,
                    "reference_frames_remaining": None, **self.tracking.target_status}
        refs = self.tracking.references
        return {"control_mode": 7, "reference_id": refs.current_motion_id,
                "reference_frames_remaining": refs.frames_remaining, **refs.continuation_status}

    def _accept_sparse(self, action, sources) -> bool:
        if action.reference_id is not None or action.tcp_offset_local is not None:
            raise ValueError("sparse actions cannot select motion references/local offsets")
        target_update = action.world_targets is not None
        if target_update and (self.proposal is not None or self._pending_retry is not None):
            self.reason = "execution backpressure: the single target slot is occupied"
            return False
        self.actions_accepted += 1
        self._trace("action_accepted", {"action": asdict(action), **(self._decision_trace or {})})
        if action.kind == "abort":
            self._terminate(False, action.reason)
        elif action.kind == "finish":
            self.model_declared_finish = True
            self._terminate(True, action.reason)
        elif action.kind == "retry":
            self.pending = self.proposal = None
            self.active = None
            self._retry(action)
        elif action.kind == "revise":
            self._revision_requested = True
            self.reason = action.reason
        elif target_update:
            self.proposal = _Proposal(action, self.context, sources, self._decision_trace)
            self.reason = "world target queued; commands retained until control activation"
        elif action.kind == "observe":
            self._apply_commands(action)
            if action.execution_profile is not None:
                self._apply_profile(action)
            self.stage, self.reason = action.stage, action.reason
            self.actions_activated += 1
            self._trace("action_activated", {"action": asdict(action), "control_mode": self.control_mode,
                                              **(self._decision_trace or {})})
        else:
            raise ValueError("sparse execute requires world targets")
        return True

    def _accept(self, action: ModelAction, *, sources: tuple[FrameSource, ...] = ()) -> bool:
        refs = self.tracking.references
        if any(source.context != self.context for source in sources):
            raise ValueError("action sources belong to another attempt/specification")
        if self.sparse:
            return self._accept_sparse(action, sources)
        if action.kind == "execute" or (action.kind == "observe" and action.reference_id is not None):
            if action.reference_id not in refs.catalog():
                raise ValueError("reference is absent from the configured catalog")
            if self.proposal is not None or self._committed is not None or refs.queued_ids or self._pending_retry:
                self.reason = "execution backpressure: the single continuation slot is occupied"
                return False
        self.actions_accepted += 1
        self._trace("action_accepted", {"action": asdict(action), **(self._decision_trace or {})})
        if action.kind == "abort":
            self._terminate(False, action.reason)
        elif action.kind == "observe" and action.reference_id is None:
            self._apply_commands(action)
            self.stage, self.reason = action.stage, action.reason
            if action.execution_profile is not None:
                self._apply_profile(action)
            self.actions_activated += 1
            self._trace("action_activated", {"action": asdict(action)})
        elif action.kind == "revise":
            if self.active is None and refs.is_holding:
                self.stage = action.stage
            self.reason = action.reason
            self._revision_requested = True
        elif action.kind == "finish":
            self.model_declared_finish = True
            self._terminate(True, action.reason)
        elif action.kind == "retry":
            self.pending = None
            self.proposal = self._committed = self._next_execution = None
            self.active = None
            if refs.entering:
                # A physical bridge already under way cannot be rewound.
                self._pending_retry = action
                self.reason = "retry accepted; preserving active entry until its continuous boundary"
            else:
                self._retry(action)
        elif (action.reference_id == refs.current_motion_id
              and not refs.waiting_for_continuation):
            refs.continue_current(action.reference_id)
            self.active = _Execution(action)
            self._activate_execution(self.active)
        else:
            self.proposal = _Proposal(action, self.context, sources, self._decision_trace)
            self.reason = "model action accepted and queued; hand retained until actual reference entry"
        return True

    def _retry(self, action: ModelAction) -> None:
        self._trace("retry", {"action": asdict(action)})
        if not self.sparse:
            self.tracking.references.cancel_scheduled()
        self.tracking.absorb_adaptation_residual()
        self._finish_attempt(False, action.reason)
        candidate = self.revision.activate_at_boundary()
        if candidate is not None:
            self.compiled = replace(self.compiled, task_spec=candidate)
            self.revisions_activated += 1
        self._begin_attempt(action.attempt_kind)
        if candidate is not None:
            if self.context.spec_version != candidate.version:
                raise RuntimeError("revision boundary did not bind the candidate specification")
            self._trace("revision_activated", {"spec_version": candidate.version})
        self._pending_retry = None
        self.stage, self.reason = action.stage, action.reason

    def _proposal_context(self, proposal: _Proposal) -> None:
        if proposal.context != self.context or any(source.context != self.context for source in proposal.sources):
            raise ValueError("continuation belongs to a previous attempt/specification")

    def _commit_proposal(self) -> None:
        proposal = self.proposal
        if proposal is None:
            return
        refs = self.tracking.references
        try:
            self._proposal_context(proposal)
        except ValueError as exc:
            self._action_error("continuation context", exc)
            self.proposal = None
            return
        if self.sparse:
            try:
                self.tracking.set_world_targets(proposal.action.world_targets,
                                                duration_s=proposal.action.duration_s)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("target activation", exc)
                self._trace("action_rejected", {"reason": self.last_action_error,
                                                 **(proposal.trace_context or {})})
                self.proposal = None
                return
            self.proposal = None
            self.active = _Execution(proposal.action, trace_context=proposal.trace_context)
            # Once the target is installed, a command/profile failure is a real
            # control fault, not a rejected action that silently keeps executing.
            try:
                self._activate_execution(self.active)
            except Exception:
                self._terminate(False, "control fault")
                raise
            self.reason = "world target active; interpolation is not measured arrival"
            return
        if refs.entering or refs.queued_ids or refs.frames_remaining > 6:
            return
        try:
            # Use the physical reference endpoint now, not the job's old snapshot.
            preview = refs.preview_schedule(proposal.action.reference_id)
            entry = self.tracking.prepare_reference_entry(preview)
            refs.commit_schedule(preview, entry_motion=entry)
            following = _Execution(proposal.action)
            if self.active is not None and self.active.activated:
                self._next_execution = following
            else:
                self.active = following
            self._committed = proposal
            self.reason = "model continuation committed; hand retained until actual reference entry"
        except (KeyError, TypeError, ValueError, RuntimeError) as exc:
            self._action_error("reference preparation/commit", exc)
        finally:
            self.proposal = None

    def _apply_commands(self, action: ModelAction) -> None:
        if self._hold_until_action:
            self.tracking.resume_commands()
            self._hold_until_action = False
        if action.tcp_offset_local is not None:
            self.tracking.set_planned_tcp_offset(action.tcp_offset_local)
            if not self.tracking.planned_tcp_state["settled"]:
                self.hold_ticks = 0
        self.hand_stages = dict(action.hand_stages)

    def _apply_profile(self, action: ModelAction) -> None:
        self.execution_profile = self.definition.profile_name(action.stage, action.execution_profile)
        profile = self.definition.execution["profiles"][self.execution_profile]
        duration = profile.get("release_bias_ticks")
        if duration is not None:
            self.tracking.release_reference_bias(duration_ticks=duration)

    def _activate_execution(self, active: _Execution) -> None:
        self._apply_commands(active.action)
        if not (self.sparse and active.action.kind == "observe" and active.action.execution_profile is None):
            self._apply_profile(active.action)
        active.activated = True
        self.stage = active.action.stage
        self.actions_activated += 1
        self._trace("action_activated", {"action": asdict(active.action), **(active.trace_context or {})})
        self.hold_ticks = 0
        self._committed = None
        if not self.sparse and self.tracking.references.is_holding:
            self.active = None
            self.reason = "model-selected waiting reference active; awaiting observation/decision"

    def _complete_execution(self, active: _Execution) -> None:
        self._trace("action_completed", {"action": asdict(active.action)})
        self.reason = f"reference complete: {active.action.reference_id}; awaiting model decision"
        self.active = None

    def _complete_departed_execution(self) -> None:
        active, refs = self.active, self.tracking.references
        if self.sparse:
            if active is not None and active.activated and self.tracking.targets.settled:
                self._trace("target_interpolation_completed", {"action": asdict(active.action),
                                                              "target_id": self.tracking.targets.status["target_id"]})
                self.reason = "target curve holding; measured arrival and task outcome remain model judgments"
                self.active = None
            return
        if (active is not None and active.activated
                and (refs.waiting_for_continuation or refs.current_motion_id != active.action.reference_id)):
            self._complete_execution(active)
            self.active, self._next_execution = self._next_execution, None

    def _terminate(self, success: bool, reason: str) -> None:
        self.terminal, self.success, self.reason = True, success, reason
        self._trace("termination", {"success": success, "reason": reason, "model_declared_finish": self.model_declared_finish})
        self.pending = self._pending_retry = None
        self.proposal = self._committed = self._next_execution = None
        if self.session.active_kind is not None:
            self._finish_attempt(success, reason)

    def _capture_and_request(self) -> None:
        tick = self.tracking.tick_index
        if tick - self._last_capture_tick < self.config.capture_every_ticks and self._last_capture_tick >= 0:
            return
        capture_options = {"episode_id": self.context.episode_id, "spec_version": self.context.spec_version}
        if callable(getattr(self.tracking, "measured_poses_world", None)):
            capture_options["include_poses"] = True
        if self._resume_watermark is not None:
            capture_options["after_receipt_watermark"] = self._resume_watermark
        capture = self.tracking.perception_capture(**capture_options)
        if capture is None:
            return
        frame = capture[0]
        if self.pause_state == "waiting_for_frame":
            self.pause_state = "running"
            self.reason = "post-resume frame paired; awaiting replanning"
        source = FrameSource(frame.frame_id, frame.timestamp, self.context)
        if self.frames and source.frame_id <= self.frames[-1][0].frame_id:
            return
        self.frames.append((source, *capture))
        # Only the rolling cache is bounded. Submitted sources never expire.
        while self.frames and self.now_s - self.frames[0][0].timestamp_s > self.config.observation_window_s:
            self.frames.popleft()
        self._last_capture_tick = tick
        refs = self.tracking.references
        startup_entry = (not self.sparse and refs.entering
                         and refs.motion.metadata.get("execution_scope") != "transient_reference_entry")
        if (startup_entry or self.pending is not None or self.proposal is not None
                or self._committed is not None or self._pending_retry is not None):
            return
        captures = tuple(self.frames)
        if not captures:
            return
        self.sequence += 1
        tag = WorkTag(
            self.context.episode_id, self.context.attempt_id, self.context.spec_version, self.sequence,
            self.definition.task_id, self.definition.definition_digest,
        )
        reference_motions = {} if self.sparse else self.tracking.references.catalog()
        catalog = {key: motion.model_metadata() for key, motion in reference_motions.items()}
        observed = self.tracking.observation
        root_position = getattr(observed, "root_position_w", None)
        root_quaternion = getattr(observed, "root_quaternion_wxyz", None)
        root_xy = None
        root_heading = None
        candidates = ()
        schedule_anchor_xy = None
        schedule_anchor_heading = None
        tracking_offset_xy = None
        tracking_heading_error = None
        if root_position is not None and root_quaternion is not None:
            root_xy = np.asarray(root_position[:2], dtype=float)
            root_heading = float(quaternion_yaw(root_quaternion))
        if not self.sparse and root_xy is not None:
            current = self.tracking.references.current()
            motion = self.tracking.references.motion
            root_index = motion.body_index(str(motion.metadata.get("root_body", "pelvis")))
            current_reference_xy = np.asarray(current.body_pos[root_index, :2], dtype=float)
            current_reference_heading = float(quaternion_yaw(current.body_quat[root_index]))
            tracking_offset_xy = root_xy - current_reference_xy
            tracking_heading_error = float(np.arctan2(
                np.sin(root_heading-current_reference_heading), np.cos(root_heading-current_reference_heading)))
            source_end = motion.body_pos[-1, root_index]
            schedule_anchor_xy = np.asarray(source_end[:2], dtype=float)
            schedule_anchor_heading = float(quaternion_yaw(motion.body_quat[-1, root_index]))
            candidates = self._navigation_candidates()
        payload = {
            "context": {**asdict(self.context), "task_definition": self.definition.public_context(),
                        "task_spec": asdict(self.compiled.task_spec),
                        "demo_id": self.compiled.demo_id, "demo_duration_s": self.compiled.demo_duration_s,
                        "instruction": self.definition.instruction,
                        "segments": [asdict(segment) for segment in self.compiled.segments],
                        "reference_catalog": catalog, "stage": self.stage,
                        "root_xy": None if root_xy is None else root_xy.tolist(),
                        "root_heading": root_heading,
                        "schedule_anchor_xy": (None if schedule_anchor_xy is None
                                               else schedule_anchor_xy.tolist()),
                        "schedule_anchor_heading": schedule_anchor_heading,
                        "root_tracking_offset_xy": (None if tracking_offset_xy is None
                                                    else tracking_offset_xy.tolist()),
                        "root_tracking_heading_error": tracking_heading_error,
                        "navigation_candidates": [asdict(candidate) for candidate in candidates],
                        "current_reference": None if self.sparse else refs.current_motion_id,
                        "execution_busy": (not self.tracking.targets.settled if self.sparse else
                                           self.active is not None or not (refs.is_holding or refs.waiting_for_continuation)),
                        **self.execution_status,
                        "pending_reference": (None if self.proposal is None else self.proposal.action.reference_id),
                        "committed_reference": (None if self._committed is None else self._committed.action.reference_id),
                        "hand_stages": dict(self.hand_stages), "execution_profile": self.execution_profile,
                        "hold_ticks": self.hold_ticks,
                        "planned_tcp_offset": None if self.sparse else self.tracking.planned_tcp_state,
                        "reason": self.reason, "request_revision": self._revision_requested,
                        "recent_evidence": [asdict(item) for item in self.review],
                        "attempt_summaries": [asdict(item) for item in self.session.recent_summaries()]},
            "captures": captures,
        }
        if self.worker.submit(tag, payload, timeout=None):
            self.model_requests += 1
            self._trace("worker_submitted", {"sequence": tag.sequence,
                                             "frame_ids": [row[0].frame_id for row in captures]})
            self.pending = (tag, tuple(row[0] for row in captures), self._revision_requested)
            self._revision_requested = False

    def _poll(self) -> None:
        for result in self.worker.poll(
            episode=self.context.episode_id, attempt=self.context.attempt_id,
            spec_version=self.context.spec_version, task_id=self.definition.task_id,
            definition_digest=self.definition.definition_digest,
        ):
            if self.pending is None or result.tag != self.pending[0]:
                continue
            _, sources, revision_requested = self.pending
            self.pending = None
            if result.error:
                self.model_errors += 1
                self.last_model_error = str(result.error)[:512]
                self.review = ()
                self.reason = f"model unavailable: {self.last_model_error}"
                if result.fatal:
                    self._terminate(False, f"non-retryable model job: {self.last_model_error}")
                    return
                continue
            value = result.value
            job_context = self.context
            try:
                if (not isinstance(value, Mapping) or "decision" not in value
                        or set(value) - {"review", "decision", "revision", "auxiliary_errors"}):
                    raise ValueError("model worker result schema mismatch")
                decision = parse_decision(value["decision"], sources, job_context, self.definition)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("decision schema/source", exc)
                self._trace("action_rejected", {"sequence": result.tag.sequence,
                                                 "reason": self.last_action_error})
                continue
            # Auxiliary diagnostics and revision staging use the original job
            # context, before retry can advance the attempt/specification.
            self.review = ()
            if "review" in value:
                try:
                    self.review = parse_review(value["review"], sources, job_context, self.definition).evidence
                    for item in self.review:
                        self.session.add_evidence(item)
                except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                    self._auxiliary_error("review", exc)
            if "revision" in value:
                try:
                    if not revision_requested:
                        raise ValueError("unsolicited revision result")
                    from atlas_harness.core.model_revision import parse_patch, paired_revision_evidence
                    revision = value["revision"]
                    if not isinstance(revision, Mapping) or set(revision) != {"patch", "comparison"}:
                        raise ValueError("invalid revision result")
                    patch = parse_patch(revision["patch"], self.compiled.task_spec)
                    paired = paired_revision_evidence(revision["comparison"], sources, job_context, self.review)
                    compared = self.revision.compare_and_stage(self.compiled.task_spec, patch, paired)
                    self.revisions_proposed += 1
                    self.revisions_staged += int(compared.accepted)
                except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                    self._auxiliary_error("revision", exc)
            try:
                errors = value.get("auxiliary_errors", ())
                if not isinstance(errors, (list, tuple)):
                    raise ValueError("invalid auxiliary diagnostics")
                for error in errors:
                    if (not isinstance(error, Mapping) or set(error) != {"role", "error"}
                            or not all(isinstance(item, str) for item in error.values())):
                        raise ValueError("invalid auxiliary diagnostic item")
                    self._auxiliary_error(error["role"], error["error"])
            except (TypeError, ValueError) as exc:
                self._auxiliary_error("worker diagnostics", exc)
            try:
                cited = tuple(source for source in sources if source.frame_id in decision.source_frame_ids)
                self._decision_trace = {"sequence": result.tag.sequence,
                                        "cited_frame_ids": list(decision.source_frame_ids)}
                self._trace("action_proposed", {"action": asdict(decision.action), **self._decision_trace})
                if not self._accept(decision.action, sources=cited):
                    self._trace("action_rejected", {"reason": self.reason, **self._decision_trace})
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("action execution", exc)
                self._trace("action_rejected", {"reason": self.last_action_error, **(self._decision_trace or {})})
            finally:
                self._decision_trace = None
            if self.terminal:
                return

    def tick(self):
        if not self._started or self.terminal:
            raise RuntimeError("dispatcher must be active")
        try:
            return self._tick()
        except ReferenceExhausted as exc:
            self._terminate(False, str(exc))
            return self.tracking.observation
        except Exception:
            if not self.terminal:
                self._terminate(False, "application/control fault")
            raise

    def _tick(self):
        if self.tracking.observation.fell:
            self._terminate(False, "fall")
            return self.tracking.observation
        if self.pause_state == "paused":
            observation = self.tracking.tick(adaptation_enabled=False, hand_stages=self.hand_stages)
            if observation.fell:
                self._terminate(False, "fall")
            return observation
        self._poll()
        if self.terminal:
            return self.tracking.observation
        refs = self.tracking.references
        if self._pending_retry is not None and (self.sparse or not refs.entering):
            self._retry(self._pending_retry)
        self._complete_departed_execution()
        self._commit_proposal()
        if self._committed is not None:
            try:
                self._proposal_context(self._committed)
            except ValueError as exc:
                self._action_error("committed context", exc)
                self._terminate(False, self.last_action_error)
                return self.tracking.observation
        active = self.active
        if (not self.sparse and active is not None and not active.activated
                and refs.current_motion_id == active.action.reference_id
                and not refs.waiting_for_continuation):
            try:
                self._activate_execution(active)
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                self._action_error("reference activation", exc)
                self._terminate(False, self.last_action_error)
                return self.tracking.observation
        adaptation_enabled = bool(
            not self._hold_until_action
            and (self.sparse or self.active is not None and self.active.activated)
            and self.definition.execution["profiles"][self.execution_profile].get("adaptation", False)
            and self.session.active_kind in self.definition.execution.get("learning_attempt_kinds", ())
        )
        planned_settled = self.tracking.planned_tcp_state["settled"]
        try:
            observation = self.tracking.tick(
                adaptation_enabled=adaptation_enabled, hand_stages=self.hand_stages,
            )
        except ReferenceExhausted:
            raise
        except Exception:
            self._terminate(False, "control fault")
            raise
        if adaptation_enabled and planned_settled:
            self.hold_ticks += 1
        if self.active is not None and self.active.activated:
            self.active.ticks += 1
        self._complete_departed_execution()
        if observation.fell:
            self._terminate(False, "fall")
        else:
            self._capture_and_request()
        return observation

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            if self._started and not self.terminal:
                self._terminate(False, "application closed")
        finally:
            self.worker.close()
