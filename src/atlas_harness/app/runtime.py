"""Explicit model-worker composition and paced application lifecycle."""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from itertools import count
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread
from typing import Any, Callable

from .composition import read_config
from .dispatcher import DispatcherConfig, ModelDispatcher
from .model_worker import ModelJobHandler
from .workers import BackgroundWorker


@dataclass(frozen=True)
class EpisodeResult:
    """Bounded execution summary; success records model-declared finish, not physical proof."""
    episode: int
    seed: int | None
    success: bool
    reason: str
    final_stage: str
    attempts: tuple[dict[str, Any], ...]
    actor_version: int
    dropped_transitions_cumulative: int
    revisions_proposed: int
    revisions_activated: int
    independent_physics_evaluation: Any = None
    fast_metrics_before: dict[str, Any] | None = None
    fast_metrics_after: dict[str, Any] | None = None
    fast_metrics_delta: dict[str, int] | None = None
    adopted_actor_version: int = 0
    revisions_staged: int = 0
    model_requests: int = 0
    model_errors: int = 0
    actions_activated: int = 0
    actions_rejected: int = 0
    last_model_error: str | None = None
    actions_accepted: int = 0
    auxiliary_errors: int = 0
    last_auxiliary_error: str | None = None
    last_action_error: str | None = None
    model_declared_finish: bool = False
    task_id: str = ""
    definition_digest: str = ""

    def __iter__(self):
        """Preserve legacy ``success, reason = run_episode(...)`` unpacking."""
        yield self.success
        yield self.reason


@dataclass(frozen=True)
class ExperimentSummary:
    debug: EpisodeResult | None
    episodes: tuple[EpisodeResult, ...]
    latest_compiled: Any


ProgressCallback = Callable[[dict[str, Any]], None]


def _fast_metrics(worker) -> dict[str, Any]:
    metrics = worker.metrics()
    return {name: getattr(metrics, name) for name in (
        "model_updates", "actor_updates", "replay_size", "snapshot_version"
    )}


def _fast_metric_delta(before: dict[str, Any], after: dict[str, Any]) -> dict[str, int]:
    return {name: int(after[name]) - int(before[name]) for name in before}


class _ProgressHandoff:
    """Bounded best-effort callback delivery outside the control/UI thread."""
    def __init__(self, callback: ProgressCallback, *, capacity: int = 32):
        self._callback = callback
        self._queue: Queue = Queue(maxsize=capacity)
        self._stop = Event()
        self._thread = Thread(target=self._run, name="atlas-progress", daemon=True)
        self._thread.start()

    def submit(self, item: dict[str, Any]) -> None:
        try:
            self._queue.put_nowait(item)
        except Full:
            try:
                self._queue.get_nowait()
            except Empty:
                pass
            try:
                self._queue.put_nowait(item)
            except Full:
                pass

    def _run(self) -> None:
        while not self._stop.is_set() or not self._queue.empty():
            try:
                item = self._queue.get(timeout=.05)
            except Empty:
                continue
            try:
                self._callback(item)
            except Exception:
                pass

    def close(self, timeout: float = .25) -> None:
        self._stop.set()
        self._thread.join(timeout=timeout)


def _monitor_safe_payload(value):
    """Keep exception text out of the monitor, including lifecycle events."""
    if isinstance(value, dict):
        return {key: ('details withheld' if isinstance(key, str) and
                      (key in ('reason', 'error') or key.endswith('_error')) else
                      _monitor_safe_payload(item)) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_monitor_safe_payload(item) for item in value]
    return value


def _monitor_reference(tracking):
    """Describe the last effective controller reference; never advance its clock."""
    poses = getattr(tracking, '_last_effective_poses', None)
    if poses is not None:
        return {'source': 'last_effective_reference', 'frame': 'world',
                'reference_tick': tracking.tick_index - 1,
                'poses': {name: {'position_m': [float(v) for v in pose['position_m']],
                                 'quaternion_wxyz': [float(v) for v in pose['quaternion_wxyz']]}
                          for name, pose in poses.items()}}
    tcp = getattr(tracking, 'commanded_tcp', None)
    if tcp is None:
        return None
    values = tcp.reshape(2, 3).tolist()
    return {'source': 'last_effective_reference', 'frame': 'world',
            'reference_tick': tracking.tick_index - 1,
            'positions_m': {'left_tcp': values[0], 'right_tcp': values[1]}}


def monitor_model_event(monitor, event, *, tick=None):
    """Forward a display-only subset of public worker progress, never the model envelope."""
    fields = {
        'request_start': ('round',), 'request_result': ('round', 'finish_reason', 'tool_call_count'),
        'request_error': ('error',), 'request_cancelled': ('reason',),
        'reasoning_summary': ('summary', 'summary_index', 'update'),
        'reasoning_summary_unavailable': ('status',),
        'tool_call': ('call_id', 'name'), 'tool_result': ('call_id', 'name'),
        'validated_action': (),
    }
    if event.kind not in fields:
        return
    payload = event.public if isinstance(event.public, dict) else {}
    public = {key: payload[key] for key in fields[event.kind] if key in payload
              and isinstance(payload[key], (str, int, float, bool))}
    if event.kind == 'request_start':
        public['frame_ids'] = [row['frame_id'] for row in payload.get('source_context', ())
                               if isinstance(row, dict) and type(row.get('frame_id')) is int]
    if event.kind in ('tool_result', 'tool_call'):
        data = payload.get('summary' if event.kind == 'tool_result' else 'arguments')
        if isinstance(data, dict):
            for key in ('status', 'frame_id', 'phrase', 'prompt_text', 'count', 'score', 'detection_count'):
                if isinstance(data.get(key), (str, int, float, bool)):
                    public[key] = data[key]
            if isinstance(data.get('candidates'), list):
                public['candidate_count'] = len(data['candidates'])
    public = _monitor_safe_payload(public)
    tag = event.tag
    monitor.emit(dict(kind=event.kind, public=public, role=event.role, request_id=event.request_id,
                      tick=tick, sequence=tag.sequence, order=event.order, episode=tag.episode,
                      attempt=tag.attempt, spec_version=tag.spec_version, task_id=tag.task_id,
                      definition_digest=tag.definition_digest))


def _model_handler_factory(*, client_factory, client_options, roles, media_scopes,
                           sam3_factory=None, demo_reader_factory=None):
    # Called in a spawned process. The application, not a model response, injects
    # these trusted constructors after configuring its provider and media scope.
    resources = []
    try:
        client = client_factory(**client_options)
        resources.append(client)
        sam3 = None if sam3_factory is None else sam3_factory()
        resources.append(sam3)
        demo_reader = (None if demo_reader_factory is None or "demo" not in media_scopes
                       else demo_reader_factory())
        resources.append(demo_reader)
        return ModelJobHandler(client, roles, media_scopes=media_scopes,
                               sam3=sam3, demo_reader=demo_reader)
    except Exception:
        for resource in reversed(resources):
            close = getattr(resource, "close", None)
            if callable(close):
                try:
                    close()
                except Exception:
                    pass  # Preserve the initialization failure while closing other resources.
        raise


def prepare_model_worker(*, client_factory, client_options, agent_config_dir, media_scopes,
                         sam3_factory=None, demo_reader_factory=None, model_trace_output=None):
    if "robot_rgb" not in media_scopes:
        raise PermissionError("configure the user's API and robot_rgb scope before starting its worker")
    roles = {role: read_config(agent_config_dir / f"{role}.yaml") for role in
             ("outcome_reviewer", "online_planner", "slow_refiner", "revision_scorer")}
    return BackgroundWorker(_model_handler_factory, options={
        "client_factory": client_factory, "client_options": dict(client_options), "roles": roles,
        "media_scopes": tuple(media_scopes), "sam3_factory": sam3_factory,
        "demo_reader_factory": demo_reader_factory,
    }, capacity=1, trace_output=model_trace_output)


def compose_model_dispatcher(tracking, compiled, *, initial_hold_id: str | None, client_factory,
                             client_options: dict, agent_config_dir: Path, media_scopes=(),
                             config: DispatcherConfig | None = None,
                             sam3_factory=None, demo_reader_factory=None, session=None,
                             model_trace_output=None, trace_event=None, prepared_worker=None,
                             replaceable_worker=False) -> ModelDispatcher:
    config = config or DispatcherConfig()

    def new_worker():
        return prepare_model_worker(client_factory=client_factory, client_options=client_options,
                                    agent_config_dir=agent_config_dir, media_scopes=media_scopes,
                                    sam3_factory=sam3_factory, demo_reader_factory=demo_reader_factory,
                                    model_trace_output=model_trace_output)

    worker = prepared_worker if prepared_worker is not None else new_worker()
    try:
        if replaceable_worker:
            from .workers import ReplaceableWorker
            worker = ReplaceableWorker(worker, new_worker)
        return ModelDispatcher(tracking, compiled, worker, initial_hold_id=initial_hold_id, config=config,
                               session=session, trace_event=trace_event)
    except Exception:
        worker.close()
        raise


class _PreparedTaskLearning:
    def __init__(self, owner, definition, actor, worker):
        self.owner, self.definition, self.actor, self.worker = owner, definition, actor, worker
        self.closed = False
        self.transferred = False

    def close(self):
        if self.closed or self.transferred:
            return
        self.closed = True
        if self.worker._thread is not None:
            self.worker.stop(drain=True)


class AtlasApplication:
    """Own learning/model lifetimes; the caller owns the injected simulator.

    Enter once, explicitly run episodes, then close. The same frozen tracker,
    learner/replay and bounded session survive across episodes. No automatic
    retries, model requests, world reset or physics occur on construction.
    """
    def __init__(self, tracking, *, initial_hold_id: str | None, agent_config_dir: Path, definition=None,
                 task_learning_factory=None):
        from atlas_harness.core.session import SessionState
        self.tracking = tracking
        self._task_learning_factory = task_learning_factory
        self.definition = definition
        self.initial_hold_id = initial_hold_id
        self.agent_config_dir = Path(agent_config_dir)
        self.session = SessionState()
        self._started = False
        self._closed = False
        self._dispatcher = None
        self.latest_compiled = None
        self.results = deque(maxlen=32)

    def __enter__(self):
        if self._started or self._closed:
            raise RuntimeError("application lifetime cannot be entered twice")
        if self.tracking.worker is not None:
            self.tracking.worker.start()
        self._started = True
        return self

    def start_standing(self, *, height_m: float, cancel_event=None, progress_callback=None) -> None:
        if not self._started or self._closed or self.tracking.worker is not None:
            raise RuntimeError("standing requires an open task-independent application")
        self.tracking.start_standing(height_m, cancel_event=cancel_event, progress_callback=progress_callback)

    def prepare_task(self, definition):
        if not self._started or self._closed or self._task_learning_factory is None:
            raise RuntimeError("task preparation requires an open deferred-learning application")
        if definition.control_mode != self.tracking.control_mode:
            raise ValueError("task control mode differs from standing control")
        actor, worker = self._task_learning_factory(definition)
        attachment = _PreparedTaskLearning(self, definition, actor, worker)
        try:
            worker.start()
        except BaseException:
            attachment.close()
            raise
        return attachment

    def attach_task(self, attachment) -> None:
        if (not self._started or self._closed or self._dispatcher is not None or
                self.tracking.worker is not None or attachment.owner is not self or attachment.closed):
            raise RuntimeError("task attachment requires an open idle standing application")
        self.definition = attachment.definition
        self.tracking.actor, self.tracking.worker = attachment.actor, attachment.worker
        attachment.transferred = True

    def run_episode(self, compiled, *, client_factory, client_options: dict,
                    media_scopes=(), config: DispatcherConfig | None = None,
                    sam3_factory=None, demo_reader_factory=None, cancel=None, realtime: bool = True,
                    seed: int | None = None, progress: ProgressCallback | None = None,
                    panel=None, physics_evaluator=None, model_trace_output=None,
                    prepared_worker=None, tracking_initialized=False, monitor=None) -> EpisodeResult:
        if not self._started or self._closed or self._dispatcher is not None:
            raise RuntimeError("episodes require an open, idle application lifetime")
        identity = (compiled.definition.task_id, compiled.definition.definition_digest)
        if self.definition is None:
            self.definition = compiled.definition
        if identity != (self.definition.task_id, self.definition.definition_digest):
            raise ValueError("close and rebuild the application before switching tasks")
        # Reuse revisions only after confirming the caller selected this same task.
        if self.latest_compiled is not None:
            compiled = self.latest_compiled
        trace = None
        if model_trace_output is not None:
            from uuid import uuid4
            from .model_trace import AsyncPublicTraceWriter, TraceIdentity
            producer = f"parent-{uuid4().hex}"
            trace = AsyncPublicTraceWriter(Path(model_trace_output) / f"{producer}.jsonl",
                                           TraceIdentity(*identity), producer)

        prior_episode = self.session.episode_id

        def trace_event(kind, public):
            if monitor is not None and kind != 'event_received':
                monitor.emit(dict(kind=kind, public=_monitor_safe_payload(public), tick=self.tracking.tick_index,
                                  task_id=identity[0], definition_digest=identity[1],
                                  episode=self.session.episode_id, attempt=self.session.attempt_id,
                                  spec_version=self.session.active_spec_version))
            if trace is None:
                return
            from .model_trace import TraceIdentity
            started = self.session.episode_id != prior_episode
            event_identity = (TraceIdentity(*identity, self.session.episode_id,
                                            self.session.attempt_id, self.session.active_spec_version)
                              if started else TraceIdentity(*identity, prior_episode + 1, 0,
                                                             compiled.task_spec.version))
            trace.emit(kind, public=public, sim_tick=self.tracking.tick_index if started else None,
                       identity=event_identity)

        complete = False
        try:
            dispatcher = compose_model_dispatcher(
                self.tracking, compiled, initial_hold_id=self.initial_hold_id,
                client_factory=client_factory, client_options=client_options,
                agent_config_dir=self.agent_config_dir, media_scopes=media_scopes, config=config,
                sam3_factory=sam3_factory, demo_reader_factory=demo_reader_factory, session=self.session,
                model_trace_output=model_trace_output, trace_event=trace_event, prepared_worker=prepared_worker,
                replaceable_worker=monitor is not None,
            )
            self._dispatcher = dispatcher
            before = _fast_metrics(self.tracking.worker)
            run_dispatcher(dispatcher, cancel=cancel, realtime=realtime,
                           progress=progress, panel=panel, trace_event=trace_event,
                           tracking_initialized=tracking_initialized, monitor=monitor)
            retained = self.session.recent_summaries()
            attempts = tuple(vars(row).copy() for row in retained
                             if getattr(row, "episode_id", self.session.episode_id) == self.session.episode_id)
            if physics_evaluator is None:
                evaluation = {"status": "unknown", "geometry_success": None}
            else:
                try:
                    evaluation = physics_evaluator()
                except Exception as exc:
                    evaluation = {
                        "status": "error", "geometry_success": None,
                        "error": f"{type(exc).__name__}: {exc}",
                    }
            after = _fast_metrics(self.tracking.worker)
            actual_seed = getattr(self.tracking.simulator, "episode_seed", seed)
            actor_version = self.tracking.actor.actor_version
            model_declared_finish = getattr(dispatcher, "model_declared_finish", False)
            result = EpisodeResult(
                episode=self.session.episode_id,
                seed=actual_seed,
                success=model_declared_finish,
                reason=dispatcher.reason,
                final_stage=dispatcher.stage,
                attempts=attempts,
                actor_version=actor_version,
                dropped_transitions_cumulative=self.tracking.dropped_transitions,
                revisions_proposed=dispatcher.revisions_proposed,
                revisions_activated=dispatcher.revisions_activated,
                independent_physics_evaluation=evaluation,
                fast_metrics_before=before,
                fast_metrics_after=after,
                fast_metrics_delta=_fast_metric_delta(before, after),
                adopted_actor_version=actor_version,
                revisions_staged=getattr(dispatcher, "revisions_staged", 0),
                model_requests=dispatcher.model_requests,
                model_errors=dispatcher.model_errors,
                actions_activated=dispatcher.actions_activated,
                actions_rejected=dispatcher.actions_rejected,
                last_model_error=dispatcher.last_model_error,
                actions_accepted=getattr(dispatcher, "actions_accepted", 0),
                auxiliary_errors=getattr(dispatcher, "auxiliary_errors", 0),
                last_auxiliary_error=getattr(dispatcher, "last_auxiliary_error", None),
                last_action_error=getattr(dispatcher, "last_action_error", None),
                model_declared_finish=model_declared_finish,
                task_id=identity[0], definition_digest=identity[1],
            )
            self.results.append(result)
            # Only the task actually used by this dispatcher, including activated
            # retry-boundary revisions, becomes the next episode's incumbent.
            self.latest_compiled = dispatcher.compiled
            complete = True
            return result
        except BaseException as exc:
            trace_event("episode_error", {"error_type": type(exc).__name__})
            raise
        finally:
            try:
                if self._dispatcher is not None:
                    self._dispatcher.close()
            finally:
                self._dispatcher = None
                if trace is not None:
                    trace.close(complete=complete)

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            if self._dispatcher is not None:
                self._dispatcher.close()
        finally:
            try:
                if self._started and self.tracking.worker is not None:
                    self.tracking.worker.stop(drain=True)
            finally:
                close_tracker = getattr(getattr(self.tracking, "tracker", None), "close", None)
                if close_tracker is not None:
                    close_tracker()

    def __exit__(self, *_):
        self.close()


def compose_application(*, simulator, project_root: str | Path | None = None,
                        reference_config="configs/control/references.yaml", reference_catalog=None,
                        tracker_config="configs/control/scalebfm.yaml", robot_config="configs/robots/g1_body.yaml",
                        hand_config="configs/robots/revo2.yaml", fast_config="configs/control/fast.yaml",
                        tracker_device="cuda", learner_device="cpu", pending_capacity=4096,
                        definition=None, control_mode=None, online_updates=True, policy_inference=None,
                        defer_task_learning=False) -> AtlasApplication:
    """Explicitly load local configuration/weights, without starting any worker.

    Empty/mismatched catalogs fail before checkpoint loading. Real scene creation
    and TaskCompiler/media-tool preparation remain the caller's responsibility.
    """
    from .composition import TrackingLoop, project_path, project_root as default_root
    from atlas_harness.storage.reference_catalog import load_reference_catalog
    from atlas_harness.adapters.hands import create_hand_controller, validate_hand_config
    from atlas_harness.adapters.brainco.hand import HandStage
    from atlas_harness.learning.config import load_fast_config
    from atlas_harness.learning.control import ActorController
    from atlas_harness.learning.learner import FastLearner
    from atlas_harness.learning.worker import FastTrainingWorker

    root = default_root() if project_root is None else Path(project_root).resolve()
    mode = (7 if definition is None else definition.control_mode) if control_mode is None else control_mode
    if type(mode) is not int or mode not in (1, 2, 7):
        raise ValueError("control_mode must be integer 1, 2, or 7")
    if definition is not None and mode != definition.control_mode:
        raise ValueError("control mode must be resolved in the task identity before composition")
    if defer_task_learning and (definition is not None or mode != 2):
        raise ValueError("deferred task learning requires task-independent mode 2")
    catalog = None
    entry_config = None
    if mode == 7:
        catalog = (load_reference_catalog(reference_config, project_root=root)
                   if reference_catalog is None else reference_catalog)
        from atlas_harness.core.reference_entry import StartupEntryConfig
        entry_config = StartupEntryConfig(**read_config(project_path(reference_config, root)).get("startup_entry", {}))
    elif reference_catalog is not None:
        raise ValueError("sparse composition cannot accept a prepared motion catalog")
    control = read_config(project_path(tracker_config, root))
    control["mode"] = mode
    robot = read_config(project_path(robot_config, root))
    hands = read_config(project_path(hand_config, root))
    validate_hand_config(hands)
    fast = load_fast_config(project_path(fast_config, root))
    for motion in (() if catalog is None else catalog.motions.values()):
        if (set(motion.body_names) != set(control["selected_body_names"])
                or set(motion.joint_names) != set(robot["joint_names"])):
            raise ValueError("catalog and tracker must name the same body joints and links")
    from atlas_harness.adapters.scalebfm.tracker import ScaleBFMTracker
    tracker = ScaleBFMTracker(control, robot, project_root=root,
                              device="cpu" if policy_inference is not None else tracker_device,
                              policy_inference=policy_inference)
    startup_fk = None
    if catalog is not None:
        layout = catalog.motions[catalog.initial_hold_id]
        joint_order = [layout.joint_names.index(name) for name in tracker.joint_names]
        body_order = [tracker.body_names.index(name) for name in layout.body_names]

        def startup_fk(q, root_pos, root_quat):
            positions, quaternions = tracker.reference_fk(q[:, joint_order], root_pos, root_quat)
            return positions[:, body_order], quaternions[:, body_order]

    import hashlib
    import json
    from dataclasses import asdict
    def make_learning(task_definition):
        if task_definition is not None:
            for modes in task_definition.hand_modes.values():
                for hand_mode in modes:
                    HandStage(hand_mode)
        # Historical simulation scopes serialized the final hand stage under
        # control_mode. Preserve those existing snapshots; real G1 identities use
        # the actual mode for both direct and deferred composition.
        scope_mode = mode
        if (task_definition is not None and
                task_definition.robot_context.get("asset_source") != "g1_edu_real"):
            for modes in task_definition.hand_modes.values():
                for hand_mode in modes:
                    scope_mode = hand_mode
        scope = ""
        if task_definition is not None or scope_mode != 7:
            scope_fields = {
                "task_id": "" if task_definition is None else task_definition.task_id,
                "definition_digest": "" if task_definition is None else task_definition.definition_digest,
                "joint_names": robot["joint_names"], "body_names": control["selected_body_names"],
                "tcp_sides": ["left", "right"], "action_dimension": fast.dimension,
                "fast": asdict(fast), "hands": hands,
            }
            if scope_mode != 7:
                scope_fields.update(control_mode=scope_mode, target_semantics="world-tcp-pose-v1")
            scope = hashlib.sha256(json.dumps(scope_fields, sort_keys=True, allow_nan=False).encode()).hexdigest()
        worker = FastTrainingWorker(FastLearner(fast, device=learner_device, scope=scope),
                                    online_updates=online_updates)
        return ActorController(fast, device=learner_device, scope=scope), worker
    configure_tracker = getattr(simulator, "configure_tracker", None)
    if configure_tracker is not None:
        configure_tracker(tracker, control, robot)
    actor, worker = (None, None) if defer_task_learning else make_learning(definition)
    tracking = TrackingLoop(
        simulator, tracker, None if catalog is None else catalog.manager(),
        {side: create_hand_controller(hands, side=side, dt=.02) for side in ("left", "right")}, hands,
        actor, worker, pending_capacity=pending_capacity,
        startup_entry=entry_config, startup_fk=startup_fk,
    )
    return AtlasApplication(tracking, initial_hold_id=None if catalog is None else catalog.initial_hold_id,
                            agent_config_dir=root / "configs/agents", definition=definition,
                            task_learning_factory=make_learning if defer_task_learning else None)


def run_isaac_task(compiled, *, client_factory, client_options: dict,
                   media_scopes=(), project_root=None, reference_config=None,
                   task_config="configs/tasks/box_transport.yaml", demo_manifest=None, sam3_config=None,
                   device="cuda:0", learner_device="cpu", headless=True, seed=None, cancel=None,
                   dispatcher_config: DispatcherConfig | None = None,
                   reference_sources=None, model_trace_output=None, robot_profile_config=None, control_mode=None, execution_config=None):
    """Run only an Isaac task, retaining the historical explicit entry point."""
    return _run_simulation_task(**locals(), simulator_backend="isaac")


def run_mujoco_task(compiled, **options):
    """Run only a MuJoCo task through the same application lifecycle."""
    return _run_simulation_task(compiled, **options, simulator_backend="mujoco")


def run_g1_real_task(compiled, **options):
    """Run one compiled task on the explicitly selected G1 execution port."""
    from threading import Event
    from .g1_control_channel import OwnerChannel

    definition = compiled.definition
    with OwnerChannel(definition.task_id, definition.definition_digest, Event()):
        return _run_simulation_task(compiled, **options, simulator_backend="g1_edu_real")


def _backend_inputs(package):
    if package.simulator_backend == "g1_edu_real":
        settings = package.execution_config
        return settings, {"robot_config": settings["body_config"], "hand_config": settings["hand_config"],
                          "tracker_config": settings["tracker_config"], "online_updates": settings["online_updates"],
                          "policy_inference": settings.get("policy_inference")}
    robot = package.simulation_config["robot"]
    return package.simulation_config, {"robot_config": robot["body_config"], "hand_config": robot["hand_config"]}


def _simulation_launcher(backend):
    if backend == "g1_edu_real":
        from atlas_harness.adapters.g1_real.adapter import launch_g1_real
        return launch_g1_real
    if backend == "isaac":
        from atlas_harness.adapters.isaac_arena.launcher import launch_isaac_arena
        return launch_isaac_arena
    if backend == "mujoco":
        from atlas_harness.adapters.mujoco.launcher import launch_mujoco
        return launch_mujoco
    raise ValueError(f"unsupported simulator backend: {backend!r}")


def _run_simulation_task(compiled, *, client_factory, client_options: dict,
                   media_scopes=(), project_root=None, reference_config=None,
                   task_config="configs/tasks/box_transport.yaml", demo_manifest=None, sam3_config=None,
                   device="cuda:0", learner_device="cpu", headless=True, seed=None, cancel=None,
                   dispatcher_config: DispatcherConfig | None = None,
                   reference_sources=None, model_trace_output=None, robot_profile_config=None, control_mode=None,
                   simulator_backend, execution_config=None):
    """Own the real scene and application lifetimes around an already compiled task.

    Optional local tools are enabled only by explicit configuration. Compilation
    can run before Isaac/GPU startup; there is no substitute provider or motion.
    """
    from functools import partial
    from .composition import project_root as default_root
    from .task_compilation import demo_reader_factory
    from .sam3_tool import create_sam3_tool

    if "robot_rgb" not in media_scopes:
        raise PermissionError("robot_rgb scope is required before launching a model-driven task")
    if demo_manifest is not None and "demo" not in media_scopes:
        raise PermissionError("demo scope is required for the requested demo tool")
    root = default_root() if project_root is None else Path(project_root).resolve()
    from atlas_harness.storage.reference_catalog import load_reference_catalog
    from atlas_harness.storage.tasks import load_task_package
    from .reference_preparation import prepare_task_catalog
    package = load_task_package(task_config, project_root=root, manifest=demo_manifest,
                                source_references=reference_sources, reference_config=reference_config,
                                robot_config=robot_profile_config, control_mode=control_mode,
                                **({} if execution_config is None else {"execution_config": execution_config}))
    if package.simulator_backend != simulator_backend:
        raise ValueError(f"this entry point requires a {simulator_backend} task package")
    if package.definition != compiled.definition:
        raise ValueError("compiled task and selected runtime package differ")
    missing = [name for name, item in package.inspect()["paths"].items() if not item["exists"]]
    if missing:
        raise FileNotFoundError(f"task resources are missing: {missing}")
    reference_config, demo_manifest = package.reference_config, package.manifest
    if demo_manifest is not None and "demo" not in media_scopes:
        raise PermissionError("demo scope is required for task media")
    catalog = None
    if package.definition.control_mode == 7:
        catalog = prepare_task_catalog(load_reference_catalog(reference_config, project_root=root),
                                       compiled, package.source_references, project_root=root)
    if sam3_config is not None:
        create_sam3_tool(project_root=root, config_path=sam3_config).close()  # Local config only; no CUDA.
    if demo_manifest is not None:
        from atlas_harness.storage.demos import load_demo_bundle
        bundle = load_demo_bundle(demo_manifest, project_root=root)
        if bundle.demo_id != compiled.demo_id:
            raise ValueError("runtime demo must match the compiled demonstration")
    sam3 = None if sam3_config is None else partial(create_sam3_tool, project_root=root, config_path=sam3_config)
    demo = None if demo_manifest is None else demo_reader_factory(demo_manifest, project_root=root)
    raw_config, controller_options = _backend_inputs(package)
    launcher = _simulation_launcher(simulator_backend)
    with launcher(root, task_config=task_config, headless=headless, device=device,
                  seed=seed, cancel=cancel, raw_task_config=raw_config) as simulator:
        with compose_application(simulator=simulator, project_root=root, reference_config=reference_config,
                                 reference_catalog=catalog, definition=package.definition,
                                 **controller_options,
                                 tracker_device=device, learner_device=learner_device) as application:
            return application.run_episode(
                compiled, client_factory=client_factory, client_options=client_options,
                media_scopes=media_scopes, config=dispatcher_config, sam3_factory=sam3,
                demo_reader_factory=demo, cancel=cancel, model_trace_output=model_trace_output,
                physics_evaluator=simulator.evaluate_task_geometry,
            )


def run_isaac_experiment(compiled, *, client_factory, client_options: dict, media_scopes=(),
                         project_root=None, reference_config=None,
                         reference_sources=None, task_config=None,
                         demo_manifest=None, sam3_config=None, episodes: int = 10,
                         debug: bool = True, debug_only: bool = False, seed: int = 17,
                         device="cuda:0",
                         learner_device="cpu", headless: bool = False, cancel=None,
                         progress: ProgressCallback | None = None, panel_factory=None,
                         task_package=None, model_trace_output=None, robot_profile_config=None,
                         control_mode=None, execution_config=None, sam3_worker_command=None) -> ExperimentSummary:
    """Run the historical Isaac debug/main lifecycle; never select another engine."""
    return _run_simulation_experiment(**locals(), simulator_backend="isaac")


def run_mujoco_experiment(compiled, **options) -> ExperimentSummary:
    """Run a MuJoCo debug/main group with isolated applications and one simulator."""
    return _run_simulation_experiment(compiled, **options, simulator_backend="mujoco")


def run_g1_real_experiment(compiled, **options) -> ExperimentSummary:
    """Run the selected G1 task over measured state and a single physical command owner."""
    from threading import Event
    from .g1_control_channel import OwnerChannel

    definition = compiled.definition
    shutdown = options.get('cancel')
    if shutdown is None:
        shutdown = Event()
        options['cancel'] = shutdown
    with OwnerChannel(definition.task_id, definition.definition_digest, shutdown) as owner:
        return _run_simulation_experiment(compiled, **options, simulator_backend="g1_edu_real",
                                          owner_channel=owner)


def _run_simulation_experiment(compiled, *, client_factory, client_options: dict, media_scopes=(),
                         project_root=None, reference_config=None,
                         reference_sources=None, task_config=None,
                         demo_manifest=None, sam3_config=None, episodes: int = 10,
                         debug: bool = True, debug_only: bool = False, seed: int = 17,
                         device="cuda:0",
                         learner_device="cpu", headless: bool = False, cancel=None,
                         progress: ProgressCallback | None = None, panel_factory=None,
                         task_package=None, model_trace_output=None, robot_profile_config=None,
                         control_mode=None, simulator_backend, execution_config=None,
                         sam3_worker_command=None, owner_channel=None) -> ExperimentSummary:
    """Run an isolated debug episode, then a fresh persistent learning group.

    The group owns one simulator/application and carries forward only learner state
    and the most recently activated CompiledTask. Results remain bounded in memory;
    ``success`` reports a model finish declaration, while physical evaluation is separate.
    """
    if type(episodes) is not int or episodes < 1 or type(seed) is not int:
        raise ValueError("positive episode count and integer seed required")
    if type(debug) is not bool or type(debug_only) is not bool:
        raise TypeError("debug and debug_only must be booleans")
    if debug_only and not debug:
        raise ValueError("debug_only requires the debug episode")
    from functools import partial
    from .composition import project_root as default_root
    from .sam3_tool import create_sam3_tool
    from .task_compilation import demo_reader_factory

    root = default_root() if project_root is None else Path(project_root).resolve()
    from atlas_harness.storage.reference_catalog import load_reference_catalog
    from .reference_preparation import prepare_task_catalog

    from atlas_harness.storage.tasks import load_task_package
    if task_config is None:
        task_config = task_package.config_path if task_package is not None else "configs/tasks/box_transport.yaml"
    # A preloaded package is an explicit immutable selector. Preserve its profile
    # during the mandatory runtime reload unless the caller explicitly conflicts.
    if task_package is not None and robot_profile_config is None:
        robot_profile_config = task_package.robot_config_path
    if task_package is not None and execution_config is None:
        execution_config = getattr(task_package, "execution_config_path", None)
    if task_package is not None and control_mode is None:
        control_mode = task_package.definition.control_mode
    package = load_task_package(task_config, project_root=root, manifest=demo_manifest,
                                source_references=reference_sources, reference_config=reference_config,
                                robot_config=robot_profile_config, control_mode=control_mode,
                                **({} if execution_config is None else {"execution_config": execution_config}))
    if package.simulator_backend != simulator_backend:
        raise ValueError(f"this entry point requires a {simulator_backend} task package")
    if task_package is not None and package != task_package:
        raise ValueError("explicit runtime selectors conflict with the supplied task package")
    if (compiled.definition.task_id, compiled.definition.definition_digest) != (
            package.definition.task_id, package.definition.definition_digest):
        raise ValueError("compiled task and selected runtime package differ; recompile the selected inputs")
    if "robot_rgb" not in media_scopes or (package.manifest is not None and "demo" not in media_scopes):
        raise PermissionError("authorize the task's actual media scopes before launching the simulator")
    missing = [name for name, item in package.inspect()["paths"].items() if not item["exists"]]
    if missing:
        raise FileNotFoundError(f"task resources are missing: {missing}")
    reference_config, reference_sources, demo_manifest = package.reference_config, package.source_references, package.manifest
    if demo_manifest is not None:
        from atlas_harness.storage.demos import load_demo_bundle
        if load_demo_bundle(demo_manifest, project_root=root).demo_id != compiled.demo_id:
            raise ValueError("runtime demo must match the compiled demonstration")
    elif compiled.demo_id is not None:
        raise ValueError("reference-only task cannot run a demonstration-bound compilation")
    task_catalog = None
    if package.definition.control_mode == 7:
        base_catalog = load_reference_catalog(reference_config, project_root=root)
        task_catalog = prepare_task_catalog(base_catalog, compiled, reference_sources, project_root=root)
    if sam3_worker_command is not None and sam3_config is None:
        raise ValueError("SAM3 worker command requires a SAM3 configuration")
    sam3 = None if sam3_config is None else partial(create_sam3_tool, project_root=root,
                                                    config_path=sam3_config,
                                                    command_argv=sam3_worker_command)
    demo = None if demo_manifest is None else demo_reader_factory(demo_manifest, project_root=root)
    config = DispatcherConfig()

    panel = None
    debug_result = None
    results = []
    latest = compiled
    # Debug and main applications own isolated learners over one simulator
    # lifetime (also preserving Isaac's process-singleton Kit ownership).
    raw_config, controller_options = _backend_inputs(package)
    launcher = _simulation_launcher(simulator_backend)
    with launcher(root, task_config=task_config, headless=headless, device=device,
                  seed=seed, cancel=cancel, raw_task_config=raw_config) as simulator:
        if simulator_backend == 'g1_edu_real':
            bind_owner = getattr(simulator, 'bind_control_owner', None)
            if owner_channel is None or not callable(bind_owner):
                raise RuntimeError('G1 control requires the exclusive ScaleBridge owner')
            bind_owner(owner_channel)
        if panel_factory is not None:
            panel = panel_factory()
        try:
            if debug:
                with compose_application(simulator=simulator, project_root=root,
                                         reference_config=reference_config, reference_catalog=task_catalog,
                                         tracker_device=device, learner_device=learner_device,
                                         **controller_options,
                                         definition=package.definition) as debug_application:
                    debug_result = debug_application.run_episode(
                        compiled, client_factory=client_factory, client_options=client_options,
                        media_scopes=media_scopes, config=config,
                        sam3_factory=sam3, demo_reader_factory=demo, cancel=cancel,
                        progress=progress, panel=panel, model_trace_output=model_trace_output,
                        physics_evaluator=simulator.evaluate_task_geometry,
                    )
                # Release the debug tracker/learner before loading the main group.
                del debug_application
            # A fresh application guarantees debug replay/learner/task revisions do
            # not enter the experiment group; only the physical episode reset occurs.
            if not debug_only:
                with compose_application(simulator=simulator, project_root=root,
                                         reference_config=reference_config,
                                         reference_catalog=task_catalog, tracker_device=device,
                                         learner_device=learner_device, definition=package.definition,
                                         **controller_options) as application:
                    for _ in range(episodes):
                        if cancel is not None and cancel.is_set():
                            break
                        result = application.run_episode(
                            latest, client_factory=client_factory, client_options=client_options,
                            media_scopes=media_scopes, config=config,
                            sam3_factory=sam3, demo_reader_factory=demo, cancel=cancel,
                            progress=progress, panel=panel, model_trace_output=model_trace_output,
                            physics_evaluator=simulator.evaluate_task_geometry,
                        )
                        results.append(result)
                        latest = application.latest_compiled
        finally:
            if panel is not None:
                panel.close()
    return ExperimentSummary(debug_result, tuple(results), latest)


def run_dispatcher(dispatcher: ModelDispatcher, *, cancel=None,
                   realtime: bool = True, progress: ProgressCallback | None = None,
                   panel=None, trace_event=None, tracking_initialized=False, monitor=None) -> tuple[bool, str]:
    """Keep physics ticking during network work; only consume ready model output.

    Real-time pacing prevents a fast simulator from ageing every API request by
    minutes of simulated time. It is not a claim of hard real-time scheduling.
    """
    deadline = time.monotonic()
    handoff = None if progress is None else _ProgressHandoff(progress)
    try:
        if tracking_initialized:
            dispatcher.start(tracking_initialized=True)
        else:
            def startup_progress(status):
                if monitor is not None:
                    monitor.publish('body', dict(status))
            if cancel is None and monitor is None:
                dispatcher.start()
            else:
                dispatcher.start(cancel_event=cancel, progress_callback=startup_progress if monitor is not None else None)
        for loop_index in count():
            if cancel is not None and cancel.is_set():
                if not dispatcher.terminal:
                    dispatcher._terminate(False, "cancelled")
                break
            command = monitor.take_request() if monitor is not None else None
            tick_start = time.monotonic()
            try:
                if command is not None:
                    if command['op'] == 'pause':
                        dispatcher.pause()
                    elif command['op'] == 'resume':
                        dispatcher.resume()
                    else:
                        raise ValueError('unknown monitor request')
                dispatcher.tick()
                if command is not None:
                    # The synchronous tick returned. A terminal tick may have skipped
                    # its write (for instance if the incoming state already fell).
                    applied = not dispatcher.terminal
                    monitor.publish('task', {'state': dispatcher.pause_state, 'stage': dispatcher.stage,
                                             'task_id': dispatcher.definition.task_id})
                    monitor.ack(command['request_id'], 'applied' if applied else 'failed',
                                tick=dispatcher.tracking.tick_index, state_after=dispatcher.pause_state)
            except Exception as exc:
                if command is not None:
                    monitor.ack(command['request_id'], 'failed', error_type=type(exc).__name__)
                if not dispatcher.terminal or dispatcher.reason != "control fault":
                    raise
                dispatcher.reason = ("cancelled" if tracking_initialized and cancel is not None
                                     and cancel.is_set() and isinstance(exc, InterruptedError)
                                     else f"control fault: {type(exc).__name__}: {exc}")
            tick_ms = (time.monotonic() - tick_start) * 1000
            drain_progress = getattr(dispatcher.worker, "drain_progress", None)
            events = ([] if drain_progress is None else drain_progress(
                episode=dispatcher.context.episode_id, attempt=dispatcher.context.attempt_id,
                spec_version=dispatcher.context.spec_version,
                task_id=dispatcher.context.task_id, definition_digest=dispatcher.context.definition_digest,
            ))
            if events:
                if monitor is not None:
                    for event in events:
                        monitor_model_event(monitor, event, tick=dispatcher.tracking.tick_index)
                if trace_event is not None:
                    for event in events:
                        trace_event("event_received", {"event_id": event.event_id,
                                                       "sequence": event.tag.sequence,
                                                       "kind": event.kind})
                if panel is not None:
                    # Presentation-specific row types belong to the selected panel.
                    panel.append([dict(
                        episode=event.tag.episode, attempt=event.tag.attempt,
                        spec_version=event.tag.spec_version, sequence=event.tag.sequence,
                        order=event.order, kind=event.kind, role=event.role,
                        request_id=event.request_id, public=event.public,
                        task_id=event.tag.task_id, definition_digest=event.tag.definition_digest,
                    ) for event in events])
                if handoff is not None:
                    for event in events:
                        handoff.submit({"type": "model", "event": event,
                                        "stage": dispatcher.stage,
                                        **dispatcher.execution_status,
                                        "hand_stages": dict(dispatcher.hand_stages)})
            status = {"task_id": dispatcher.context.task_id,
                      "definition_digest": dispatcher.context.definition_digest,
                      "hand_stages": dict(dispatcher.hand_stages),
                      "episode": dispatcher.context.episode_id,
                      "attempt": dispatcher.context.attempt_id,
                      "spec_version": dispatcher.context.spec_version,
                      "stage": dispatcher.stage,
                      "tick": dispatcher.tracking.tick_index,
                      **dispatcher.execution_status}
            if loop_index % 5 == 0 or dispatcher.terminal or command is not None:
                if monitor is not None:
                    import math
                    observation = dispatcher.tracking.observation
                    w, x, y, z = observation.root_quaternion_wxyz
                    norm = w*w + x*x + y*y + z*z
                    tilt = math.acos(max(-1., min(1., 1. - 2. * (x*x + y*y) / norm))) if norm else None
                    monitor.update('action', {'next_target': _monitor_reference(dispatcher.tracking)})
                    monitor.publish('task', {**status, 'state': dispatcher.pause_state,
                                             'control_tick_ms': tick_ms,
                                             'policy_timing': getattr(dispatcher.tracking, 'last_policy_timing', None),
                                             'actor_inference_ms': dispatcher.tracking.tracker.last_actor_inference_ms,
                                             'pelvis_height_m': float(observation.root_position_w[2]),
                                             'pelvis_tilt_rad': tilt,
                                             'observed_monotonic_s': observation.sim_time_s,
                                             'lowstate_age_ms': (time.monotonic() - observation.sim_time_s) * 1000})
                update_status = getattr(panel, "update_status", None)
                if callable(update_status):
                    update_status(status)
                if handoff is not None:
                    handoff.submit({"type": "status", **status})
            if dispatcher.terminal:
                break
            if realtime:
                deadline += .02
                delay = deadline - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    # Do not burst through accumulated time after a slow render.
                    deadline = time.monotonic()
        return dispatcher.success, dispatcher.reason
    finally:
        try:
            execution = getattr(dispatcher.tracking, "execution", None)
            end_episode = getattr(execution, "end_episode", None)
            if end_episode is not None:
                end_episode()
        finally:
            try:
                dispatcher.close()
            finally:
                if handoff is not None:
                    handoff.close()
