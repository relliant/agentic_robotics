"""One foreground Orin control owner, from measured body hold through one task."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import asdict
from functools import partial
import hashlib
import json
import math
from pathlib import Path
import shlex
import signal
from threading import Event
from types import SimpleNamespace
import time

from .g1_control_channel import OwnerChannel
from .runtime import _backend_inputs, compose_application, prepare_model_worker


class _Cancelled:
    """Either the physical controller or its task client can stop an attached task."""

    def __init__(self, *events):
        self.events = events

    def is_set(self):
        return any(event.is_set() for event in self.events)


@contextmanager
def _stop_on_signal(shutdown):
    originals = {}
    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            originals[sig] = signal.signal(sig, lambda *_: shutdown.set())
        yield
    finally:
        for sig, handler in originals.items():
            signal.signal(sig, handler)


def _prepare_task(package, opts, cancel, simulator, app, root, monitor):
    """Compile and start task-only resources while the owner continues tracking."""
    from .remote_model import create_remote_model_client
    from .sam3_tool import create_sam3_tool
    from .task_compilation import compile_demonstration
    from .vlm_provider import create_model_client, load_vlm_config

    config = load_vlm_config(opts['vlm_config'])
    scopes = tuple(config.get('media_scope', ()))
    if 'robot_rgb' not in scopes:
        raise PermissionError('G1 task requires robot_rgb media scope')
    client_command = opts['model_worker_command']
    factory = create_remote_model_client if client_command else create_model_client
    options = {'command': shlex.split(client_command)} if client_command else {'config': config}
    trace = opts['model_trace_output']
    from .runtime import monitor_model_event
    monitor.update('model', {'compilation': 'running'})
    try:
        result = compile_demonstration(package.manifest, package.source_references, client_factory=factory,
                                   client_options=options, media_scopes=scopes, project_root=root,
                                   definition=package.definition, model_trace_output=trace, cancel=cancel,
                                       progress=lambda event: monitor_model_event(monitor, event))
    except BaseException:
        monitor.update('model', {'compilation': 'error'})
        raise
    monitor.update('model', {'compilation': result.status})
    if result.status != 'complete' or cancel.is_set():
        raise RuntimeError(f'task compilation {result.status}: {result.reason}')
    compiled = result.output
    if ((compiled.definition.task_id, compiled.definition.definition_digest, compiled.definition.control_mode)
            != (package.definition.task_id, package.definition.definition_digest, 2)):
        raise ValueError('compiled task differs from the running control configuration')
    connector = opts['sam3_worker_command']
    sam3 = partial(create_sam3_tool, project_root=root, config_path=opts['sam3_config'],
                   command_argv=shlex.split(connector) if connector else None)
    kwargs = dict(client_factory=factory, client_options=options, media_scopes=scopes,
                  sam3_factory=sam3, model_trace_output=trace)
    attachment = app.prepare_task(package.definition)
    worker = None
    try:
        if cancel.is_set():
            raise InterruptedError('task preparation cancelled')
        worker = prepare_model_worker(agent_config_dir=app.agent_config_dir, **kwargs)
        if cancel.is_set():
            raise InterruptedError('task preparation cancelled')
        simulator.attach_task_transports(cancel_event=cancel)
        return compiled, dict(kwargs, prepared_worker=worker), attachment
    except BaseException:
        simulator.detach_task_transports()
        if worker is not None:
            worker.close()
        attachment.close()
        raise


def _serve_control(app, simulator, settings, channel, shutdown, reload_package, root):
    tracking = app.tracking
    monitor = channel.monitor
    request = future = None
    worker = attachment = None
    pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='g1-task-prepare')
    report = None
    failed = False
    error = 'controller stopped before task completion'
    try:
        def startup_progress(status):
            # Transport reports only public lifecycle/receipt information.
            if isinstance(status, dict):
                phase = status.get('phase')
                if isinstance(phase, str):
                    monitor.publish('phase', phase)
                monitor.publish('body_startup', status)

        app.start_standing(height_m=settings['standing_height_m'], cancel_event=shutdown,
                           progress_callback=startup_progress)
        deadline = time.monotonic()
        next_status = deadline
        accepting = False
        while not shutdown.is_set():
            started = time.monotonic()
            tick_ms = None
            new_tick = simulator.has_new_lowstate()
            if new_tick:
                state = tracking.tick(adaptation_enabled=False, hand_stages=None, body_only=True)
                tick_ms = (time.monotonic() - started) * 1000
                if state.fell:
                    raise RuntimeError('fall during body hold')
                if not accepting:
                    channel.ready = True
                    accepting = True
            if started >= next_status:
                observation = tracking.observation
                root_position = observation.root_position_w
                w, x, y, z = observation.root_quaternion_wxyz
                norm = w*w + x*x + y*y + z*z
                tilt = math.acos(max(-1., min(1., 1. - 2. * (x*x + y*y) / norm))) if norm else None
                standing_phase = 'standing_tracking' if tracking.planned_tcp_state['settled'] else 'standing_transition'
                phase = ('preparing_task' if request else standing_phase) if accepting else 'waiting_for_tick'
                monitor.publish('phase', phase)
                monitor.publish('standing', {'pelvis_height_m': float(root_position[2]), 'pelvis_tilt_rad': tilt,
                                             'standing_target_height_m': settings['standing_height_m'],
                                             'lowstate_age_ms': (time.monotonic() - observation.sim_time_s) * 1000,
                                             'control_tick_ms': tick_ms, 'tracking_ticks': tracking.tick_index,
                                             'policy_timing': getattr(tracking, 'last_policy_timing', None),
                                             'actor_inference_ms': getattr(tracking.tracker, 'last_actor_inference_ms', None),
                                             'actor_inference_monotonic_s': getattr(tracking.tracker, 'last_actor_inference_monotonic_s', None)})
                print(json.dumps(dict(phase=phase,
                                      lowstate_tick=simulator.last_lowstate_tick,
                                      lowstate_age_ms=(time.monotonic() - observation.sim_time_s) * 1000,
                                      control_tick_ms=tick_ms, body_write_ms=simulator.body_write_ms,
                                      pelvis_height_m=float(root_position[2]), pelvis_tilt_rad=tilt,
                                      standing_target_height_m=settings['standing_height_m'],
                                      tracking_ticks=tracking.tick_index,
                                      body_targets_sent=simulator.body_send_count)), flush=True)
                next_status = started + 1
            if request is None:
                request = channel.get_request(timeout=0)
                if request is not None:
                    cancel = _Cancelled(shutdown, request.cancel)
                    def prepare(req=request, task_cancel=cancel):
                        selected = reload_package(req, settings)
                        return selected, _prepare_task(selected, req.options, task_cancel, simulator, app, root, monitor)
                    future = pool.submit(prepare)
            if (future is not None and future.done() and
                    (new_tick or cancel.is_set() or future.cancelled() or future.exception() is not None)):
                try:
                    package, (compiled, kwargs, attachment) = future.result()
                    worker = kwargs['prepared_worker']
                    if cancel.is_set():
                        raise InterruptedError('task start cancelled')
                    if reload_package(request, settings) != package:
                        raise ValueError('task package changed during preparation')
                    app.attach_task(attachment)
                    attachment = None
                except Exception as exc:
                    if worker is not None:
                        simulator.detach_task_transports()
                        pool.submit(worker.close)
                        worker = None
                    if attachment is not None:
                        attachment.close()
                        attachment = None
                    message = f'{type(exc).__name__}: {exc}'
                    print(json.dumps({'phase':'standing_tracking', 'task_start_error':message}), flush=True)
                    request.complete(error=message)
                    request = future = None
                else:
                    future = None
                    simulator.cancel = cancel
                    print(json.dumps({'phase':'task', 'task_id':package.definition.task_id}), flush=True)
                    monitor.publish('task', {'state': 'running', 'task_id': package.definition.task_id})
                    monitor.publish('phase', 'task')
                    result = app.run_episode(compiled, tracking_initialized=True, cancel=cancel, monitor=monitor,
                                             physics_evaluator=simulator.evaluate_task_geometry, **kwargs)
                    report = asdict(result)
                    monitor.update('action', {'model_finish': result.model_declared_finish,
                                              'physical_result': report['independent_physics_evaluation']})
                    break
            deadline = max(started, deadline) + .02
            shutdown.wait(max(0., deadline - time.monotonic()))
        if channel.child_failed.is_set():
            raise RuntimeError(f'G1 low-level child exited unexpectedly ({channel.child_exit_code})')
    except BaseException as exc:
        failed = True
        error = f'{type(exc).__name__}: {exc}'
        monitor.publish('error', {'type': type(exc).__name__, 'message': 'control owner failed; see owner log'})
        monitor.publish('phase', 'error')
        raise
    finally:
        # Stop physical output before waiting for model/process cleanup.
        if not failed:
            monitor.publish('phase', 'exiting')
        shutdown.set()
        try:
            simulator.end_episode()
        finally:
            channel.stop_low_level()
            pool.shutdown(wait=True)
            if future is not None and not future.cancelled() and future.exception() is None:
                _, (_, pending_kwargs, attachment) = future.result()
                worker = pending_kwargs['prepared_worker']
                simulator.detach_task_transports()
            if attachment is not None:
                attachment.close()
            if worker is not None:
                worker.close()
            if request is not None:
                if report is None:
                    request.complete(error=error)
                else:
                    request.complete(result=report)
                if not channel.wait_idle(timeout=2.0):
                    print('G1 task client did not receive the final result before channel shutdown', flush=True)
    return report


def _hardware_config_hashes(settings):
    return {key: hashlib.sha256(Path(settings[key]).read_bytes()).hexdigest()
            for key in ('body_config', 'hand_config', 'tracker_config')}


def _reload_selected_task(request, settings, hardware_hashes):
    from .cli import _task_package
    from atlas_harness.core.task_definition import freeze
    package = _task_package(SimpleNamespace(**request.selectors))
    definition = package.definition
    if (package.simulator_backend != 'g1_edu_real' or definition.control_mode != 2
            or package.execution_config != freeze(settings)):
        raise ValueError('task is incompatible with the running G1 execution configuration or mode')
    if _hardware_config_hashes(settings) != hardware_hashes:
        raise ValueError('running G1 body, hand, or tracker configuration changed')
    if (definition.task_id, definition.definition_digest) != (request.task_id, request.digest):
        raise ValueError('task identity does not match the submitted request')
    return package


def run_control_owner(args):
    from .cli import PROJECT_ROOT
    from atlas_harness.adapters.g1_real.adapter import launch_g1_real
    from atlas_harness.storage.tasks import load_execution_config

    root = Path(PROJECT_ROOT)
    _, settings = load_execution_config(args.execution_config, project_root=root)
    if settings['backend'] != 'g1_edu_real':
        raise ValueError('control start requires a G1 real execution configuration')
    _, options = _backend_inputs(SimpleNamespace(simulator_backend='g1_edu_real', execution_config=settings))
    hardware_hashes = _hardware_config_hashes(settings)
    shutdown = Event()
    print('Securely suspend the robot: releasing the motion service can remove support; '
          'the default-pose phase moves joints before the first R2 press. '
          'Stopping output can also remove support.', flush=True)
    with _stop_on_signal(shutdown), OwnerChannel(shutdown) as channel:
        channel.ready = False
        channel.start()
        try:
            with launch_g1_real(root, raw_task_config=settings, cancel=shutdown) as simulator:
                bind_owner = getattr(simulator, 'bind_control_owner', None)
                if not callable(bind_owner):
                    raise RuntimeError('ScaleBridge transport does not provide bind_control_owner; refusing legacy DDS takeover')
                bind_owner(channel)
                channel.monitor.start_polling(simulator)
                try:
                    with compose_application(simulator=simulator, project_root=root, definition=None, control_mode=2,
                                             defer_task_learning=True, tracker_device='cpu', reference_config=None, **options) as app:
                        if _hardware_config_hashes(settings) != hardware_hashes:
                            raise ValueError('G1 body, hand, or tracker configuration changed during startup')
                        print(json.dumps({'phase':'starting_body_control'}), flush=True)
                        report = _serve_control(app, simulator, settings, channel, shutdown,
                                                partial(_reload_selected_task, hardware_hashes=hardware_hashes), root)
                finally:
                    channel.monitor.close()
        except BaseException as exc:
            channel.monitor.publish('error', {'type': type(exc).__name__, 'message': 'control owner failed; see owner log'})
            channel.monitor.publish('phase', 'error')
            raise
    if report is not None:
        print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
