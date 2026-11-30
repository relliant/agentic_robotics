"""Bounded spawned workers. Control ticks only submit/poll; they never wait."""
from __future__ import annotations

from dataclasses import dataclass
import math
import multiprocessing as mp
from queue import Empty, Full
import time
from pathlib import Path
from uuid import uuid4
from typing import Any, Callable, Mapping

from .model_trace import PublicTraceWriter, TraceIdentity


@dataclass(frozen=True)
class WorkTag:
    episode: int
    attempt: int
    spec_version: int
    sequence: int
    task_id: str = ""
    definition_digest: str = ""


class NonRetryableWorkError(RuntimeError):
    """The job's local configuration/input cannot be fixed by resubmitting it."""


@dataclass(frozen=True)
class WorkResult:
    tag: WorkTag
    value: Any = None
    error: str | None = None
    fatal: bool = False


@dataclass(frozen=True)
class WorkProgress:
    """Sanitized public worker activity, ordered within its tagged request."""

    tag: WorkTag
    order: int
    kind: str
    role: str | None = None
    request_id: str | None = None
    public: Any = None
    event_id: str | None = None


def _public_snapshot(value: Any, depth: int = 0) -> Any:
    """Make arbitrary handler activity safe and bounded before queueing it."""
    if depth >= 4:
        return "…"
    if isinstance(value, Mapping):
        rows = {}
        for index, (key, child) in enumerate(value.items()):
            if index >= 24:
                rows["…"] = "truncated"
                break
            name = str(key)[:128]
            lowered = name.lower()
            sensitive = (lowered in {"prompt", "system", "messages", "context", "media", "data",
                                     "image", "images", "credential", "credentials", "api_key", "token"}
                         or "credential" in lowered or "api_key" in lowered
                         or lowered.endswith("token") or lowered == "authorization")
            rows[name] = "[redacted]" if sensitive else _public_snapshot(child, depth + 1)
        return rows
    if isinstance(value, (list, tuple)):
        rows = [_public_snapshot(child, depth + 1) for child in value[:24]]
        return rows + (["…"] if len(value) > 24 else [])
    if isinstance(value, str):
        return value if len(value) <= 512 else value[:509] + "…"
    if value is None or type(value) in {bool, int, float}:
        return value
    return f"<{type(value).__name__}>"


def _run(factory: Callable, options: dict, requests, results, progress, stop,
         trace_output: str | None = None) -> None:
    active_tag: WorkTag | None = None
    progress_order = 0
    trace: PublicTraceWriter | None = None
    try:
        handler = factory(**options)
        set_cancel = getattr(handler, "set_cancel_event", None)
        if callable(set_cancel):
            set_cancel(stop)
        set_progress = getattr(handler, "set_progress_callback", None)
        if callable(set_progress):
            def publish(kind: str, *, role: str | None = None,
                        request_id: str | None = None, public: Any = None) -> None:
                nonlocal progress_order
                if active_tag is None:
                    return
                event_id = None
                if trace is not None:
                    event_id = trace.emit(str(kind), role=role, request_id=request_id,
                                          sequence=active_tag.sequence, public=public)
                event_id = event_id or f"worker-unarchived:{uuid4().hex}"
                event = WorkProgress(active_tag, progress_order, str(kind)[:64],
                                     None if role is None else str(role)[:128],
                                     None if request_id is None else str(request_id)[:256],
                                     _public_snapshot(public), event_id)
                progress_order += 1
                try:
                    progress.put_nowait(event)
                except (Full, OSError, ValueError):
                    pass

            set_progress(publish)
    except Exception as exc:
        results.put(WorkResult(WorkTag(-1, -1, -1, -1), error=f"{type(exc).__name__}: {exc}"))
        return
    try:
        while not stop.is_set():
            try:
                tag, payload, deadline = requests.get(timeout=.1)
            except Empty:
                continue
            active_tag = tag
            progress_order = 0
            trace = None
            if trace_output:
                trace_dir = Path(trace_output)
                archive_id = uuid4().hex
                trace = PublicTraceWriter(
                    trace_dir / f"worker-e{tag.episode}-a{tag.attempt}-s{tag.sequence}-{archive_id}.jsonl",
                    TraceIdentity(tag.task_id, tag.definition_digest, tag.episode, tag.attempt, tag.spec_version),
                    f"worker:{archive_id}",
                )
            if deadline is not None and time.monotonic() > deadline:
                result = WorkResult(tag, error="expired before worker execution")
            else:
                try:
                    value = handler(payload)
                    result = (WorkResult(tag, value=value)
                              if deadline is None or time.monotonic() <= deadline
                              else WorkResult(tag, error="expired during worker execution"))
                except Exception as exc:
                    result = WorkResult(tag, error=f"{type(exc).__name__}: {exc}",
                                        fatal=isinstance(exc, NonRetryableWorkError))
            if trace is not None:
                trace.emit("worker_result", sequence=tag.sequence,
                           public={"error": result.error, "fatal": result.fatal})
                trace.close(complete=not stop.is_set(), error=None if result.error is None else RuntimeError(result.error))
                trace = None
            while not stop.is_set():
                try:
                    results.put(result, timeout=.1)
                    break
                except Full:
                    continue
            active_tag = None
    finally:
        if trace is not None:
            trace.close(complete=False, error=RuntimeError("worker stopped before trace finalization"))
        close = getattr(handler, "close", None)
        if close is not None:
            close()


class ReplaceableWorker:
    """Retire a paused task's model process without waiting in the control loop.

    Only the owner thread calls the public methods. The background job owns
    the retired worker and does not touch the owner's current-worker slot.
    """
    def __init__(self, worker, factory):
        from concurrent.futures import ThreadPoolExecutor
        self._worker = worker
        self._factory = factory
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='g1-model-restart')
        self._replacement = None
        self._closed = False

    def restart(self):
        if self._closed:
            raise RuntimeError('model worker closed')
        worker = self._ready()
        if worker is None:
            return  # A replacement with no submitted work is already on its way.
        self._worker = None
        def replace():
            worker.close()
            return self._factory()
        self._replacement = self._executor.submit(replace)

    def _ready(self):
        if self._replacement is not None and self._replacement.done():
            self._worker = self._replacement.result()
            self._replacement = None
        return self._worker

    def poll(self, **context):
        worker = self._ready()
        return [] if worker is None else worker.poll(**context)

    def drain_progress(self, **context):
        worker = self._ready()
        drain = getattr(worker, 'drain_progress', None)
        return [] if drain is None else drain(**context)

    def submit(self, *args, **kwargs):
        worker = self._ready()
        return worker is not None and worker.submit(*args, **kwargs)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._executor.shutdown(wait=True)
        worker = self._ready()
        if worker is not None:
            worker.close()


class BackgroundWorker:
    """One spawned handler with parent-enforced request deadlines.

    A missed deadline retires the whole worker: a process cannot safely skip a
    handler that is already running and continue with queued work.  The expired
    request receives a tagged error on that poll; later use fails closed.
    """

    def __init__(self, factory: Callable, *, options: dict | None = None, capacity: int = 2,
                 trace_output: str | Path | None = None):
        if isinstance(capacity, bool) or not isinstance(capacity, int) or capacity < 1:
            raise ValueError("worker queue capacity must be positive")
        context = mp.get_context("spawn")
        self.capacity = capacity
        self.requests = context.Queue(maxsize=capacity)
        self.results = context.Queue(maxsize=capacity)
        # Progress is best-effort and intentionally independent of result delivery.
        self.progress_capacity = max(8, capacity * 8)
        self.progress = context.Queue(maxsize=self.progress_capacity)
        self.stop_event = context.Event()
        self.process = context.Process(target=_run, args=(factory, options or {}, self.requests,
                                                         self.results, self.progress, self.stop_event,
                                                         None if trace_output is None else str(trace_output)), daemon=True)
        self._inflight: dict[WorkTag, float | None] = {}
        self._failed: str | None = None
        self._closed = False
        self.process.start()

    @staticmethod
    def _validate_tag(tag: WorkTag) -> None:
        if (not isinstance(tag, WorkTag)
                or any(isinstance(value, bool) or not isinstance(value, int) or value < 0
                       for value in (tag.episode, tag.attempt, tag.spec_version, tag.sequence))
                or not isinstance(tag.task_id, str) or not isinstance(tag.definition_digest, str)):
            raise ValueError("work tag numeric fields must be non-negative integers and task identity strings")

    def submit(self, tag: WorkTag, payload: Any, *, timeout: float | None) -> bool:
        self._validate_tag(tag)
        if timeout is not None:
            if isinstance(timeout, bool) or not isinstance(timeout, (int, float)):
                raise ValueError("worker timeout must be finite and positive")
            timeout = float(timeout)
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("worker timeout must be finite and positive")
        if (self._closed or self._failed is not None or not self.process.is_alive()
                or tag in self._inflight or len(self._inflight) >= self.capacity):
            return False
        deadline = None if timeout is None else time.monotonic() + timeout
        try:
            self.requests.put_nowait((tag, payload, deadline))
        except Full:
            return False
        self._inflight[tag] = deadline
        return True

    def _retire(self, reason: str) -> None:
        self._failed = reason
        self.stop_event.set()
        if self.process.is_alive():
            # Never join from the control path.  close() performs bounded reap
            # and escalation after the handler has been stopped here.
            self.process.terminate()

    def poll(self, *, episode: int, attempt: int, spec_version: int, task_id: str = "",
             definition_digest: str = "") -> list[WorkResult]:
        if self._closed:
            raise RuntimeError("worker is closed")
        if self._failed is not None:
            raise RuntimeError(self._failed)

        now = time.monotonic()
        received: list[WorkResult] = []
        for _ in range(self.capacity):
            try:
                result = self.results.get_nowait()
            except Empty:
                break
            if result.tag.episode == -1:
                self._retire(f"worker initialization failed: {result.error}")
                raise RuntimeError(self._failed)
            if result.tag not in self._inflight:
                continue
            deadline = self._inflight.pop(result.tag)
            if deadline is not None and now > deadline:
                result = WorkResult(result.tag, error="expired before parent delivery")
            received.append(result)

        late_result = any(result.error == "expired before parent delivery" for result in received)
        expired = {tag for tag, deadline in self._inflight.items()
                   if deadline is not None and now > deadline}
        if late_result or expired:
            # The earliest expired item may be executing or waiting behind a
            # hung initialization/handler. Retire rather than permit any late
            # success or output from this process. All other queued work is
            # canceled explicitly so same-context callers can clear it too.
            self._retire("worker retired after request deadline")
            for tag in tuple(self._inflight):
                self._inflight.pop(tag)
                error = ("worker request deadline exceeded" if tag in expired
                         else "worker retired before request completion")
                received.append(WorkResult(tag, error=error))

        ready = [result for result in received
                 if (result.tag.episode, result.tag.attempt, result.tag.spec_version,
                     result.tag.task_id, result.tag.definition_digest)
                 == (episode, attempt, spec_version, task_id, definition_digest)]
        if not self.process.is_alive() and not self.stop_event.is_set():
            self._failed = f"worker exited with code {self.process.exitcode}"
            raise RuntimeError(self._failed)
        return ready

    def drain_progress(self, *, episode: int | None = None, attempt: int | None = None,
                       spec_version: int | None = None, task_id: str | None = None,
                       definition_digest: str | None = None) -> list[WorkProgress]:
        """Drain currently available public activity without waiting.

        Optional context fields filter stale activity. Progress is observational:
        missing or dropped events never change request/result behavior.
        """
        filters = (episode, attempt, spec_version, task_id, definition_digest)
        if any(value is not None and (isinstance(value, bool) or not isinstance(value, int) or value < 0)
               for value in filters[:3]):
            raise ValueError("numeric progress filters must be non-negative integers")
        if any(value is not None and not isinstance(value, str) for value in filters[3:]):
            raise ValueError("task progress filters must be strings")
        events: list[WorkProgress] = []
        # A concurrent producer may refill continuously. Never let visualization
        # monopolize a control tick: inspect at most one queue capacity per call.
        for _ in range(self.progress_capacity):
            try:
                event = self.progress.get_nowait()
            except Empty:
                break
            except (OSError, ValueError):
                break
            if not isinstance(event, WorkProgress):
                continue
            context = (event.tag.episode, event.tag.attempt, event.tag.spec_version,
                       event.tag.task_id, event.tag.definition_digest)
            if all(expected is None or actual == expected
                   for actual, expected in zip(context, filters)):
                events.append(event)
        return events

    @staticmethod
    def _close_queue(queue) -> None:
        # Queue feeder joins can deadlock when a terminated child left a pipe
        # half-written.  No data is useful after close, so discard that wait.
        try:
            queue.cancel_join_thread()
        except (AttributeError, OSError, ValueError):
            pass
        try:
            queue.close()
        except (OSError, ValueError):
            pass

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.stop_event.set()
        self.process.join(timeout=.5)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=.5)
        if self.process.is_alive():
            kill = getattr(self.process, "kill", None)
            if kill is not None:
                kill()
                self.process.join(timeout=.5)
        self._inflight.clear()
        self._close_queue(self.requests)
        self._close_queue(self.results)
        self._close_queue(self.progress)
