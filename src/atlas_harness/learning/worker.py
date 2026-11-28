"""Bounded background training worker for the fast learner."""

from __future__ import annotations

from queue import Empty, Full, Queue
import threading
import time

from .learner import FastLearner, LearnerSnapshot, TrainMetrics
from .replay import Transition


class FastTrainingWorker:
    """Non-blocking producer API with copied attempt-boundary snapshots."""

    def __init__(self, learner: FastLearner, *, queue_capacity: int = 2048,
                 train_every: int = 32, online_updates: bool = True) -> None:
        if queue_capacity <= 0 or train_every <= 0:
            raise ValueError("queue_capacity and train_every must be positive")
        self.learner = learner
        self.train_every = train_every
        self.online_updates = online_updates
        self._queue: Queue[Transition] = Queue(maxsize=queue_capacity)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._state_lock = threading.Lock()
        self._snapshot = learner.snapshot()
        self._metrics = TrainMetrics(0.0, 0.0, 0, 0, 0, self._snapshot.version)
        self._error: BaseException | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        if self._thread is not None or self._error is not None:
            raise RuntimeError("fast training workers cannot be restarted")
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="atlas-fast-learner", daemon=True)
        self._thread.start()

    def stop(self, *, drain: bool = True, timeout: float | None = 5.0) -> None:
        if self._thread is None:
            raise RuntimeError("fast training worker was not started")
        # Stop new submissions even if draining later times out or raises.
        # The worker loop still consumes queued samples before exiting.
        self._stop.set()
        deadline = None if timeout is None else time.monotonic() + timeout
        if drain:
            while self._queue.unfinished_tasks:
                self._raise_if_failed()
                if deadline is not None and time.monotonic() >= deadline:
                    raise TimeoutError("timed out draining fast training queue")
                time.sleep(0.005)
        remaining = None if deadline is None else max(0.0, deadline - time.monotonic())
        self._thread.join(remaining)
        if self._thread.is_alive():
            raise TimeoutError("fast training worker did not stop")
        self._raise_if_failed()

    def submit(self, transition: Transition) -> bool:
        """Return false on backpressure; never wait on the control thread."""
        self._raise_if_failed()
        if self._thread is None or not self._thread.is_alive() or self._stop.is_set():
            raise RuntimeError("fast training worker is not running")
        try:
            self._queue.put_nowait(transition)
            return True
        except Full:
            return False

    def snapshot(self) -> LearnerSnapshot:
        self._raise_if_failed()
        with self._state_lock:
            return self._snapshot

    def metrics(self) -> TrainMetrics:
        self._raise_if_failed()
        with self._state_lock:
            return self._metrics

    def _raise_if_failed(self) -> None:
        with self._state_lock:
            error = self._error
        if error is not None:
            raise RuntimeError("fast training worker failed") from error

    def _publish(self, metrics: TrainMetrics) -> None:
        snapshot = self.learner.snapshot()
        with self._state_lock:
            self._metrics, self._snapshot = metrics, snapshot

    def _run(self) -> None:
        pending = 0
        try:
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    transition = self._queue.get(timeout=0.05)
                except Empty:
                    continue
                try:
                    # task_done means this exact transition was accepted by replay;
                    # errors propagate and the failed item remains unfinished.
                    self.learner.add_transition(transition)
                except BaseException:
                    raise
                else:
                    if self.online_updates:
                        pending += 1
                    else:
                        with self._state_lock:
                            self._metrics = TrainMetrics(
                                0.0, 0.0, self._snapshot.model_updates, self._snapshot.actor_updates,
                                len(self.learner.replay), self._snapshot.version,
                            )
                    self._queue.task_done()
                if pending >= self.train_every:
                    self._publish(self.learner.train())
                    pending = 0
            if pending:
                self._publish(self.learner.train())
        except BaseException as exc:
            with self._state_lock:
                self._error = exc
            self._stop.set()
