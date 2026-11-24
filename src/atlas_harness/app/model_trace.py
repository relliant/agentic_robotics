"""Append-only public model-event archival with explicit incompleteness state.

Workers may use this writer directly; its records intentionally contain no
request bodies, media payloads, credentials, or adapter-private continuations.
"""
from __future__ import annotations

import json
import queue
import threading
import time
from uuid import uuid4
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Mapping


class AsyncPublicTraceWriter:
    """Bounded nonblocking parent-side trace writer for the physics/control path."""
    def __init__(self, output: Path, identity: TraceIdentity, producer: str, *, capacity: int = 256):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("trace capacity must be a positive integer")
        unique = uuid4().hex
        destination = Path(output)
        if destination.suffix:
            destination = destination.with_name(f"{destination.stem}-{unique}{destination.suffix}")
        else:
            destination = destination / f"{producer}-{unique}.jsonl"
        self._writer = PublicTraceWriter(destination, identity, producer)
        self._queue: queue.Queue[tuple[str, dict[str, Any]]] = queue.Queue(maxsize=capacity)
        self._closed = False
        self._dropped = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._drain, name="atlas-public-trace", daemon=True)
        self._thread.start()

    @property
    def output(self) -> Path:
        return self._writer.output

    def emit(self, kind: str, *, identity: TraceIdentity | None = None, **fields: Any) -> bool:
        if self._closed:
            return False
        # Capture the producer's time at the control/physics boundary, not after
        # an asynchronous disk queue delay.
        fields.setdefault("wall_time_s", time.time())
        fields.setdefault("monotonic_s", time.monotonic())
        try:
            self._queue.put_nowait((kind, {"identity": identity, **fields}))
            return True
        except queue.Full:
            self._dropped += 1
            return False

    def _drain(self) -> None:
        while not self._stop.is_set() or not self._queue.empty():
            try:
                kind, fields = self._queue.get(timeout=.05)
            except queue.Empty:
                continue
            self._writer.emit(kind, **fields)

    def close(self, *, complete: bool = True) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self._thread.join(timeout=.5)
        if self._thread.is_alive():
            complete = False
        if self._dropped:
            self._writer._complete = False
            self._writer._dropped += self._dropped
            self._writer._errors.append("queue_overflow")
        self._writer.close(complete=complete and not self._thread.is_alive())


@dataclass(frozen=True)
class TraceIdentity:
    task_id: str
    definition_digest: str
    episode: str | int | None = None
    attempt: str | int | None = None
    spec_version: int | None = None


@dataclass
class PublicTraceWriter:
    """A best-effort flat JSONL producer with a companion status file."""
    output: Path
    identity: TraceIdentity
    producer: str
    _order: int = field(default=0, init=False)
    _complete: bool = field(default=True, init=False)
    _errors: list[str] = field(default_factory=list, init=False)
    _dropped: int = field(default=0, init=False)

    def __post_init__(self) -> None:
        self.output = Path(self.output)
        try:
            self.output.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            # Archival is observational; directory failures never veto control.
            self._complete = False
            self._errors.append(type(exc).__name__)

    def emit(self, kind: str, *, identity: TraceIdentity | None = None, public: Any = None,
             request_id: str | None = None, provider_request_id: str | None = None,
             sequence: int | None = None, sim_tick: int | None = None, role: str | None = None,
             wall_time_s: float | None = None, monotonic_s: float | None = None) -> str | None:
        if type(sim_tick) not in {int, type(None)} or (sim_tick is not None and sim_tick < 0):
            raise ValueError("sim_tick must be a nonnegative integer or null")
        self._order += 1
        trace_identity = self.identity if identity is None else identity
        event_id = f"{self.producer}:{self._order}"
        if wall_time_s is None:
            wall_time_s = time.time()
        if monotonic_s is None:
            monotonic_s = time.monotonic()
        if not isinstance(wall_time_s, (int, float)) or not isinstance(monotonic_s, (int, float)):
            self._complete = False
            self._errors.append("invalid_timestamp")
            self._dropped += 1
            return None
        record = {
            "schema_version": 1,
            "event_id": event_id,
            "producer": self.producer,
            "order": self._order,
            "kind": str(kind),
            "role": role,
            "request_id": request_id,
            "provider_request_id": provider_request_id,
            **asdict(trace_identity),
            "sequence": sequence,
            "wall_time_s": wall_time_s,
            "monotonic_s": monotonic_s,
            "sim_tick": sim_tick,
            "public": self._sanitize(public),
        }
        try:
            with self.output.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
            return event_id
        except (OSError, TypeError, ValueError) as exc:
            self._complete = False
            self._errors.append(type(exc).__name__)
            self._dropped += 1
            return None

    def close(self, *, complete: bool = True, error: BaseException | None = None) -> None:
        if error is not None:
            self._errors.append(type(error).__name__)
        self._complete = self._complete and complete
        status = {"complete": self._complete, "errors": self._errors, "dropped": self._dropped}
        try:
            self.output.with_suffix(self.output.suffix + ".status.json").write_text(
                json.dumps(status, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        except OSError:
            pass

    @staticmethod
    def _sanitize(value: Any) -> Any:
        secret = {"authorization", "api_key", "credential", "credentials", "token", "data", "media", "image", "images",
                  "raw_reasoning", "reasoning", "provider_state", "continuation", "continuation_state"}
        if isinstance(value, Mapping):
            try:
                return {str(key): ("[redacted]" if str(key).lower() in secret else PublicTraceWriter._sanitize(child))
                        for key, child in value.items()}
            except Exception:
                return "<unserializable mapping>"
        if isinstance(value, (list, tuple)):
            try:
                return [PublicTraceWriter._sanitize(child) for child in value]
            except Exception:
                return "<unserializable sequence>"
        if value is None or type(value) in {str, bool, int, float}:
            return value
        return str(value)
