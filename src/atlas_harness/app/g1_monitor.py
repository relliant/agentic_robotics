"""Bounded, best-effort observation and request handoff for a G1 owner."""
from __future__ import annotations

import base64
from collections import deque
import copy
import io
import json
import queue
import threading
import time
import uuid


class G1Monitor:
    def __init__(self, owner_id=None, event_limit=128):
        self.owner_id = owner_id or uuid.uuid4().hex
        self._lock = threading.Lock()
        self._sections = {'phase': 'starting_body_control'}
        self._updated = {'phase': time.monotonic()}
        self._contended_drops = 0
        self._events = deque(maxlen=event_limit)
        self._dropped = 0
        self._requests = queue.Queue(maxsize=1)
        self._acks = {}
        self._stop = threading.Event()
        self._thread = None

    def publish(self, section, value):
        # JSON round-trip both validates and detaches mutable producer data.
        try:
            encoded = json.dumps(value, allow_nan=False)
            if len(encoded) > 4_000_000:
                return False
            detached = json.loads(encoded)
        except (TypeError, ValueError):
            return False
        # State transitions must not be dropped; this lock only protects O(1) swaps.
        if not self._lock.acquire(blocking=section in ('phase', 'task', 'error')):
            return False
        try:
            self._sections[section] = detached
            self._updated[section] = time.monotonic()
        finally:
            self._lock.release()
        return True

    def emit(self, event):
        try:
            encoded = json.dumps(event, allow_nan=False)
            if len(encoded) > 65536:
                if self._lock.acquire(blocking=False):
                    try:
                        self._dropped += 1
                    finally:
                        self._lock.release()
                return False
            detached = json.loads(encoded)
        except (TypeError, ValueError):
            return False
        if not self._lock.acquire(blocking=False):
            self._contended_drops += 1
            return False
        try:
            if len(self._events) == self._events.maxlen:
                self._dropped += 1
            self._events.append(detached)
            self._reduce_event(detached)
        finally:
            self._lock.release()
        return True

    def _reduce_event(self, event):
        kind = event.get('kind')
        public = event.get('public') if isinstance(event.get('public'), dict) else {}
        identity = {k: event[k] for k in ('role', 'request_id', 'sequence', 'order', 'tick',
                                            'episode', 'attempt', 'task_id') if k in event}
        if kind in ('request_start', 'request_result', 'request_error', 'request_cancelled',
                    'reasoning_summary', 'reasoning_summary_unavailable', 'tool_call', 'tool_result'):
            model = dict(self._sections.get('model', {}))
            if kind.startswith('request_'):
                model['request'] = {'state': kind, **identity, **public}
            elif kind == 'reasoning_summary':
                text = public.get('summary', '')
                old = model.get('summary', {})
                if public.get('update') in ('delta', 'append') and old.get('request_id') == identity.get('request_id'):
                    text = old.get('text', '') + text
                model['summary'] = {**identity, 'text': text[-32768:], 'summary_index': public.get('summary_index')}
            elif kind == 'reasoning_summary_unavailable':
                model['summary'] = {**identity, 'status': public.get('status', 'unavailable')}
            elif 'sam3' in str(public.get('name', '')).lower():
                model['sam3'] = {'state': kind, **identity, **public}
            self._sections['model'] = model
            self._updated['model'] = time.monotonic()
        elif kind in ('action_proposed', 'action_accepted', 'action_rejected', 'action_activated',
                      'action_completed', 'target_interpolation_completed', 'termination'):
            action = dict(self._sections.get('action', {}))
            name = {'action_proposed': 'proposal', 'action_accepted': 'acceptance',
                    'action_rejected': 'rejection', 'action_activated': 'activated',
                    'action_completed': 'completed', 'target_interpolation_completed': 'interpolation_completed',
                    'termination': 'termination'}[kind]
            action[name] = {**identity, **public}
            if kind == 'termination':
                action['model_finish'] = public.get('model_declared_finish')
            self._sections['action'] = action
            self._updated['action'] = time.monotonic()

    def update(self, section, fields):
        try:
            fields = json.loads(json.dumps(fields, allow_nan=False))
        except (TypeError, ValueError):
            return False
        with self._lock:
            self._sections[section] = {**self._sections.get(section, {}), **fields}
            self._updated[section] = time.monotonic()
        return True

    def snapshot(self):
        with self._lock:
            snapshot = {**self._sections, 'owner_id': self.owner_id,
                        'updated_monotonic_s': dict(self._updated), 'events': list(self._events),
                        'events_dropped': self._dropped + self._contended_drops,
                        'action_requests': dict(self._acks)}
        return copy.deepcopy(snapshot)

    def request(self, action, request_id):
        if action not in ('pause', 'resume') or not isinstance(request_id, str) or not request_id or len(request_id) > 128:
            raise ValueError('invalid G1 monitor request')
        with self._lock:
            previous = self._acks.get(request_id)
            if previous is not None:
                if previous['action'] != action:
                    raise ValueError('request ID already used for another action')
                return copy.deepcopy(previous)
            if self._sections.get('phase') != 'task':
                raise RuntimeError('pause and resume require an active task')
            if any(item['state'] in ('queued', 'applying') for item in self._acks.values()):
                raise RuntimeError('another monitor request is pending')
            task_state = self._sections.get('task', {}).get('state', 'running')
            if (action == 'pause' and task_state not in ('running', 'waiting_for_frame')) or (action == 'resume' and task_state != 'paused'):
                raise RuntimeError('operation is not available in the current task state')
            request = {'request_id': request_id, 'action': action, 'op': action, 'state': 'queued'}
            self._requests.put_nowait(dict(request))
            self._acks[request_id] = request
            while len(self._acks) > 128:
                self._acks.pop(next(iter(self._acks)))
            return dict(request)

    def take_request(self):
        try:
            return self._requests.get_nowait()
        except queue.Empty:
            return None

    def ack(self, request_id, state, **details):
        with self._lock:
            if request_id not in self._acks:
                return False
            try:
                detached = json.loads(json.dumps(details, allow_nan=False))
            except (TypeError, ValueError):
                return False
            self._acks[request_id] = {**self._acks[request_id], 'state': state, **detached}
            return True

    def start_polling(self, adapter, interval=0.1):
        if self._thread is not None:
            raise RuntimeError('monitor polling already started')
        def poll():
            last_frame = object()
            while not self._stop.is_set():
                try:
                    telemetry = adapter.telemetry_snapshot()
                    for key, value in telemetry.items():
                        self.publish(key, value)
                    body = telemetry.get('body', {})
                    if isinstance(body, dict) and body.get('transmitted') is not None:
                        self.update('action', {'last_write': body['transmitted']})
                    preview = adapter.camera_preview_snapshot()
                    if preview is not None:
                        rgb, metadata = preview
                        identity = (metadata.get('receipt_sequence'), metadata.get('received_monotonic_s'))
                        if identity != last_frame:
                            from PIL import Image
                            output = io.BytesIO()
                            Image.fromarray(rgb).save(output, format='JPEG', quality=75)
                            self.publish('preview', {'jpeg_base64': base64.b64encode(output.getvalue()).decode('ascii'),
                                                     'metadata': metadata})
                            last_frame = identity
                except Exception as exc:
                    self.publish('monitor_error', f'{type(exc).__name__}: {exc}')
                self._stop.wait(interval)
        self._thread = threading.Thread(target=poll, name='g1-monitor', daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
