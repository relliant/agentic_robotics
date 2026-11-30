"""Private stdio ModelClient relay. Authenticate the transport outside this module."""
from __future__ import annotations

from dataclasses import asdict
import json
import os
import queue
import select
import subprocess
import sys
import threading
from typing import Any

from atlas_harness.core.vlm_agent import ModelResponse, ToolCall

_PUBLIC_EVENTS = {'reasoning_summary': {'summary', 'summary_index', 'item_id', 'update'},
                  'reasoning_summary_unavailable': {'status'}}


def _encode_messages(messages):
    result = []
    for original in messages:
        row = dict(original)
        if 'tool_calls' in row:
            row['tool_calls'] = [asdict(call) if isinstance(call, ToolCall) else call for call in row['tool_calls']]
        result.append(row)
    return result


class RemoteModelClient:
    """Single-request-at-a-time subprocess relay; cancellation closes the channel."""
    def __init__(self, command):
        if (not isinstance(command, (tuple, list)) or not command or
                any(not isinstance(x, str) or not x or '\x00' in x for x in command)):
            raise ValueError('remote model command must be a nonempty argument vector')
        self.command = tuple(command)
        self.process = None
        self.buffer = bytearray()
        self.sequence = 0
        self.closed = False

    def _start(self):
        if self.closed:
            raise RuntimeError('remote model client is closed')
        if self.process is None:
            self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=None, bufsize=0)
            os.set_blocking(self.process.stdin.fileno(), False)
        if self.process.poll() is not None:
            raise RuntimeError('remote model relay exited')
        return self.process

    def _io(self, fd, *, data=None, cancel=None):
        offset = 0
        while True:
            if self.closed or (cancel is not None and cancel.is_set()):
                self.close()
                raise RuntimeError('remote model request cancelled')
            if data is None:
                if b'\n' in self.buffer:
                    line, _, remaining = self.buffer.partition(b'\n')
                    self.buffer = bytearray(remaining)
                    return json.loads(line)
                readable, _, _ = select.select([fd], [], [], .05)
                if readable:
                    chunk = os.read(fd, 65536)
                    if not chunk:
                        raise RuntimeError('remote model relay closed')
                    self.buffer.extend(chunk)
            else:
                if offset == len(data):
                    return
                _, writable, _ = select.select([], [fd], [], .05)
                if writable:
                    try:
                        offset += os.write(fd, data[offset:offset + 65536])
                    except BlockingIOError:
                        continue

    def complete(self, messages, tools, *, cancel=None, public_event=None):
        process = self._start()
        self.sequence += 1
        request = {'id': self.sequence, 'messages': _encode_messages(messages), 'tools': list(tools)}
        try:
            data = (json.dumps(request, allow_nan=False, separators=(',', ':')) + '\n').encode()
            self._io(process.stdin.fileno(), data=data, cancel=cancel)
            while True:
                value = self._io(process.stdout.fileno(), cancel=cancel)
                if not isinstance(value, dict) or value.get('id') != self.sequence:
                    raise ValueError('remote model response identity mismatch')
                if value.get('type') == 'event' and set(value) == {'id', 'type', 'kind', 'public'}:
                    if (value['kind'] not in _PUBLIC_EVENTS or not isinstance(value['public'], dict)
                            or set(value['public']) != _PUBLIC_EVENTS[value['kind']]):
                        raise ValueError('invalid remote public event')
                    if public_event is not None:
                        public_event(value['kind'], value['public'])
                    continue
                if value.get('type') != 'result' or set(value) != {'id', 'type', 'result', 'error'}:
                    raise ValueError('invalid remote model response')
                if value['error'] is not None:
                    raise RuntimeError('remote model request failed: ' + str(value['error']))
                result = value['result']
                if not isinstance(result, dict) or set(result) != {'content', 'tool_calls', 'finish_reason', 'request_id', 'usage', 'provider_state'}:
                    raise ValueError('invalid remote model result')
                calls = tuple(ToolCall(**call) for call in result['tool_calls'])
                return ModelResponse(result['content'], calls, result['finish_reason'], result['request_id'],
                                     result['usage'], result['provider_state'])
        except Exception:
            self.close()
            raise

    def close(self):
        self.closed = True
        process, self.process = self.process, None
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        for stream in (process.stdin, process.stdout):
            if stream:
                stream.close()


def create_remote_model_client(*, command):
    return RemoteModelClient(command)


def serve(client, *, stdin, stdout, exit_on_disconnect=False):
    """Serve one private connection; keep native continuation objects on this host."""
    inbox = queue.Queue()
    def read_requests():
        try:
            for line in stdin:
                inbox.put(line)
        finally:
            if exit_on_disconnect:
                os._exit(0)
            inbox.put(None)
    threading.Thread(target=read_requests, daemon=True).start()
    states = {}
    next_state = 0
    def write(value):
        stdout.write(json.dumps(value, allow_nan=False, separators=(',', ':')) + '\n')
        stdout.flush()
    def public_event(request_id, kind, public):
        if kind not in _PUBLIC_EVENTS or not isinstance(public, dict) or set(public) != _PUBLIC_EVENTS[kind]:
            return
        write({'id': request_id, 'type': 'event', 'kind': kind, 'public': public})
    try:
        while True:
            line = inbox.get()
            if line is None:
                break
            request_id = None
            try:
                request = json.loads(line)
                if not isinstance(request, dict) or set(request) != {'id', 'messages', 'tools'} or type(request['id']) is not int:
                    raise ValueError('invalid model relay request')
                request_id = request['id']
                messages = request['messages']
                active = set()
                for row in messages:
                    if 'provider_state' in row and row['provider_state'] is not None:
                        state_id = row['provider_state']
                        if type(state_id) is not int or state_id not in states:
                            raise ValueError('unknown continuation handle')
                        active.add(state_id)
                        row['provider_state'] = states[state_id]
                states = {key: val for key, val in states.items() if key in active}
                response = client.complete(messages, request['tools'], public_event=lambda kind, public:
                                           public_event(request_id, kind, public))
                if not isinstance(response, ModelResponse):
                    raise TypeError('invalid model response')
                state_id = None
                if response.provider_state is not None:
                    next_state += 1
                    state_id = next_state
                    states[state_id] = response.provider_state
                result = {'content': response.content, 'tool_calls': [asdict(call) for call in response.tool_calls],
                          'finish_reason': response.finish_reason, 'request_id': response.request_id,
                          'usage': response.usage, 'provider_state': state_id}
                write({'id': request_id, 'type': 'result', 'result': result, 'error': None})
            except Exception as exc:
                write({'id': request_id, 'type': 'result', 'result': None, 'error': type(exc).__name__})
    finally:
        close = getattr(client, 'close', None)
        if callable(close):
            close()


def main():
    # Reserve stdout for protocol even when native libraries print to fd 1.
    protocol = os.fdopen(os.dup(sys.stdout.fileno()), 'w', buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    from atlas_harness.app.vlm_provider import create_model_client
    serve(create_model_client(), stdin=sys.stdin, stdout=protocol, exit_on_disconnect=True)


if __name__ == '__main__':
    main()
