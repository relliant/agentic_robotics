"""Private local coordination for the single G1 control owner.

The channel carries selectors and public results only; model work and hardware are
owned by the control process. The lock is held until its caller has disarmed.
"""
from __future__ import annotations

import fcntl
import json
import os
import queue
import select
import socket
import stat
import subprocess
import threading
import uuid
from pathlib import Path

_OPTIONS = frozenset({'vlm_config', 'model_worker_command', 'sam3_config',
                      'sam3_worker_command', 'model_trace_output'})
_MAX_MESSAGE = 1024 * 1024  # local control envelope, never model content


def _directory() -> Path:
    path = Path('/tmp') / f'atlas-g1-{os.getuid()}'
    try:
        path.mkdir(mode=0o700)
    except FileExistsError:
        pass
    info = path.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) != 0o700:
        raise RuntimeError(f'G1 control directory is not private: {path}')
    return path


def _send(conn: socket.socket, value: dict) -> None:
    conn.sendall(json.dumps(value, allow_nan=False, separators=(',', ':')).encode() + b'\n')


def _receive(conn: socket.socket, data=None, *, request_limit=None) -> dict:
    if data is None:
        data = bytearray()
    while b'\n' not in data:
        available = conn.recv(65536, socket.MSG_PEEK)
        if not available:
            raise RuntimeError('G1 control connection closed before a complete message')
        length = available.find(b'\n') + 1 if b'\n' in available else len(available)
        data.extend(conn.recv(length))
        if request_limit is not None and len(data) > request_limit:
            raise ValueError('G1 control message too large')
    line, rest = bytes(data).split(b'\n', 1)
    data.clear()
    data.extend(rest)
    value = json.loads(line)
    if not isinstance(value, dict):
        raise ValueError('G1 control message must be an object')
    return value


class Request:
    def __init__(self, request_id: str, options: dict, task_id: str, digest: str, selectors: dict):
        self.request_id = request_id
        self.options = options
        self.task_id, self.digest, self.selectors = task_id, digest, selectors
        self.cancel = threading.Event()
        self._done = threading.Event()
        self._delivered = threading.Event()
        self._lock = threading.Lock()
        self._response = None

    def complete(self, result=None, error=None):
        with self._lock:
            if self._done.is_set():
                return
            if error is not None:
                self._response = {'ok': False, 'error': str(error)}
            else:
                try:
                    json.dumps(result, allow_nan=False)
                except (TypeError, ValueError) as exc:
                    self._response = {'ok': False, 'error': f'invalid task result: {exc}'}
                else:
                    self._response = {'ok': True, 'result': result}
            self._done.set()


class OwnerChannel:
    def __init__(self, task_id=None, digest=None, shutdown_event=None, *, monitor=None):
        # Legacy callers use the identity-bearing signature to acquire the lock.
        self.shutdown_event = shutdown_event if shutdown_event is not None else task_id
        self.task_id, self.digest = (None, None) if shutdown_event is None else (task_id, digest)
        from .g1_monitor import G1Monitor
        self.monitor = monitor or G1Monitor()
        self.ready = True
        self._queue = queue.Queue()
        self._guard = threading.Lock()
        self._active = None
        self._seen = set()
        self._consumed = False
        self._stop = threading.Event()
        self._socket = None
        self._fd = None
        self._thread = None
        self._connections = set()
        self._child = None
        self._child_lifetime = None
        self._child_watch = None
        self.child_exit_code = None
        self.child_failed = threading.Event()

    def __enter__(self):
        directory = _directory()
        flags = os.O_RDWR | os.O_CREAT | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_CLOEXEC', 0)
        self._fd = os.open(directory / 'owner.lock', flags, 0o600)
        try:
            info = os.fstat(self._fd)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) != 0o600:
                raise RuntimeError('G1 control lock is not private')
            try:
                fcntl.flock(self._fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError('another G1 control owner is running') from exc
            self._path = directory / 'control.sock'
            return self
        except BaseException:
            os.close(self._fd)
            self._fd = None
            raise

    def start_low_level(self, argv, *, env=None, cwd=None, pass_fds=()):
        """Start the sole writer. Child must stop writing on lifetime-fd EOF.

        The child inherits the locked open file description, so even an abrupt
        owner death cannot let a second owner start before this process exits.
        The lifetime fd, lock fd and any transport fds must not be inherited by
        grandchildren. The caller retains ownership of its transport fds.
        """
        if self._fd is None or self._child is not None or self._stop.is_set():
            raise RuntimeError('G1 low-level child is not in a startable state')
        if self.shutdown_event.is_set():
            raise InterruptedError('G1 owner is shutting down')
        if not isinstance(argv, (list, tuple)) or not argv or any(not isinstance(x, str) or not x for x in argv):
            raise ValueError('G1 low-level child command must be a nonempty argument vector')
        pass_fds = tuple(pass_fds)
        if any(isinstance(fd, bool) or not isinstance(fd, int) or fd < 0 for fd in pass_fds):
            raise ValueError('G1 transport file descriptors must be nonnegative integers')
        read_fd, write_fd = os.pipe()
        child_env = os.environ.copy()
        if env is not None:
            child_env.update(env)
        child_env['ATLAS_G1_LIFETIME_FD'] = str(read_fd)
        child_env['ATLAS_G1_OWNER_LOCK_FD'] = str(self._fd)
        try:
            child = subprocess.Popen(argv, cwd=cwd, env=child_env,
                                     pass_fds=tuple(set((*pass_fds, read_fd, self._fd))), close_fds=True)
        except BaseException:
            os.close(write_fd)
            raise
        finally:
            os.close(read_fd)
        self._child, self._child_lifetime = child, write_fd

        def watch():
            self.child_exit_code = child.wait()
            if not self._stop.is_set() and not self.shutdown_event.is_set():
                self.child_failed.set()
                self.shutdown_event.set()

        self._child_watch = threading.Thread(target=watch, name='g1-low-level-watch', daemon=True)
        self._child_watch.start()
        return child

    def start(self):
        if self._fd is None or self._socket is not None:
            raise RuntimeError('G1 control channel is not in a startable state')
        # The exclusive lock proves that a previous socket is stale.
        try:
            info = self._path.lstat()
        except FileNotFoundError:
            pass
        else:
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.getuid():
                raise RuntimeError('refusing to remove an unexpected G1 control socket path')
            self._path.unlink()
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.bind(str(self._path))
            info = self._path.lstat()
            self._socket_identity = (info.st_dev, info.st_ino)
            os.chmod(self._path, 0o600)
            sock.listen()
            sock.settimeout(0.2)
        except BaseException:
            sock.close()
            raise
        self._socket = sock
        self._thread = threading.Thread(target=self._listen, daemon=True)
        self._thread.start()

    def _listen(self):
        while not self._stop.is_set():
            try:
                conn, _ = self._socket.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self._guard:
                if self._stop.is_set():
                    conn.close()
                    break
                self._connections.add(conn)
            threading.Thread(target=self._connection, args=(conn,), daemon=True).start()

    def _connection(self, conn):
        try:
            self._serve_connection(conn)
        finally:
            with self._guard:
                self._connections.discard(conn)

    def _serve_connection(self, conn):
        with conn:
            try:
                # Peers must be the same local user, even if directory permissions change.
                if hasattr(socket, 'SO_PEERCRED'):
                    import struct
                    _, uid, _ = struct.unpack('3i', conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    if uid != os.getuid():
                        raise ValueError('G1 control peer has a different user')
                msg = _receive(conn, request_limit=_MAX_MESSAGE)
                op = msg.get('op')
                if op in ('preflight', 'run'):
                    if not all(isinstance(msg.get(k), str) and msg[k] for k in ('task_id', 'digest')):
                        raise ValueError('invalid task identity')
                    if self.task_id is not None and (msg['task_id'], msg['digest']) != (self.task_id, self.digest):
                        raise ValueError('task identity does not match the G1 control owner')
                    with self._guard:
                        if not self.ready or self._consumed or self._active is not None or self.shutdown_event.is_set():
                            raise RuntimeError('G1 control owner is busy or shutting down')
                        if op == 'run':
                            request_id = msg.get('request_id')
                            options = msg.get('options')
                            if not isinstance(request_id, str) or not request_id or not isinstance(options, dict) or set(options) != _OPTIONS:
                                raise ValueError('invalid G1 task request')
                            if any(value is not None and not isinstance(value, str) for value in options.values()):
                                raise ValueError('G1 task options must be strings or null')
                            if request_id in self._seen:
                                raise ValueError('duplicate G1 task request ID')
                            self._seen.add(request_id)
                            selectors = msg.get('selectors', {})
                            keys = {'task_config', 'manifest', 'robot_config', 'execution_config',
                                    'reference_config', 'control_mode', 'reference'}
                            if self.task_id is None and (not isinstance(selectors, dict) or set(selectors) != keys
                                    or not isinstance(selectors['task_config'], str)
                                    or not selectors['task_config']
                                    or any(selectors[k] is not None and not isinstance(selectors[k], str)
                                           for k in ('manifest', 'robot_config', 'execution_config', 'reference_config'))
                                    or selectors['control_mode'] not in (None, 1, 2, 7)
                                    or not isinstance(selectors['reference'], list)
                                    or any(not isinstance(v, str) for v in selectors['reference'])):
                                raise ValueError('invalid G1 task selectors')
                            req = Request(request_id, options, msg['task_id'], msg['digest'], selectors)
                            self._active = req
                            self._queue.put(req)
                    if op == 'preflight':
                        _send(conn, {'ok': True})
                        return
                    connected = True
                    try:
                        try:
                            _send(conn, {'ok': True, 'accepted': True})
                        except OSError:
                            connected = False
                            req.cancel.set()
                        while not req._done.wait(0.2):
                            if connected and select.select([conn], [], [], 0)[0]:
                                # A run connection carries no further messages. EOF or
                                # unexpected input both cancel only this reservation.
                                connected = False
                                req.cancel.set()
                            if self._stop.is_set():
                                req.cancel.set()
                                raise RuntimeError('G1 control owner closed before task completion')
                        if connected:
                            _send(conn, req._response)
                    finally:
                        with self._guard:
                            if self._active is req:
                                self._active = None
                                if req._response is not None and req._response['ok']:
                                    self._consumed = True
                        req._delivered.set()
                elif op == 'status':
                    _send(conn, {'ok': True, 'owner_id': self.monitor.owner_id,
                                 'snapshot': self.monitor.snapshot()})
                elif op in ('pause', 'resume'):
                    if msg.get('owner_id') != self.monitor.owner_id:
                        raise ValueError('G1 control owner has changed')
                    result = self.monitor.request(op, msg.get('request_id'))
                    _send(conn, {'ok': True, 'owner_id': self.monitor.owner_id, 'request': result})
                elif op == 'cancel':
                    with self._guard:
                        if self._active is None or msg.get('request_id') != self._active.request_id:
                            raise ValueError('no matching active G1 task request')
                        self._active.cancel.set()
                    _send(conn, {'ok': True})
                elif op == 'shutdown':
                    self.shutdown_event.set()
                    with self._guard:
                        if self._active is not None:
                            self._active.cancel.set()
                    _send(conn, {'ok': True})
                else:
                    raise ValueError('unknown G1 control operation')
            except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
                try:
                    _send(conn, {'ok': False, 'error': str(exc)})
                except OSError:
                    pass

    def get_request(self, timeout=None):
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def wait_idle(self, timeout=None):
        with self._guard:
            active = self._active
        return True if active is None else active._delivered.wait(timeout)

    def stop_low_level(self):
        """Revoke the child lifetime and wait for it before returning."""
        if self._child_lifetime is not None:
            os.close(self._child_lifetime)
            self._child_lifetime = None
        if self._child is not None:
            try:
                self._child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._child.terminate()
                try:
                    self._child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self._child.kill()
                    self._child.wait()
            if self._child_watch is not None:
                self._child_watch.join()

    def __exit__(self, exc_type, exc, tb):
        self._stop.set()
        with self._guard:
            if self._active is not None:
                self._active.cancel.set()
        if self._socket is not None:
            self._socket.close()
            if self._thread is not None:
                self._thread.join()
            # Interrupt blocked reads and writes only during final teardown. The
            # handler owns close(); shutdown is safe against its concurrent exit.
            with self._guard:
                connections = tuple(self._connections)
            for conn in connections:
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
            try:
                info = self._path.lstat()
                if (stat.S_ISSOCK(info.st_mode) and info.st_uid == os.getuid()
                        and (info.st_dev, info.st_ino) == self._socket_identity):
                    self._path.unlink()
            except FileNotFoundError:
                pass
        # Keep the lock until the low-level writer has actually exited.
        self.stop_low_level()
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None


def _connect(timeout=None):
    conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    if timeout is not None:
        conn.settimeout(timeout)
    try:
        conn.connect(str(_directory() / 'control.sock'))
    except BaseException:
        conn.close()
        raise
    return conn


def _exchange(message, *, timeout=None):
    with _connect(timeout) as conn:
        _send(conn, message)
        response = _receive(conn)
    if response.get('ok') is not True:
        raise RuntimeError(response.get('error', 'invalid G1 control response'))
    return response


def run_task(task_id, digest, options, selectors=None):
    identity = {'task_id': task_id, 'digest': digest}
    _exchange({'op': 'preflight', **identity})
    request_id = uuid.uuid4().hex
    with _connect() as conn:
        _send(conn, {'op': 'run', **identity, 'request_id': request_id, 'options': options,
                     'selectors': selectors or {}})
        interrupted = False
        buffer = bytearray()
        try:
            accepted = _receive(conn, buffer)
        except KeyboardInterrupt:
            interrupted = True
            accepted = _receive(conn, buffer)
        if accepted.get('ok') is not True or accepted.get('accepted') is not True:
            raise RuntimeError(accepted.get('error', 'G1 task was not accepted'))
        if interrupted:
            try:
                _exchange({'op': 'cancel', 'request_id': request_id})
            except RuntimeError:
                pass  # It may already have completed; read its final reply.
        try:
            response = _receive(conn, buffer)
        except KeyboardInterrupt:
            try:
                _exchange({'op': 'cancel', 'request_id': request_id})
            except RuntimeError:
                pass
            response = _receive(conn, buffer)
    if response.get('ok') is not True:
        raise RuntimeError(response.get('error', 'invalid G1 control response'))
    return response.get('result')


def status_owner():
    return _exchange({'op': 'status'}, timeout=1.0)


def request_owner_action(action, owner_id, request_id):
    if action not in ('pause', 'resume'):
        raise ValueError('unknown G1 monitor action')
    return _exchange({'op': action, 'owner_id': owner_id, 'request_id': request_id}, timeout=1.0)


def shutdown_owner():
    _exchange({'op': 'shutdown'})
