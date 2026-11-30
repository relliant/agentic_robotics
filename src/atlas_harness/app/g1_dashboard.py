"""Loopback-only G1 dashboard. The control owner outlives browser connections."""
from __future__ import annotations

import fcntl
import json
import os
import secrets
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from importlib.resources import files

from . import g1_control_channel as channel


class Dashboard:
    def __init__(self, project_root: Path, *, spawn=None):
        self.project_root = Path(project_root).resolve()
        self.token = secrets.token_urlsafe(32)
        self.spawn = spawn or subprocess.Popen
        self.child = None
        self._lock = threading.Lock()
        self._launch_error = None
        self._last_snapshot = {}

    def status(self):
        try:
            result = channel.status_owner()
            snapshot = result.get('snapshot') or {}
            with self._lock:
                self._last_snapshot = snapshot
            return {'connected': True, 'owner_id': result['owner_id'],
                    'snapshot': snapshot, 'server_time': time.time(),
                    'server_monotonic_s': time.monotonic()}
        except (OSError, RuntimeError, KeyError, AttributeError) as exc:
            with self._lock:
                running = self.child is not None and self.child.poll() is None
                error = self._launch_error
                snapshot = self._last_snapshot
            return {'connected': False, 'starting': running, 'owner_id': None,
                    'snapshot': snapshot, 'server_time': time.time(), 'server_monotonic_s': time.monotonic(),
                    'message': error or ('等待控制进程连接' if running else '尚未连接身体控制')}

    def start(self):
        with self._lock:
            if self.child is not None and self.child.poll() is None:
                return {'ok': True, 'message': '启动请求已提交'}
            # The same-user private lock serializes starts from dashboard servers.
            directory = channel._directory()
            flags = os.O_CREAT | os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_CLOEXEC', 0)
            fd = os.open(directory / 'dashboard-launch.lock', flags, 0o600)
            try:
                import stat
                info = os.fstat(fd)
                if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) != 0o600:
                    raise RuntimeError('启动锁权限无效')
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    return {'ok': True, 'message': '已有启动请求进行中'}
                try:
                    channel.status_owner()
                except (OSError, RuntimeError, AttributeError):
                    pass
                else:
                    return {'ok': False, 'message': '已有身体控制进程，请刷新状态'}
                # A live or unresponsive external owner still holds this lock;
                # lack of a status reply must never be treated as proof of absence.
                owner_fd = os.open(directory / 'owner.lock', flags, 0o600)
                try:
                    owner_info = os.fstat(owner_fd)
                    if (not stat.S_ISREG(owner_info.st_mode) or owner_info.st_uid != os.getuid()
                            or stat.S_IMODE(owner_info.st_mode) != 0o600):
                        raise RuntimeError('控制进程锁权限无效')
                    try:
                        fcntl.flock(owner_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        return {'ok': False, 'message': '已有控制进程，状态暂不可用'}
                finally:
                    os.close(owner_fd)
                executable = self.project_root / '.venv' / 'bin' / 'atlas'
                self.child = self.spawn([str(executable), 'control', 'start'], cwd=str(self.project_root),
                                        stdin=subprocess.DEVNULL, start_new_session=True, pass_fds=(fd,))
                self._launch_error = None
                child = self.child
                # Keep the launch lock for the life of this child. Browser disconnects
                # and dashboard shutdown do not signal it.
                thread = threading.Thread(target=self._reap, args=(child, fd), daemon=True)
                thread.start()
                fd = None
                return {'ok': True, 'message': '启动请求已提交，等待控制进程回执'}
            finally:
                if fd is not None:
                    os.close(fd)

    def _reap(self, child, fd):
        try:
            code = child.wait()
            with self._lock:
                self._launch_error = f'控制进程已退出（{code}）'
        finally:
            os.close(fd)

    def action(self, action, owner_id, request_id):
        if action == 'start':
            if owner_id is not None:
                return {'ok': False, 'message': '页面状态已过期，请刷新'}
            try:
                return self.start()
            except (OSError, RuntimeError) as exc:
                return {'ok': False, 'message': str(exc)}
        if action not in ('pause', 'resume') or not isinstance(owner_id, str) or not owner_id:
            return {'ok': False, 'message': '无效的控制请求'}
        if not isinstance(request_id, str) or not request_id or len(request_id) > 128:
            return {'ok': False, 'message': '无效的请求标识'}
        try:
            result = channel.request_owner_action(action, owner_id, request_id)
            return {'ok': True, 'result': result, 'message': '请求已提交，等待控制进程回执'}
        except (OSError, RuntimeError, ValueError, AttributeError) as exc:
            return {'ok': False, 'message': str(exc)}


def make_server(port, project_root, *, dashboard=None):
    dashboard = dashboard or Dashboard(project_root)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def valid_host(self):
            host = self.headers.get('Host', '')
            return host in (f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}')

        def reply(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self.valid_host():
                return self.reply(403, b'Forbidden', 'text/plain')
            resources = files('atlas_harness.app').joinpath('g1_dashboard_assets')
            if self.path == '/':
                page = resources.joinpath('index.html').read_text(encoding='utf-8')
                return self.reply(200, page.replace('__TOKEN__', dashboard.token).encode(), 'text/html; charset=utf-8')
            if self.path in ('/dashboard.js', '/dashboard.css'):
                content_type = 'text/javascript' if self.path.endswith('.js') else 'text/css'
                return self.reply(200, resources.joinpath(self.path[1:]).read_bytes(), content_type + '; charset=utf-8')
            if self.path == '/api/status':
                return self.reply(200, json.dumps(dashboard.status(), allow_nan=False).encode(), 'application/json')
            self.reply(404, b'Not found', 'text/plain')

        def do_POST(self):
            origin = self.headers.get('Origin', '')
            if (not self.valid_host() or origin != 'http://' + self.headers.get('Host', '')
                    or not secrets.compare_digest(self.headers.get('X-Atlas-Token', ''), dashboard.token)
                    or self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json'):
                return self.reply(403, b'Forbidden', 'text/plain')
            try:
                length = int(self.headers.get('Content-Length', '-1'))
                if length < 0 or length > 4096 or self.path != '/api/action':
                    raise ValueError('invalid request')
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict) or set(data) != {'action', 'owner_id', 'request_id'}:
                    raise ValueError('invalid request')
                result = dashboard.action(data['action'], data['owner_id'], data['request_id'])
                return self.reply(200 if result['ok'] else 409, json.dumps(result).encode(), 'application/json')
            except (ValueError, TypeError, json.JSONDecodeError):
                return self.reply(400, b'Invalid request', 'text/plain')

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    return server


def run_dashboard(*, port=8765, project_root):
    server = make_server(port, project_root)
    print(f'G1 控制台：http://127.0.0.1:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
