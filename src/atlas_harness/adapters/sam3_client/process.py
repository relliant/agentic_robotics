"""Lazy local stdio client for a SAM3 service in the root project environment."""
from __future__ import annotations

import json
import os
from pathlib import Path
import select
import re
import shlex
import subprocess
import threading
from typing import Any, Sequence

from atlas_harness.core.grounding import RgbdFrame, Segmentation
from .protocol import decode_segmentation, encode_frame, encode_rgb


class Sam3ProcessSegmenter:
    """One synchronous in-flight request; closing never waits for that request lock."""

    def __init__(self, checkpoint: str | Path, *, device: str = "cuda", confidence: float = .5,
                 python: str | Path | None = None, project_root: str | Path | None = None,
                 service_module: str = "services.sam3.service", ssh_host: str | None = None,
                 command_argv: Sequence[str] | None = None):
        # This is a trusted, complete connector command, never a shell string or
        # model/config-provided argument list. It speaks the service stdio protocol.
        if command_argv is not None:
            if (isinstance(command_argv, (str, bytes)) or not isinstance(command_argv, (list, tuple))
                    or not command_argv or any(not isinstance(arg, str) or not arg or "\0" in arg
                                               for arg in command_argv)):
                raise ValueError("SAM3 command_argv must be a nonempty list or tuple of nonempty strings")
            if ssh_host is not None:
                raise ValueError("SAM3 command_argv and ssh_host are mutually exclusive")
        self._command_argv = tuple(command_argv) if command_argv is not None else None
        self.ssh_host = ssh_host
        remote = ssh_host is not None or self._command_argv is not None
        if ssh_host is not None and (not isinstance(ssh_host, str) or
                not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.@-]*", ssh_host)):
            raise ValueError("expected a configured SAM3 SSH destination")
        self.checkpoint = Path(checkpoint) if remote else Path(checkpoint).resolve(strict=True)
        root = Path(project_root or Path(__file__).resolve().parents[4])
        self.root = root if ssh_host else root.resolve()
        if remote and not (self.root.is_absolute() and self.checkpoint.is_absolute()):
            raise ValueError("remote SAM3 project and checkpoint paths must be absolute")
        self.python = Path(python or self.root / ".venv/bin/python")
        if not self.python.is_absolute():
            self.python = (self.root / self.python).absolute()
        if not remote and not self.python.is_file():
            raise FileNotFoundError(f"SAM3 service interpreter not found: {self.python}")
        if not isinstance(service_module, str) or not service_module:
            raise ValueError("SAM3 service module must be nonempty")
        self.device, self.confidence, self._service_module = device, confidence, service_module
        self._process: subprocess.Popen[bytes] | None = None
        self._closed = False
        self._sequence = 0
        self._call_lock = threading.Lock()
        self._state_lock = threading.Lock()

    @staticmethod
    def _reap_streams(process: subprocess.Popen[bytes]) -> None:
        for stream in (process.stdin, process.stdout):
            if stream is not None:
                try:
                    stream.close()
                except BrokenPipeError:
                    pass

    def _start(self) -> subprocess.Popen[bytes]:
        with self._state_lock:
            if self._closed:
                raise RuntimeError("SAM3 process client is closed")
            if self._process is not None:
                if self._process.poll() is None:
                    return self._process
                exited, self._process = self._process, None
                self._reap_streams(exited)
                self._closed = True
                raise RuntimeError(f"SAM3 service exited unexpectedly (exit={exited.returncode})")
            env = {key: value for key, value in os.environ.items() if key not in {"PYTHONPATH", "PYTHONHOME"}}
            env["PYTHONNOUSERSITE"] = "1"
            args = [str(self.python), "-u", "-m", self._service_module, "--checkpoint", str(self.checkpoint),
                    "--device", self.device, "--confidence", str(self.confidence), "--parent-pid"]
            if self._command_argv is not None:
                # The connector owns its remote service lifecycle; in particular,
                # a socket-activated service must use its own actual parent PID.
                args = list(self._command_argv)
            elif self.ssh_host:
                # exec preserves the remote shell's parent for the Linux parent-death check.
                command = f'cd {shlex.quote(str(self.root))} && exec {shlex.join(args)} "$PPID"'
                args = ["ssh", "-T", "-oBatchMode=yes", "-oStrictHostKeyChecking=yes", "--", self.ssh_host, command]
            else:
                args.append(str(os.getpid()))
            self._process = subprocess.Popen(
                args, cwd=None if self.ssh_host else self.root,
                env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None, bufsize=0,
            )
            os.set_blocking(self._process.stdin.fileno(), False)
            return self._process

    def _write(self, process: subprocess.Popen[bytes], data: bytes) -> None:
        assert process.stdin is not None
        sent = 0
        while sent < len(data):
            with self._state_lock:
                if self._closed:
                    raise RuntimeError("SAM3 process client is closed")
            _, writable, _ = select.select([], [process.stdin], [], .05)
            if not writable:
                continue
            try:
                sent += os.write(process.stdin.fileno(), data[sent:sent + 65536])
            except BlockingIOError:
                continue

    def _readline(self, process: subprocess.Popen[bytes]) -> bytes:
        assert process.stdout is not None
        chunks = bytearray()
        while True:
            with self._state_lock:
                if self._closed:
                    raise RuntimeError("SAM3 process client is closed")
            readable, _, _ = select.select([process.stdout], [], [], .05)
            if not readable:
                continue
            chunk = os.read(process.stdout.fileno(), 65536)
            if not chunk:
                return bytes(chunks)
            chunks.extend(chunk)
            if b"\n" in chunk:
                return bytes(chunks).split(b"\n", 1)[0]

    def segment(self, frame: RgbdFrame, phrase: str) -> Segmentation:
        if not isinstance(frame, RgbdFrame):
            raise TypeError("SAM3 process client requires a cached RgbdFrame")
        if not isinstance(phrase, str) or not phrase.strip():
            raise ValueError("segmentation phrase must be nonempty")
        with self._call_lock:
            process = self._start()
            with self._state_lock:
                self._sequence += 1
                request_id = self._sequence
            remote = self.ssh_host is not None or self._command_argv is not None
            payload = encode_rgb(frame) if remote else encode_frame(frame)
            request = {"id": request_id, "method": "segment_rgb" if remote else "segment",
                       "arguments": {"frame": payload, "phrase": phrase}}
            try:
                assert process.stdin is not None and process.stdout is not None
                data = (json.dumps(request, allow_nan=False, separators=(",", ":")) + "\n").encode()
                self._write(process, data)
                response = self._readline(process)
                if not response:
                    raise RuntimeError(f"SAM3 service exited before response (exit={process.poll()})")
                value: Any = json.loads(response)
                if (not isinstance(value, dict) or set(value) != {"id", "result", "error"}
                        or type(value["id"]) is not int or value["id"] != request_id):
                    raise ValueError("mismatched SAM3 service response")
                if value["error"] is not None:
                    raise RuntimeError(f"SAM3 service: {value['error']}")
                return decode_segmentation(value["result"], frame, phrase)
            except Exception:
                try:
                    self.close()
                except Exception:
                    # Preserve the request's first failure; cleanup is best effort.
                    pass
                raise

    def close(self) -> None:
        with self._state_lock:
            self._closed = True
            process, self._process = self._process, None
        if process is None:
            return
        if process.poll() is None:
            try:
                process.terminate()
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                try:
                    process.kill()
                except ProcessLookupError:
                    pass
                process.wait(timeout=2.)
        # A concurrently blocked buffered write/read owns the stream's internal
        # lock. Do not wait for it here: process termination unblocks the caller,
        # which then releases its local streams while surfacing its first error.
        acquired = self._call_lock.acquire(blocking=False)
        if not acquired:
            # BufferedReader/Writer.close can wait on the active call's internal
            # lock. Closing the underlying descriptors interrupts that read/write.
            for stream in (process.stdin, process.stdout):
                if stream is not None:
                    try:
                        os.close(stream.fileno())
                    except OSError:
                        pass
            return
        try:
            self._reap_streams(process)
        finally:
            self._call_lock.release()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
