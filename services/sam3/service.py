"""Private stdio SAM3 service; stdout is reserved exclusively for protocol messages."""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import sys
from typing import Any


def _exit_with_parent(expected_parent_pid: int) -> None:
    if os.getppid() != expected_parent_pid:
        os.kill(os.getpid(), 15)
    if sys.platform != "linux":
        return
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(1, 15, 0, 0, 0) != 0:  # PR_SET_PDEATHSIG, SIGTERM
        raise OSError(ctypes.get_errno(), "prctl(PR_SET_PDEATHSIG) failed")
    if os.getppid() != expected_parent_pid:
        os.kill(os.getpid(), 15)


def main(*, segmenter_factory=None, stdin=None, stdout=None, argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--confidence", type=float, default=.5)
    parser.add_argument("--parent-pid", type=int, required=True)
    args = parser.parse_args(argv)
    _exit_with_parent(args.parent_pid)
    # CLI retains the original pipe FD for protocol, then redirects Python/native output.
    protocol_fd = None
    original_stdout_fd = None
    protocol_stdout = None
    if stdout is None:
        original_stdout_fd = os.dup(sys.stdout.fileno())
        protocol_fd = os.dup(sys.stdout.fileno())
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        protocol_stdout = os.fdopen(protocol_fd, "w", buffering=1, closefd=True)
    segmenter = None
    try:
        from atlas_harness.adapters.sam3_client.protocol import decode_frame, decode_rgb, encode_segmentation
        if segmenter_factory is None:
            from atlas_harness.adapters.sam3_client import Sam3Segmenter
            segmenter_factory = Sam3Segmenter
        stdin = sys.stdin if stdin is None else stdin
        stdout = protocol_stdout if stdout is None else stdout
        for line in stdin:
            request: Any = None
            try:
                request = json.loads(line)
                if not isinstance(request, dict) or set(request) != {"id", "method", "arguments"}:
                    raise ValueError("invalid SAM3 service request")
                if type(request["id"]) is not int or request["method"] not in ("segment", "segment_rgb") or not isinstance(request["arguments"], dict):
                    raise ValueError("invalid SAM3 service request")
                arguments = request["arguments"]
                if set(arguments) != {"frame", "phrase"}:
                    raise ValueError("invalid SAM3 segment arguments")
                decode = decode_rgb if request["method"] == "segment_rgb" else decode_frame
                frame, phrase = decode(arguments["frame"]), arguments["phrase"]
                if not isinstance(phrase, str) or not phrase.strip():
                    raise ValueError("segmentation phrase must be nonempty")
                if segmenter is None:
                    segmenter = segmenter_factory(args.checkpoint, device=args.device, confidence=args.confidence)
                response = {"id": request["id"], "result": encode_segmentation(segmenter.segment(frame, phrase)), "error": None}
            except Exception as exc:
                request_id = request.get("id") if isinstance(request, dict) else None
                response = {"id": request_id, "result": None, "error": f"{type(exc).__name__}: {exc}"}
            stdout.write(json.dumps(response, allow_nan=False, separators=(",", ":")) + "\n")
            stdout.flush()
    finally:
        active_error = sys.exc_info()[0] is not None
        cleanup_error = None
        close = getattr(segmenter, "close", None)
        if close is not None:
            try:
                close()
            except Exception as exc:
                cleanup_error = exc
        if protocol_stdout is not None:
            try:
                protocol_stdout.close()
            except Exception as exc:
                if cleanup_error is None:
                    cleanup_error = exc
        if original_stdout_fd is not None:
            try:
                os.dup2(original_stdout_fd, sys.stdout.fileno())
            except Exception as exc:
                if cleanup_error is None:
                    cleanup_error = exc
            try:
                os.close(original_stdout_fd)
            except Exception as exc:
                if cleanup_error is None:
                    cleanup_error = exc
        if cleanup_error is not None and not active_error:
            raise cleanup_error
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
