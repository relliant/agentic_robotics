"""Explicitly started, single-frame Revo2 relay client; no device access."""
from __future__ import annotations

import math
import time
import uuid
from collections.abc import Mapping

from atlas_harness.adapters.brainco.hand import CHANNELS

SIDES = ("left", "right")


def _index(value, name):
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")
    return value


def _target(value):
    if isinstance(value, Mapping):
        if set(value) != set(CHANNELS):
            raise ValueError("hand target must contain exactly the six named channels")
        value = [value[name] for name in CHANNELS]
    if len(value) != 6:
        raise ValueError("hand target must have six channels")
    result = []
    for x in value:
        if isinstance(x, bool) or not isinstance(x, (int, float)):
            raise ValueError("hand target must contain numeric values")
        x = float(x)
        if not math.isfinite(x) or not 0 <= x <= 1:
            raise ValueError("hand target must be finite and within [0,1]")
        result.append(x)
    return result


def command_packet(mode, *, session_id, seq, control_frame_index, sender_monotonic_ns, targets=None):
    if mode not in ("enable", "stop") or not isinstance(session_id, str) or not session_id:
        raise ValueError("invalid hand mode or session")
    for name, value in (("seq", seq), ("control_frame_index", control_frame_index),
                        ("sender_monotonic_ns", sender_monotonic_ns)):
        _index(value, name)
    if mode == "enable":
        if not isinstance(targets, Mapping) or set(targets) != set(SIDES):
            raise ValueError("enable requires both hand targets")
        values = {side: _target(targets[side]) for side in SIDES}
    else:
        if targets is not None:
            raise ValueError("stop cannot carry targets")
        values = {side: [0.0] * 6 for side in SIDES}
    return {"schema": "revo2.command.v3", "session_id": session_id, "seq": seq,
            "control_frame_index": control_frame_index, "sender_monotonic_ns": sender_monotonic_ns,
            "lease_ms": 200, "source": "policy", "mode": mode,
            "actuated_sides": list(SIDES), "hands": {
                side: {"target": values[side], "valid": mode == "enable",
                       "source_frame_index": control_frame_index} for side in SIDES}}


def decode_feedback(payload):
    """Decode observed positions; feedback times belong to the agent clock."""
    import msgpack
    packet = msgpack.unpackb(payload, raw=False, strict_map_key=True)
    if not isinstance(packet, dict) or packet.get("schema") != "revo2.feedback.v3":
        raise ValueError("invalid feedback schema")
    if packet.get("actuated_sides") != list(SIDES) or not isinstance(packet.get("hands"), dict) or set(packet["hands"]) != set(SIDES):
        raise ValueError("invalid feedback topology")
    if not isinstance(packet.get("agent_boot_id"), str) or not packet["agent_boot_id"]:
        raise ValueError("missing feedback boot identity")
    _index(packet.get("feedback_seq"), "feedback_seq")
    _index(packet.get("agent_monotonic_ns"), "agent_monotonic_ns")
    for side in SIDES:
        hand = packet["hands"][side]
        _target(hand["position_norm"])
        _index(hand.get("measured_agent_monotonic_ns"), "measured_agent_monotonic_ns")
    return packet


class Revo2ZmqHand:
    """Explicit start; publish each caller-provided fresh command once, never replay it."""
    def __init__(self, command_bind, feedback_endpoint, *, lease_ms=200):
        if lease_ms != 200:
            raise ValueError("relay requires lease_ms=200")
        self.command_bind, self.feedback_endpoint = command_bind, feedback_endpoint
        self.session_id, self.seq, self.frame = uuid.uuid4().hex, 0, 0
        self.context = self.publisher = self.subscriber = None
        self.last_transmitted = None
        self.last_feedback = None
        self.last_feedback_received_monotonic_s = None

    def start(self):
        if self.context is not None:
            raise RuntimeError("already started")
        import zmq
        self.session_id, self.seq, self.frame = uuid.uuid4().hex, 0, 0
        self.context = zmq.Context()
        try:
            self.publisher = self.context.socket(zmq.PUB)
            self.publisher.setsockopt(zmq.LINGER, 0)
            self.publisher.setsockopt(zmq.SNDHWM, 2)
            self.publisher.bind(self.command_bind)
            self.subscriber = self.context.socket(zmq.SUB)
            self.subscriber.setsockopt(zmq.LINGER, 0)
            self.subscriber.setsockopt(zmq.SUBSCRIBE, b"")
            self.subscriber.setsockopt(zmq.CONFLATE, 1)
            self.subscriber.connect(self.feedback_endpoint)
        except BaseException:
            self.close(send_stop=False)
            raise
        return self

    def _send(self, mode, frame, targets=None):
        if self.publisher is None:
            raise RuntimeError("hand client is not started")
        import msgpack
        import zmq
        packet = command_packet(mode, session_id=self.session_id, seq=self.seq,
                                control_frame_index=frame, sender_monotonic_ns=time.monotonic_ns(), targets=targets)
        self.seq += 1
        self.frame = frame
        try:
            self.publisher.send(msgpack.packb(packet, use_bin_type=True), flags=zmq.DONTWAIT)
            self.last_transmitted = packet
            return True
        except zmq.Again:
            return False

    def send_command(self, targets, *, control_frame_index):
        return self._send("enable", control_frame_index, targets)

    def stop(self, *, control_frame_index=None):
        return self._send("stop", self.frame if control_frame_index is None else control_frame_index)

    def latest_feedback(self):
        if self.subscriber is None:
            raise RuntimeError("hand client is not started")
        import zmq
        try:
            packet = decode_feedback(self.subscriber.recv(flags=zmq.DONTWAIT))
            self.last_feedback_received_monotonic_s = time.monotonic()
            self.last_feedback = packet
            return packet
        except zmq.Again:
            return None

    def close(self, *, send_stop=True):
        if self.publisher is not None and send_stop:
            try:
                self.stop()
            except Exception:
                pass
        for sock in (self.publisher, self.subscriber):
            if sock is not None:
                sock.close(linger=0)
        self.publisher = self.subscriber = None
        if self.context is not None:
            self.context.term()
            self.context = None
