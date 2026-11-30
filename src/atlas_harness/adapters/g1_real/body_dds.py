"""G1 HG DDS transport. Importing this module never initializes DDS.

start() is read-only; arm() explicitly enables synchronous command publication.
This is not a certified emergency stop and does not command a damping posture.
"""
from __future__ import annotations

from dataclasses import dataclass
from threading import Condition, RLock
from time import monotonic, sleep
from typing import Callable, Mapping, Sequence

import numpy as np

MOTOR_NAMES = tuple(f"{side}_{name}_joint" for side in ("left", "right") for name in (
    "hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")) + (
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint") + tuple(
    f"{side}_{name}_joint" for side in ("left", "right") for name in (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"))


@dataclass(frozen=True)
class LowStateSample:
    timestamp: float  # local monotonic receipt time
    tick: int
    joint_names: tuple[str, ...]
    joint_position: np.ndarray
    joint_velocity: np.ndarray
    quaternion_wxyz: np.ndarray
    angular_velocity_body: np.ndarray


class G1BodyDDS:
    def __init__(self, joint_names: Sequence[str], kp: Mapping[str, float], kd: Mapping[str, float], *,
                 interface: str, domain_id: int = 0, odom_topic: str = "rt/odommodestate",
                 odom_callback: Callable | None = None,
                 health_check: Callable[[], bool] | None = None, sdk=None, clock=monotonic):
        self.joint_names = tuple(joint_names)
        if len(self.joint_names) != 29 or set(self.joint_names) != set(MOTOR_NAMES):
            raise ValueError("joint_names must contain the 29 unique G1 motor names")
        self._kp = self._vector(kp, nonnegative=True)
        self._kd = self._vector(kd, nonnegative=True)
        if not interface or not odom_topic:
            raise ValueError("interface and odom_topic are required")
        self.interface, self.domain_id, self.odom_topic = interface, domain_id, odom_topic
        self.odom_callback, self.health_check = odom_callback, health_check
        self._sdk, self._clock = sdk, clock
        self._lock, self._lifecycle_lock = RLock(), RLock()
        self._changed = Condition(self._lock)
        self._state = None
        self._state_error = None
        self._started = self._closed = self._armed = False
        self._fault = None
        self._subscribers = []
        self._publisher = None
        self.last_write_ms = None
        self._last_command = None
        self._last_command_time = None
        self._write_count = 0
        self._handoff = {"state": "idle", "previous_mode": None, "active_mode": None,
                         "release_attempted": False, "released": False, "error": None}

    def _vector(self, values, *, nonnegative=False):
        if set(values) != set(MOTOR_NAMES):
            raise ValueError("values must be keyed by all 29 G1 joint names")
        result = np.array([values[n] for n in MOTOR_NAMES], dtype=float)
        if not np.isfinite(result).all() or (nonnegative and np.any(result < 0)):
            raise ValueError("nonfinite or negative joint values")
        return result

    def start(self):
        with self._lifecycle_lock, self._lock:
            if self._started or self._closed:
                raise RuntimeError("DDS already started or closed")
            if self._sdk is None:
                from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
                from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, LowCmd_
                from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
                from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
                from unitree_sdk2py.utils.crc import CRC
                from types import SimpleNamespace
                from importlib import import_module
                sdk_package = ChannelFactoryInitialize.__module__.split('.')[0]
                switcher = import_module(sdk_package + '.comm.motion_switcher.motion_switcher_client')
                self._sdk = SimpleNamespace(initialize=ChannelFactoryInitialize, publisher=ChannelPublisher,
                    subscriber=ChannelSubscriber, LowState=LowState_, LowCmd=LowCmd_, Odom=SportModeState_,
                    make_command=unitree_hg_msg_dds__LowCmd_, crc=CRC(), motion_switcher=switcher.MotionSwitcherClient)
            s = self._sdk
            try:
                s.initialize(self.domain_id, self.interface)
                sub = s.subscriber("rt/lowstate", s.LowState)
                self._subscribers.append(sub)
                sub.Init(self._on_state, 1)
                if self.odom_callback is not None:
                    sub = s.subscriber(self.odom_topic, s.Odom)
                    self._subscribers.append(sub)
                    sub.Init(self.odom_callback, 1)
                self._started = True
            except BaseException as error:
                # A subscriber callback may be waiting for this lock. Release it
                # before the SDK's blocking Close, including on partial startup.
                self._lock.release()
                try:
                    try:
                        self._close_channels()
                    except Exception as cleanup_error:
                        error.add_note(f"channel cleanup failed: {cleanup_error}")
                finally:
                    self._lock.acquire()
                self._state = None
                raise

    def _on_state(self, msg):
        received_at = self._clock()
        with self._lock:
            if self._closed:
                return
            try:
                if self._sdk.crc.Crc(msg) != msg.crc or int(msg.mode_machine) != 5:
                    raise ValueError("lowstate CRC or mode_machine mismatch")
                tick = int(msg.tick)
                q = np.array([msg.motor_state[i].q for i in range(29)], dtype=float)
                dq = np.array([msg.motor_state[i].dq for i in range(29)], dtype=float)
                quat = np.array(msg.imu_state.quaternion, dtype=float)
                gyro = np.array(msg.imu_state.gyroscope, dtype=float)
                if quat.shape != (4,) or gyro.shape != (3,) or not all(np.isfinite(x).all() for x in (q, dq, quat, gyro)) or np.linalg.norm(quat) < 1e-8:
                    raise ValueError("invalid lowstate values")
                # Keep the newest valid sample available across repeat or late deliveries.
                if self._state is not None and not 0 < ((tick - self._state.tick) & 0xffffffff) < 0x80000000:
                    return
                order = [MOTOR_NAMES.index(n) for n in self.joint_names]
                self._state = LowStateSample(received_at, tick, self.joint_names, q[order], dq[order], quat / np.linalg.norm(quat), gyro)
                self._state_error = None
            except Exception as exc:
                self._state = None
                self._state_error = f"invalid lowstate: {exc}"
                if self._armed:
                    self._trip(self._state_error)
            self._changed.notify_all()

    def latest_state(self):
        with self._lock:
            if self._state is None:
                raise RuntimeError(self._state_error or "lowstate unavailable: no sample received")
            s = self._state
            return LowStateSample(s.timestamp, s.tick, s.joint_names, s.joint_position.copy(), s.joint_velocity.copy(), s.quaternion_wxyz.copy(), s.angular_velocity_body.copy())

    def telemetry_snapshot(self):
        """Copy the latest valid measurement and last successful DDS write."""
        with self._lock:
            state = self._state
            return {
                "measured": None if state is None else {
                    "timestamp_monotonic_s": state.timestamp, "tick": state.tick,
                    "joint_position": dict(zip(state.joint_names, map(float, state.joint_position))),
                    "joint_velocity": dict(zip(state.joint_names, map(float, state.joint_velocity))),
                },
                "transmitted": None if self._last_command is None else {
                    "timestamp_monotonic_s": self._last_command_time,
                    "joint_position": self._last_command.copy(),
                },
                "write_count": self._write_count, "write_ms": self.last_write_ms,
                "fault": self._fault, "state_error": self._state_error,
                "handoff": self._handoff.copy(),
            }

    def wait_for_state(self, after_tick=None, cancel_event=None):
        """Wait for a valid, newer tick; cancellation never advances the consumer."""
        with self._changed:
            while True:
                if cancel_event is not None and cancel_event.is_set():
                    raise InterruptedError("lowstate wait cancelled")
                if self._closed:
                    raise RuntimeError("DDS closed while waiting for lowstate")
                if self._fault:
                    raise RuntimeError(self._fault)
                if self._state_error:
                    raise RuntimeError(self._state_error)
                if self._state is not None and (after_tick is None or
                        0 < ((self._state.tick - after_tick) & 0xffffffff) < 0x80000000):
                    return self.latest_state()
                # Poll only for external Event cancellation; DDS changes notify immediately.
                self._changed.wait(0.05 if cancel_event is not None else None)

    @property
    def fault(self):
        with self._lock:
            return self._fault

    def _healthy(self):
        self.latest_state()
        if self.health_check is None or not self.health_check():
            raise RuntimeError("external state health check unavailable or failed")

    @staticmethod
    def _check_cancel(cancel_event):
        if cancel_event is not None and cancel_event.is_set():
            raise InterruptedError("G1 body takeover cancelled")

    def arm(self, *, cancel_event=None):
        # Serialize lifecycle operations, but never block lowstate callbacks during RPC.
        with self._lifecycle_lock:
            with self._lock:
                if not self._started or self._closed or self._armed or self._fault:
                    raise RuntimeError("DDS cannot arm")
                self._healthy()
                self._handoff.update(state="checking", previous_mode=None, active_mode=None,
                                     release_attempted=False, released=False, error=None)
            try:
                self._check_cancel(cancel_event)
                client = self._sdk.motion_switcher()
                client.SetTimeout(5.0)
                client.Init()

                def check_mode():
                    response = client.CheckMode()
                    if (not isinstance(response, tuple) or len(response) != 2
                            or type(response[0]) is not int or response[0] != 0
                            or not isinstance(response[1], dict)
                            or not isinstance(response[1].get("name"), str)):
                        raise RuntimeError(f"invalid or failed CheckMode response: {response!r}")
                    mode = response[1]["name"]
                    with self._lock:
                        self._handoff["active_mode"] = mode
                    return mode

                mode = check_mode()
                with self._lock:
                    self._handoff["previous_mode"] = mode
                if mode:
                    self._check_cancel(cancel_event)
                    with self._lock:
                        if self._fault:
                            raise RuntimeError(self._fault)
                        self._healthy()
                        self._handoff.update(state="releasing", release_attempted=True)
                    response = client.ReleaseMode()
                    if (not isinstance(response, tuple) or len(response) != 2
                            or type(response[0]) is not int or response[0] != 0
                            or response[1] is not None):
                        raise RuntimeError(f"invalid or failed ReleaseMode response: {response!r}")
                    with self._lock:
                        self._handoff.update(state="verifying", released=True)
                    for attempt in range(5):
                        self._check_cancel(cancel_event)
                        if not check_mode():
                            break
                        if attempt < 4:
                            if cancel_event is not None:
                                cancel_event.wait(0.1)
                            else:
                                sleep(0.1)
                    else:
                        raise RuntimeError("motion switcher remained active after release")
                self._check_cancel(cancel_event)
                with self._lock:
                    if self._fault:
                        raise RuntimeError(self._fault)
                    self._healthy()
                    self._publisher = self._sdk.publisher("rt/lowcmd", self._sdk.LowCmd)
                    self._publisher.Init()
                    self._check_cancel(cancel_event)
                    self._healthy()
                    self._armed = True
                    self._handoff["state"] = "ready"
            except BaseException as exc:
                with self._lock:
                    self._handoff.update(state="failed", error=f"{type(exc).__name__}: {exc}")
                    self._trip(f"arming failed: {exc}")
                    publisher, self._publisher = self._publisher, None
                if publisher is not None:
                    try:
                        close = getattr(publisher, "Close", None)
                        if close:
                            close()
                    except Exception as cleanup_error:
                        exc.add_note(f"publisher cleanup failed: {cleanup_error}")
                raise

    def set_command(self, targets: Mapping[str, float], *, cancel_event=None):
        target = self._vector(targets)
        with self._lock:
            if not self._armed or self._fault:
                raise RuntimeError("DDS is not armed")
            try:
                self._healthy()
                msg = self._sdk.make_command()
                msg.mode_machine, msg.mode_pr = 5, 0
                if len(msg.motor_cmd) < 29:
                    raise ValueError("invalid HG command motor count")
                for i in range(29):
                    motor = msg.motor_cmd[i]
                    motor.mode, motor.q, motor.dq = 1, float(target[i]), 0.0
                    motor.kp, motor.kd, motor.tau = float(self._kp[i]), float(self._kd[i]), 0.0
                msg.crc = self._sdk.crc.Crc(msg)
                self._check_cancel(cancel_event)
                started_at = self._clock()
                if self._publisher.Write(msg) is False:
                    raise RuntimeError("DDS command write failed")
                sent_at = self._clock()
                self.last_write_ms = (sent_at - started_at) * 1000
                self._last_command = dict(zip(MOTOR_NAMES, map(float, target)))
                self._last_command_time = sent_at
                self._write_count += 1
                return sent_at
            except Exception as exc:
                self._trip(str(exc))
                raise

    def _trip(self, reason):
        self._fault = reason
        self._armed = False
        self._changed.notify_all()

    def disarm(self):
        with self._lifecycle_lock, self._lock:  # includes any in-flight Write
            self._armed = False

    end_episode = disarm

    def _close_channels(self):
        channels = self._subscribers + ([self._publisher] if self._publisher is not None else [])
        self._subscribers, self._publisher = [], None
        errors = []
        for channel in reversed(channels):
            try:
                close = getattr(channel, "Close", None)
                if close:
                    close()
            except Exception as exc:
                errors.append(exc)
        if errors:
            raise errors[0]

    def close(self):
        with self._lifecycle_lock:
            self.disarm()
            with self._lock:
                self._closed = True
                self._changed.notify_all()
            # Subscriber shutdown may wait for an in-flight callback that takes _lock.
            self._close_channels()
