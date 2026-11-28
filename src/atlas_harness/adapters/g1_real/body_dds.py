"""G1 HG DDS transport. Importing this module never initializes DDS.

start() is read-only; arm() explicitly enables command publication. The watchdog
ceases publication on stale commands/state or a failed external health check. This
is not a certified emergency stop and does not command a damping posture.
"""
from __future__ import annotations

from dataclasses import dataclass
from threading import Event, RLock, Thread
from time import monotonic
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
                 odom_callback: Callable | None = None, send_hz: float = 250.0,
                 command_timeout_s: float, state_timeout_s: float,
                 health_check: Callable[[], bool] | None = None, sdk=None, clock=monotonic):
        self.joint_names = tuple(joint_names)
        if len(self.joint_names) != 29 or set(self.joint_names) != set(MOTOR_NAMES):
            raise ValueError("joint_names must contain the 29 unique G1 motor names")
        self._kp = self._vector(kp, nonnegative=True)
        self._kd = self._vector(kd, nonnegative=True)
        if not interface or not odom_topic:
            raise ValueError("interface and odom_topic are required")
        if any(not np.isfinite(x) or x <= 0 for x in (send_hz, command_timeout_s, state_timeout_s)):
            raise ValueError("frequency and watchdog timeouts must be positive and finite")
        self.interface, self.domain_id, self.odom_topic = interface, domain_id, odom_topic
        self.odom_callback, self.health_check = odom_callback, health_check
        self.send_hz, self.command_timeout_s, self.state_timeout_s = send_hz, command_timeout_s, state_timeout_s
        self._sdk, self._clock = sdk, clock
        self._lock, self._lifecycle_lock, self._stop = RLock(), RLock(), Event()
        self._state = self._target = self._thread = None
        self._started = self._closed = self._armed = False
        self._fault = None
        self._last_tick = None
        self._armed_at = None
        self._subscribers = []
        self._publisher = None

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
                self._sdk = SimpleNamespace(initialize=ChannelFactoryInitialize, publisher=ChannelPublisher,
                    subscriber=ChannelSubscriber, LowState=LowState_, LowCmd=LowCmd_, Odom=SportModeState_,
                    make_command=unitree_hg_msg_dds__LowCmd_, crc=CRC())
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
                self._last_tick = None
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
                if self._last_tick is not None and ((tick - self._last_tick) & 0xffffffff) not in range(1, 0x80000000):
                    raise ValueError("duplicate or out-of-order lowstate tick")
                q = np.array([msg.motor_state[i].q for i in range(29)], dtype=float)
                dq = np.array([msg.motor_state[i].dq for i in range(29)], dtype=float)
                quat = np.array(msg.imu_state.quaternion, dtype=float)
                gyro = np.array(msg.imu_state.gyroscope, dtype=float)
                if quat.shape != (4,) or gyro.shape != (3,) or not all(np.isfinite(x).all() for x in (q, dq, quat, gyro)) or np.linalg.norm(quat) < 1e-8:
                    raise ValueError("invalid lowstate values")
                order = [MOTOR_NAMES.index(n) for n in self.joint_names]
                self._state = LowStateSample(received_at, tick, self.joint_names, q[order], dq[order], quat / np.linalg.norm(quat), gyro)
                self._last_tick = tick
            except Exception as exc:
                self._state = None
                if self._armed:
                    self._trip(f"invalid lowstate: {exc}")

    def latest_state(self):
        with self._lock:
            if self._state is None or not 0 <= self._clock() - self._state.timestamp <= self.state_timeout_s:
                raise RuntimeError("lowstate unavailable or stale")
            s = self._state
            return LowStateSample(s.timestamp, s.tick, s.joint_names, s.joint_position.copy(), s.joint_velocity.copy(), s.quaternion_wxyz.copy(), s.angular_velocity_body.copy())

    @property
    def fault(self):
        with self._lock:
            return self._fault

    def _healthy(self):
        self.latest_state()
        if self.health_check is None or not self.health_check():
            raise RuntimeError("external state health check unavailable or failed")

    def arm(self):
        with self._lifecycle_lock, self._lock:
            if not self._started or self._closed or self._armed or self._fault:
                raise RuntimeError("DDS cannot arm")
            self._healthy()
            try:
                if self._publisher is None:
                    self._publisher = self._sdk.publisher("rt/lowcmd", self._sdk.LowCmd)
                    self._publisher.Init()
                self._healthy()
                self._target = None
                self._armed_at = self._clock()
                self._armed = True
                self._stop.clear()
                self._thread = Thread(target=self._send_loop, name="g1-lowcmd", daemon=True)
                self._thread.start()
            except BaseException:
                self._trip("arming failed")
                self._thread = None
                publisher, self._publisher = self._publisher, None
                if publisher is not None:
                    close = getattr(publisher, "Close", None)
                    if close:
                        close()
                raise

    def set_command(self, targets: Mapping[str, float]):
        target = self._vector(targets)
        with self._lock:
            if not self._armed or self._fault:
                raise RuntimeError("DDS is not armed")
            try:
                self._healthy()
                now = self._clock()
                last_command = self._target[1] if self._target is not None else self._armed_at
                if not 0 <= now - last_command <= self.command_timeout_s:
                    raise RuntimeError("command expired")
            except Exception as exc:
                self._trip(str(exc))
                raise
            self._target = (target, now)
            published = self._send_once()
            if published is None:
                raise RuntimeError(self._fault or "command publication failed")
            return published

    def _trip(self, reason):
        self._fault = reason
        self._armed = False
        self._target = None
        self._stop.set()

    def _send_once(self):
        with self._lock:
            if not self._armed:
                return
            try:
                self._healthy()
                if self._target is None:
                    if not 0 <= self._clock() - self._armed_at <= self.command_timeout_s:
                        raise RuntimeError("command expired")
                    return
                target, timestamp = self._target
                if not 0 <= self._clock() - timestamp <= self.command_timeout_s:
                    raise RuntimeError("command expired")
                msg = self._sdk.make_command()
                msg.mode_machine, msg.mode_pr = 5, 0
                if len(msg.motor_cmd) < 29:
                    raise ValueError("invalid HG command motor count")
                for i in range(29):
                    motor = msg.motor_cmd[i]
                    motor.mode, motor.q, motor.dq = 1, float(target[i]), 0.0
                    motor.kp, motor.kd, motor.tau = float(self._kp[i]), float(self._kd[i]), 0.0
                msg.crc = self._sdk.crc.Crc(msg)
                self._healthy()
                if not 0 <= self._clock() - timestamp <= self.command_timeout_s:
                    raise RuntimeError("command expired")
                if self._publisher.Write(msg) is False:
                    raise RuntimeError("DDS command write failed")
                sent_at = self._clock()
                if not 0 <= sent_at - timestamp <= self.command_timeout_s:
                    raise RuntimeError("command expired during write")
                self._healthy()
                return sent_at
            except Exception as exc:
                self._trip(str(exc))

    def _send_loop(self):
        period = 1.0 / self.send_hz
        deadline = monotonic()
        while not self._stop.is_set():
            self._send_once()
            deadline += period
            now = monotonic()
            if deadline <= now:
                deadline = now + period  # do not emit a burst after a delay
            self._stop.wait(deadline - now)

    def disarm(self):
        with self._lifecycle_lock:
            with self._lock:  # includes any in-flight Write
                self._armed = False
                self._target = None
                self._armed_at = None
                self._stop.set()
                thread = self._thread
            if thread is not None:
                thread.join()
            self._thread = None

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
            # Subscriber shutdown may wait for an in-flight callback that takes _lock.
            self._close_channels()
