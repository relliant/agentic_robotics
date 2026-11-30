"""Private LCM connection to the native G1 body owner.

No hardware is opened on import. The child is the only DDS command writer.
"""
from __future__ import annotations

from copy import deepcopy
from collections import deque
import importlib.util
import json
import select
from pathlib import Path
import secrets
import socket
import subprocess
import threading
import time
from types import SimpleNamespace

import numpy as np

from .body_dds import LowStateSample, MOTOR_NAMES


def _binding(directory, name):
    path = Path(directory) / f'{name}.py'
    spec = importlib.util.spec_from_file_location(f'_atlas_{name}', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'LCM binding unavailable: {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return getattr(module, name)


def _vector(value, size, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'invalid {name}')
    return result.copy()


class G1BodyLCM:
    def __init__(self, joint_names, kp, kd, *, root, executable, interface, domain_id=0,
                 odom_topic='rt/odommodestate', backend='unitree', lcm_factory=None,
                 process_factory=None):
        self.joint_names = tuple(joint_names)
        if len(self.joint_names) != 29 or set(self.joint_names) != set(MOTOR_NAMES):
            raise ValueError('joint_names must contain the 29 unique G1 motor names')
        self._kp = self._named(kp, True)
        self._kd = self._named(kd, True)
        if not interface or not odom_topic or backend not in ('unitree', 'sim'):
            raise ValueError('invalid native transport configuration')
        self.root, self.executable = Path(root), Path(executable)
        self.interface, self.domain_id, self.odom_topic, self.backend = interface, domain_id, odom_topic, backend
        self._lcm_factory, self._process_factory = lcm_factory, process_factory or subprocess.Popen
        self._cv = threading.Condition(threading.RLock())
        self._write_lock = threading.Lock()
        self._state = self._state_packet = self._calibration = None
        self._lcm_states, self._metadata = {}, {}
        self._remote = None
        self._pairs = deque(maxlen=128)
        self._phase = 'idle'
        self._status = {}
        self._fault = None
        self._started = self._closed = False
        self._pending = None
        self._receipt = None
        self._last_seq = 0
        self._last_command = None
        self._submitted_at = self._written_at = None
        self._written_seq = None
        self._received = None
        self._write_count = 0
        self._submission_count = 0
        self.last_write_ms = None
        self._socket = self._process = None

    def _named(self, values, nonnegative=False):
        if set(values) != set(MOTOR_NAMES):
            raise ValueError('values must be keyed by all 29 G1 joint names')
        result = _vector([values[n] for n in MOTOR_NAMES], 29, 'joint values')
        if nonnegative and np.any(result < 0):
            raise ValueError('negative gains')
        return result

    def start(self):
        with self._cv:
            if self._started or self._closed:
                raise RuntimeError('body transport already started or closed')
            bindings = self.root / 'third_party/ScaleBFM/ScaleBridge/third_party/unitree_sdk2/robot_controller'
            standard = bindings / 'g1_29dof/lcm_types'
            self._cmd_type = _binding(standard, 'robot_cmd_lcmt')
            self._state_type = _binding(standard, 'robot_state_lcmt')
            self._rc_type = _binding(bindings / 'remote_controller/lcm_types', 'rc_command_lcmt')
            if self._lcm_factory is None:
                import lcm
                self._lcm_factory = lcm.LCM
            # A random per-owner local multicast port prevents cross-instance commands.
            url = f'udpm://239.255.76.67:{secrets.randbelow(40000) + 20000}?ttl=0'
            self._lcm = self._lcm_factory(url)
            self._lcm.subscribe('robot_state_data', self._on_lcm_state)
            self._lcm.subscribe('rc_command_data', self._on_lcm_remote)
            parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self._socket = parent
            try:
                executable = self.executable if self.executable.is_absolute() else self.root / self.executable
                args = [str(executable), '--control-fd', str(child.fileno()), '--lcm-url', url,
                        '--backend', self.backend, '--interface', self.interface,
                        '--domain-id', str(self.domain_id), '--odom-topic', self.odom_topic]
                self._process = self._process_factory(args, pass_fds=(child.fileno(),))
            except BaseException:
                parent.close()
                self._socket = None
                raise
            finally:
                child.close()
            self._started = True
            self._phase = 'starting'
            self._reader = threading.Thread(target=self._read_loop, name='g1-body-native', daemon=True)
            self._reader.start()
            self._lcm_reader = threading.Thread(target=self._lcm_loop, name='g1-body-lcm', daemon=True)
            self._lcm_reader.start()

    def _lcm_loop(self):
        try:
            while not self._closed:
                if select.select([self._lcm.fileno()], [], [], .05)[0]:
                    self._lcm.handle()
        except Exception as exc:
            with self._cv:
                if not self._closed and self._fault is None:
                    self._fault = f'LCM receive failed: {exc}'
                self._cv.notify_all()

    def _on_lcm_state(self, channel, data):
        msg = self._state_type.decode(data)
        with self._cv:
            self._lcm_states[msg.timestamp_us] = msg
            while len(self._lcm_states) > 128:
                del self._lcm_states[next(iter(self._lcm_states))]
            self._match_state(msg.timestamp_us)
            self._cv.notify_all()

    def _on_lcm_remote(self, channel, data):
        msg = self._rc_type.decode(data)
        with self._cv:
            self._remote = {name: deepcopy(getattr(msg, name)) for name in msg.__slots__}
            self._cv.notify_all()

    def _match_state(self, snapshot_id):
        msg = self._lcm_states.pop(snapshot_id, None)
        metadata = self._metadata.pop(snapshot_id, None)
        if msg is None or metadata is None:
            if msg is not None:
                self._lcm_states[snapshot_id] = msg
            if metadata is not None:
                self._metadata[snapshot_id] = metadata
            return
        metadata = dict(metadata, q=msg.q, dq=msg.qd, quaternion=msg.quat, gyro=msg.omegaBody)
        state, odom = self._parse_state(metadata)
        if self._state is None or 0 < ((state.tick - self._state.tick) & 0xffffffff) < 0x80000000:
            if self._state is not None and state.timestamp <= self._state.timestamp:
                raise ValueError('native monotonic state clock did not advance')
            self._state, self._state_packet = state, odom
            self._pairs.append((state, odom))

    def _read_loop(self):
        try:
            while True:
                data = self._socket.recv(65536)
                if not data:
                    raise RuntimeError('native body process closed its control channel')
                packet = json.loads(data)
                with self._cv:
                    self._handle(packet)
                    self._cv.notify_all()
        except Exception as exc:
            with self._cv:
                if not self._closed and self._fault is None:
                    self._fault = f'{type(exc).__name__}: {exc}'
                self._cv.notify_all()

    def _parse_state(self, packet):
        tick = packet['tick']
        stamp = packet['monotonic_ns']
        odom_stamp = packet['odom_monotonic_ns']
        if (type(tick) is not int or not 0 <= tick <= 0xffffffff or type(stamp) is not int or stamp <= 0
                or type(odom_stamp) is not int or odom_stamp <= 0):
            raise ValueError('invalid native state tick or clock')
        q = _vector(packet['q'], 29, 'joint position')
        dq = _vector(packet['dq'], 29, 'joint velocity')
        quat = _vector(packet['quaternion'], 4, 'IMU quaternion')
        norm = np.linalg.norm(quat)
        if norm < 1e-8:
            raise ValueError('invalid IMU quaternion')
        gyro = _vector(packet['gyro'], 3, 'IMU angular velocity')
        pos = _vector(packet['odom_position'], 3, 'odom position')
        vel = _vector(packet['odom_velocity'], 3, 'odom velocity')
        oq = _vector(packet['odom_quaternion'], 4, 'odom quaternion')
        if np.linalg.norm(oq) < 1e-8:
            raise ValueError('invalid odom quaternion')
        order = [MOTOR_NAMES.index(n) for n in self.joint_names]
        state = LowStateSample(stamp * 1e-9, tick, self.joint_names, q[order], dq[order], quat / norm, gyro)
        odom = SimpleNamespace(position=pos, velocity=vel, imu_state=SimpleNamespace(quaternion=oq),
                               timestamp_monotonic_s=odom_stamp * 1e-9)
        return state, odom

    def _handle(self, packet):
        kind = packet['type']
        if kind == 'state':
            snapshot_id = packet['snapshot_id']
            if type(snapshot_id) is not int or snapshot_id <= 0:
                raise ValueError('invalid native snapshot id')
            self._metadata[snapshot_id] = packet
            while len(self._metadata) > 128:
                del self._metadata[next(iter(self._metadata))]
            self._match_state(snapshot_id)
        elif kind == 'calibration':
            self._calibration = self._parse_state(packet['state'])
        elif kind == 'status':
            self._phase = str(packet['phase'])
            self._status = deepcopy(packet)
        elif kind == 'received':
            if packet.get('seq') == self._pending:
                stamp = packet['monotonic_ns']
                if type(stamp) is not int or stamp <= 0:
                    raise ValueError('invalid command receipt clock')
                self._received = {'seq': packet['seq'], 'timestamp_monotonic_s': stamp * 1e-9}
        elif kind == 'receipt':
            if packet.get('seq') == self._pending:
                stamp, elapsed = packet['monotonic_ns'], packet['write_ms']
                if type(stamp) is not int or stamp <= 0 or not np.isfinite(elapsed) or elapsed < 0:
                    raise ValueError('invalid write receipt')
                self._receipt = (stamp * 1e-9, float(elapsed))
        elif kind == 'fault':
            self._fault = str(packet.get('error', 'native body fault'))
        else:
            raise ValueError(f'unknown native message type: {kind!r}')

    def _check(self, cancel_event=None):
        if cancel_event is not None and cancel_event.is_set():
            raise InterruptedError('G1 body operation cancelled')
        if self._closed:
            raise RuntimeError('G1 body transport is closed')
        if self._fault:
            raise RuntimeError(self._fault)

    def _send(self, packet):
        self._socket.sendall(json.dumps(packet, allow_nan=False, separators=(',', ':')).encode())

    @property
    def fault(self):
        with self._cv:
            return self._fault

    def latest_state(self):
        with self._cv:
            self._check()
            if self._state is None:
                raise RuntimeError('lowstate unavailable: no sample received')
            return self._state

    def wait_for_state(self, after_tick=None, cancel_event=None):
        with self._cv:
            while True:
                self._check(cancel_event)
                state = self._state
                if state is not None and (after_tick is None or 0 < ((state.tick - after_tick) & 0xffffffff) < 0x80000000):
                    return state
                self._cv.wait(.05)

    def estimate(self, estimator, state, *, calibration=False):
        with self._cv:
            pair = self._calibration if calibration else next((p for p in reversed(self._pairs) if p[0] is state), None)
            if pair is None or pair[0] is not state:
                raise RuntimeError('state and odometry snapshot are no longer paired')
            odom = pair[1]
        estimator.update_odom(odom, timestamp=odom.timestamp_monotonic_s)
        return estimator.estimate(state)

    def arm(self, *, cancel_event=None, progress_callback=None):
        with self._cv:
            self._check(cancel_event)
            self._send({'type': 'arm'})
            previous = None
            while True:
                self._check(cancel_event)
                status = deepcopy(self._status)
                if status != previous:
                    if progress_callback is not None:
                        self._cv.release()
                        try:
                            progress_callback(status)
                        finally:
                            self._cv.acquire()
                    previous = status
                if self._phase == 'policy':
                    if self._calibration is None:
                        raise RuntimeError('native policy ready without R2 calibration snapshot')
                    return
                self._cv.wait(.05)

    def calibration_state(self, estimator):
        with self._cv:
            state = None if self._calibration is None else self._calibration[0]
        return None if state is None else self.estimate(estimator, state, calibration=True)

    def set_command(self, targets, *, cancel_event=None):
        target = self._named(targets)
        with self._write_lock, self._cv:
            self._check(cancel_event)
            while self._phase == 'damping':
                self._check(cancel_event)
                self._cv.wait(.05)
            if self._phase != 'policy':
                raise RuntimeError('native body is not ready for policy commands')
            seq = max(time.time_ns() // 1000, self._last_seq + 1)
            self._last_seq = seq
            cmd = self._cmd_type()
            cmd.q_des = target.tolist()
            cmd.qd_des = [0.] * 29
            cmd.tau_ff = [0.] * 29
            cmd.kp, cmd.kd = self._kp.tolist(), self._kd.tolist()
            cmd.timestamp_us = seq
            self._pending, self._receipt = seq, None
            self._submitted_at = time.monotonic()
            self._submission_count += 1
            payload = cmd.encode()
            while self._receipt is None:
                self._check(cancel_event)
                if self._phase == 'policy':
                    self._lcm.publish('pd_plustau_targets', payload)
                elif self._phase != 'damping':
                    raise RuntimeError('native body left policy phase before the write receipt')
                self._cv.wait(.1)
            sent_at, self.last_write_ms = self._receipt
            self._last_command = dict(zip(MOTOR_NAMES, map(float, target)))
            self._written_seq, self._written_at = seq, sent_at
            self._write_count += 1
            self._pending = None
            return sent_at

    def telemetry_snapshot(self):
        with self._cv:
            state = self._state
            status = deepcopy(self._status)
            native_count = status.get('write_count')
            handoff_state = status.get('handoff_state')
            if self._fault and self._phase in ('starting', 'handoff'):
                handoff_state = 'failed'
            handoff = {'state': handoff_state, 'previous_mode': status.get('previous_mode'),
                       'active_mode': status.get('active_mode'),
                       'release_attempted': status.get('release_attempted'),
                       'released': status.get('released'),
                       'release_to_first_write_ms': status.get('release_to_first_write_ms'),
                       'error': self._fault if handoff_state == 'failed' else None}
            interval = status.get('last_interval_ms') if native_count is not None and native_count > 1 else None
            low_level_timing = {'last_interval_ms': interval,
                                'max_interval_ms': status.get('max_interval_ms') if interval is not None else None,
                                'frequency_hz': 1000.0 / interval if interval is not None and interval > 0 else None}
            damping = {'active': self._phase == 'damping',
                       'write_count': status.get('damping_write_count'),
                       'total_write_failure_count': status.get('write_failure_count')}
            transmitted = None
            q, write_ns = status.get('written_q'), status.get('write_monotonic_ns')
            if q is not None and type(write_ns) is int and write_ns > 0:
                q = _vector(q, 29, 'native written joint position')
                transmitted = {'joint_position': dict(zip(MOTOR_NAMES, map(float, q))),
                               'timestamp_monotonic_s': write_ns * 1e-9}
            return {'phase': self._phase, 'status': status, 'fault': self._fault,
                    'handoff': handoff, 'low_level_timing': low_level_timing, 'damping': damping,
                    'measured': None if state is None else {'timestamp_monotonic_s': state.timestamp, 'tick': state.tick,
                        'joint_position': dict(zip(state.joint_names, map(float, state.joint_position))),
                        'joint_velocity': dict(zip(state.joint_names, map(float, state.joint_velocity)))},
                    'submitted_seq': self._last_seq or None, 'pending_seq': self._pending,
                    'policy_submitted': None if self._submitted_at is None else {'seq': self._last_seq, 'timestamp_monotonic_s': self._submitted_at},
                    'policy_received': deepcopy(self._received),
                    'policy_written': None if self._written_seq is None else {'seq': self._written_seq, 'timestamp_monotonic_s': self._written_at},
                    'remote': deepcopy(self._remote),
                    'transmitted': transmitted,
                    'write_count': native_count, 'write_ms': status.get('write_ms') if native_count else None,
                    'policy_submission_count': self._submission_count,
                    'policy_receipt_count': self._write_count,
                    'policy_write_count': status.get('policy_write_count')}

    def disarm(self):
        self.close()

    def close(self):
        with self._cv:
            if self._closed:
                return
            self._closed = True
            self._cv.notify_all()
            sock, proc = self._socket, self._process
            if sock is not None:
                try:
                    self._send({'type': 'stop'})
                except OSError:
                    pass
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                sock.close()
        if proc is not None:
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        if hasattr(self, '_reader') and self._reader is not threading.current_thread():
            self._reader.join()
        if hasattr(self, '_lcm_reader') and self._lcm_reader is not threading.current_thread():
            self._lcm_reader.join()
