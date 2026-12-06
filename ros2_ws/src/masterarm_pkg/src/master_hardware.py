"""Single CAN I/O scheduler and independent bilateral hardware loop.

The GUI remains a client of this facade. During teleoperation its writes are
rejected; feedback, queries and output are processed without Qt callbacks.
"""
from collections import deque
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeoutError
import copy
import math
import queue
import struct
import threading
import time

from teleop_core.control import Coordinates, vector, clamp, source_age


class PositionDecoder:
    def __init__(self):
        self.raw = [0.]*6
        self.times = [-math.inf]*6
        self.faults = [0]*6

    def update(self, frame, now):
        data, can_id = frame['data'], frame['id']
        if not data:
            return
        joint, q = None, None
        if can_id == 0x146:
            if data[0] == 0x94 and len(data) == 8:
                joint, q = 5, math.radians(int.from_bytes(bytes(data[4:8]), 'little')*.01)
                q = (q+math.pi) % (2*math.pi)-math.pi
            elif data[0] in (0x9A, 0x9B) and len(data) == 8:
                self.faults[5] = data[7]
        elif can_id == 5:
            if data[0] in (0xA3, 0xA4) and len(data) >= 7:
                offset = 1 if data[0] == 0xA3 else 6
                if len(data) >= offset+2:
                    joint, q = 4, int.from_bytes(bytes(data[offset:offset+2]), 'little')*2*math.pi/16384
                    q = (q+math.pi) % (2*math.pi)-math.pi
            elif data[0] == 0xAE and len(data) == 8:
                self.faults[4] = data[7]
            elif len(data) == 8 and data[0] not in (0xAF, 0xCF):
                joint, q = 4, int.from_bytes(bytes(data[0:2]), 'big')/65535.*191.-95.5
        elif len(data) == 8 and data[2] == 0x33 and 1 <= data[0] <= 4:
            if data[3] == 0x50:
                joint, q = data[0]-1, struct.unpack('<f', bytes(data[4:8]))[0]
        elif len(data) == 8 and 1 <= (data[0] & 15) <= 4:
            # Register 0x50 remains the authoritative full-range position source.
            self.faults[(data[0] & 15)-1] = max(0, (data[0] >> 4)-1)
        if joint is not None and math.isfinite(q):
            self.raw[joint], self.times[joint] = q, now


def mit_frame(position, velocity, kp, kd, torque, position_range=12.5):
    def uint(x, lo, hi, bits):
        if not math.isfinite(x):
            raise ValueError('non-finite motor command')
        return int((clamp(x, lo, hi)-lo)*((1 << bits)-1)/(hi-lo))
    p = uint(position, -position_range, position_range, 16)
    v, k = uint(velocity, -45., 45., 12), uint(kp, 0., 500., 12)
    d, t = uint(kd, 0., 5., 12), uint(torque, -18., 18., 12)
    return [p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (k >> 8),
            k & 255, d >> 4, ((d & 15) << 4) | (t >> 8), t & 255]


class GravityModel:
    def __init__(self, urdf):
        import pinocchio as pin
        self.pin = pin
        self.model = pin.buildModelFromUrdf(urdf)
        self.data = self.model.createData()

    def compute(self, q):
        import numpy as np
        values = np.zeros(self.model.nq)
        values[:min(len(q), len(values))] = q[:len(values)]
        return self.pin.computeGeneralizedGravity(self.model, self.data, values)


class ScheduledCANController:
    _CALL_TIMEOUT = 2.

    def __init__(self, backend=None):
        if backend is None:
            from can_controller import CANController
            backend = CANController()
        self.backend = backend
        self.decoder = PositionDecoder()
        self._lock = threading.RLock()
        self._tasks = queue.Queue(maxsize=128)
        self._rx = [deque(maxlen=1000), deque(maxlen=1000)]
        self._running = True
        self.owned = False
        # Local gravity supports single-joint teleop without claiming the
        # bilateral force-feedback session. JointSample.control_claimed remains
        # false, so the single-joint reader can consume these measurements.
        self.gravity_active = False
        self.reason = 'manual mode'
        self._lease = -math.inf
        self._claim_wall = 0.
        self._torque = [0.]*5
        self._session = ''
        self._stop_pending = False
        self._sequence = 0
        self._last_q = [0.]*6
        self._velocity = [0.]*6
        self._last_sample_times = [-math.inf]*6
        self.config = None
        self.gravity = None
        self.publish_sample = None
        self._last_output = [0.]*5
        self._thread = threading.Thread(target=self._run, name='master-can-control', daemon=True)
        self._thread.start()

    @property
    def device_opened(self):
        return self.backend.device_opened

    @property
    def channels_init(self):
        return self.backend.channels_init

    @property
    def backend_name(self):
        return self.backend.backend_name

    @property
    def last_error(self):
        return getattr(self.backend, 'last_error', '') or self.reason

    def _call(self, method, *args, **kwargs):
        future = Future()
        self._tasks.put((method, args, kwargs, future), timeout=.5)
        try:
            return future.result(timeout=self._CALL_TIMEOUT)
        except FutureTimeoutError:
            if future.done():
                return future.result()
            cancelled = future.cancel()
            detail = ('请求已取消。' if cancelled else
                      '设备操作仍可能在后台结束，请关闭并重新打开设备后重试。')
            raise RuntimeError(
                f'CAN 操作 {method} 等待超过 {self._CALL_TIMEOUT:g} 秒。'
                f'{detail} 请检查 USB 连接和设备是否被其他程序占用。'
            ) from None

    def scan_devices(self):
        return self._call('scan_devices')

    def open_device(self):
        return self._call('open_device')

    def init_can(self, *args):
        return self._call('init_can', *args)

    def send_frame(self, *args, **kwargs):
        if self.owned or self.gravity_active:
            return False
        return self._call('send_frame', *args, **kwargs)

    def receive_frames(self, channel, max_frames=2500, timeout=0):
        del timeout
        with self._lock:
            result = []
            while self._rx[channel] and len(result) < max_frames:
                result.append(self._rx[channel].popleft())
            return result

    def close_device(self):
        self.release('device closed')
        return self._call('close_device')

    def shutdown(self):
        self.release('application shutdown')
        if self.device_opened:
            self.close_device()
        self._running = False
        self._thread.join(timeout=2.)

    def configure(self, config, gravity_urdf):
        with self._lock:
            if self.owned or self.gravity_active:
                return False
            if self.gravity is None:
                self.gravity = GravityModel(gravity_urdf)
            self.config = copy.deepcopy(config)
        return True

    def snapshot(self):
        with self._lock:
            if self.config is None:
                return None
            coordinates = Coordinates(tuple(self.config['scale']), tuple(self.config['offset']))
            q = coordinates.model(self.decoder.raw)
            # Same 2*pi-equivalent branch selection as the GUI model coordinates.
            q = list(q)
            for i, (lo, hi) in enumerate(zip(self.config['lower'], self.config['upper'])):
                low_turn = math.ceil((lo-q[i])/(2*math.pi))
                high_turn = math.floor((hi-q[i])/(2*math.pi))
                if low_turn <= high_turn:
                    turns = max(low_turn, min(high_turn, 0))
                    q[i] += turns*2*math.pi
            return tuple(q), tuple(self.decoder.times), tuple(self.decoder.faults)

    def claim(self):
        with self._lock:
            sample = self.snapshot()
            now = time.monotonic()
            if self.owned or self.gravity_active:
                return False, 'hardware already claimed'
            if not self.device_opened or not self.config or not self.config['calibrated']:
                return False, 'open CAN and calibrate master first'
            if not sample or any(now-t > .1 for t in sample[1][:5]) or any(sample[2][:5]):
                return False, 'five fresh fault-free master positions required'
            if any(not lo <= x <= hi for x, lo, hi in
                   zip(sample[0][:5], self.config['lower'][:5], self.config['upper'][:5])):
                return False, 'master position outside calibrated model limits'
            if any(not self.channels_init[ch] for ch in self.config['channels'][:5]):
                return False, 'master CAN channels not initialized'
            self.owned, self._lease = True, now+1.1
            self._claim_wall = time.time()
            self._torque, self._last_output = [0.]*5, [0.]*5
            self._session, self._sequence = '', 0
            self.reason = 'claimed; waiting for session output'
            self._last_q = list(sample[0])
            self._last_sample_times = list(sample[1])
            return True, self.reason

    def start_local_gravity(self, initial_output=None):
        """One native writer; no network torque or network output lease."""
        with self._lock:
            if self.gravity_active:
                return True, 'local gravity compensation already active'
            if self.owned or not self.device_opened or not self.config or not self.config['calibrated']:
                return False, 'open CAN, calibrate and enable master MIT first'
            sample = self.snapshot()
            now = time.monotonic()
            if not sample or any(now-t > .1 for t in sample[1][:5]) or any(sample[2][:5]):
                return False, 'five fresh fault-free master positions required for gravity support'
            if any(not self.channels_init[ch] for ch in self.config['channels'][:5]):
                return False, 'master CAN channels not initialized'
            if any(not lo <= q <= hi for q, lo, hi in
                   zip(sample[0][:5], self.config['lower'][:5], self.config['upper'][:5])):
                return False, 'master position outside calibrated model limits'
            output = vector(initial_output, 5) if initial_output is not None else [0.]*5
            self._last_output = [clamp(q, -limit, limit) for q, limit in zip(output, self.config['total_limit'])]
            self._torque, self._session = [0.]*5, ''
            self._last_q, self._last_sample_times = list(sample[0]), list(sample[1])
            self.gravity_active = True
            self.reason = 'local gravity compensation'
            return True, self.reason

    def release(self, reason='released'):
        with self._lock:
            if self.owned or self.gravity_active:
                self._stop_pending = True
            self.owned = False
            self.gravity_active = False
            self._session = ''
            self._torque, self._last_output = [0.]*5, [0.]*5
            self.reason = reason

    def set_torque(self, sid, sequence, stamp, torque, active):
        with self._lock:
            if not self.owned:
                return
            if stamp < self._claim_wall:
                return
            source_age(stamp, time.time())
            if not active:
                self.release('operator stopped')
                return
            source_age(stamp, time.time())
            values = vector(torque, 5)
            if not sid or (self._session and sid != self._session) or sequence <= self._sequence:
                raise ValueError('invalid local torque session/sequence')
            self._session, self._sequence = sid, sequence
            self._torque = list(values)
            self._lease = time.monotonic()-max(0., time.time()-stamp)

    def _stop_motors(self):
        # Explicit native disable; unlike merely stopping host transmissions.
        if not self.config:
            return
        for i, ch in enumerate(self.config['channels'][:5]):
            if not self.channels_init[ch]:
                continue
            can_id = i+1
            data = [255]*7+[0xFD] if i < 4 else [0xCF]
            self.backend.send_frame(ch, can_id, data, send_type=1)

    def _tick(self, now, dt):
        with self._lock:
            sample = self.snapshot()
            if not sample:
                return
            q, times, faults = sample
            for i in range(6):
                if times[i] > self._last_sample_times[i] and math.isfinite(self._last_sample_times[i]):
                    elapsed = times[i]-self._last_sample_times[i]
                    self._velocity[i] = (q[i]-self._last_q[i])/elapsed
                self._last_q[i], self._last_sample_times[i] = q[i], times[i]
            if self.publish_sample:
                self.publish_sample(q, times, faults)
            if not self.owned and not self.gravity_active:
                return
            if any(now-t > .1 for t in times[:5]) or any(faults[:5]):
                self.release('master measurement timeout/fault')
                return
            if self.owned and now-self._lease > .1:
                # No stale network force survives the local output lease.
                self.release('local torque lease expired')
                return
            cfg = self.config
            raw_tau = (Coordinates(tuple(cfg['scale']), tuple(cfg['offset'])).driver_torque(self._torque+[0.])
                       if self.owned else [0.]*6)
            g = self.gravity.compute(q)
            if any(not math.isfinite(float(value)) for value in g):
                self.release('gravity model produced nonfinite torque')
                return
            for i in range(5):
                if self.gravity_active and not cfg['lower'][i] <= q[i] <= cfg['upper'][i]:
                    self.release('master position outside calibrated model limits')
                    return
                tau_g = float(g[i])*cfg['gravity_gain'][i]*cfg['scale'][i] if i in (1, 2, 3) else 0.
                wanted = clamp(raw_tau[i]+tau_g, -cfg['total_limit'][i], cfg['total_limit'][i])
                self._last_output[i] += clamp(wanted-self._last_output[i],
                                             -cfg['total_slew'][i]*dt, cfg['total_slew'][i]*dt)
                can_id = i+1 if i < 4 else 0x405
                data = mit_frame(self.decoder.raw[i], 0., 0., cfg['kd'][i],
                                 self._last_output[i], 12.5 if i < 4 else 95.5)
                sent = self.backend.send_frame(cfg['channels'][i], can_id, data, send_type=1)
                if not sent:
                    self.release('CAN transmit failed')
                    return

    def _run(self):
        last, deadline = time.monotonic(), time.monotonic()
        while self._running:
            try:
                with self._lock:
                    if self._stop_pending:
                        self._stop_motors()
                        self._stop_pending = False
                # Finite work per cycle: UI requests cannot starve feedback/control.
                for _ in range(16):
                    try:
                        method, args, kwargs, future = self._tasks.get_nowait()
                    except queue.Empty:
                        break
                    if not future.set_running_or_notify_cancel():
                        continue
                    try:
                        if method == 'send_frame' and (self.owned or self.gravity_active):
                            result = False
                        else:
                            result = getattr(self.backend, method)(*args, **kwargs)
                        future.set_result(result)
                    except Exception as exc:
                        future.set_exception(exc)
                if self.device_opened:
                    for ch, initialized in enumerate(self.channels_init):
                        if not initialized:
                            continue
                        for frame in self.backend.receive_frames(ch, max_frames=100, timeout=0):
                            frame = dict(frame)
                            frame['host_rx_mono_ns'] = time.monotonic_ns()
                            with self._lock:
                                self.decoder.update(frame, frame['host_rx_mono_ns']*1e-9)
                                self._rx[ch].append(frame)
                    now = time.monotonic()
                    if now >= deadline:
                        dt = min(.1, now-last)
                        self._tick(now, dt)
                        if self.owned or self.gravity_active:
                            for i in range(4):
                                self.backend.send_frame(self.config['channels'][i], 0x7FF,
                                                        [i+1, 0, 0x33, 0x50, 0, 0, 0, 0], send_type=1)
                            self.backend.send_frame(self.config['channels'][4], 5, [0xA4], send_type=1)
                        last, deadline = now, now+.02
            except Exception as exc:
                self.reason = str(exc)
                try:
                    self.release('control worker: '+str(exc))
                except Exception:
                    self.owned = False
                    self.gravity_active = False
            time.sleep(.001)
