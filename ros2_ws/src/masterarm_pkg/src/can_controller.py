import os
import socket
import subprocess
from abc import ABC
from abc import abstractmethod


def _frame_dict(
        *,
        can_id,
        data,
        channel,
        timestamp=None,
        remote_flag=0,
        extern_flag=0,
        send_type=0):
    return {
        'id': int(can_id),
        'data': list(data),
        'data_len': len(data),
        'timestamp': timestamp,
        'remote_flag': int(remote_flag),
        'extern_flag': int(extern_flag),
        'send_type': int(send_type),
        'channel': channel + 1,
    }


class CANBackend(ABC):
    """Abstract backend that normalizes different CAN transports."""

    backend_name = 'unknown'

    def __init__(self):
        self.device_opened = False
        self.channels_init = [False, False]

    @abstractmethod
    def scan_devices(self):
        raise NotImplementedError

    @abstractmethod
    def open_device(self):
        raise NotImplementedError

    @abstractmethod
    def init_channel(self, channel, baudrate_kbps=1000, mode=0):
        raise NotImplementedError

    @abstractmethod
    def send_frame(
            self,
            channel,
            can_id,
            data,
            send_type=1,
            remote_flag=0,
            extern_flag=0):
        raise NotImplementedError

    @abstractmethod
    def receive_frames(self, channel, max_frames=2500, timeout=0):
        raise NotImplementedError

    @abstractmethod
    def close_device(self):
        raise NotImplementedError


class CanalystiiBackend(CANBackend):
    backend_name = 'canalystii'

    def __init__(self):
        super().__init__()
        self.device = None

    @staticmethod
    def _module():
        import canalystii
        return canalystii

    def scan_devices(self):
        canalystii = self._module()
        device = canalystii.CanalystDevice()
        try:
            return ['canalystii:usb-can']
        finally:
            close_fn = getattr(device, 'close', None)
            if callable(close_fn):
                close_fn()

    def open_device(self):
        canalystii = self._module()
        self.device = canalystii.CanalystDevice()
        self.device_opened = True
        return True

    def init_channel(self, channel, baudrate_kbps=1000, mode=0):
        del mode
        bitrate = int(baudrate_kbps) * 1000
        self.device.init(channel, bitrate=bitrate)
        self.channels_init[channel] = True
        return True

    def send_frame(
            self,
            channel,
            can_id,
            data,
            send_type=1,
            remote_flag=0,
            extern_flag=0):
        del send_type
        canalystii = self._module()
        message = canalystii.Message()
        message.can_id = can_id
        message.remote = bool(remote_flag)
        message.extended = bool(extern_flag)
        message.data_len = len(data)
        for index, value in enumerate(data):
            message.data[index] = value
        self.device.send(channel, message)
        return True

    def receive_frames(self, channel, max_frames=2500, timeout=0):
        del timeout
        frames = []
        for message in self.device.receive(channel):
            data = [message.data[index] for index in range(message.data_len)]
            frames.append(_frame_dict(
                can_id=message.can_id,
                data=data,
                channel=channel,
                timestamp=getattr(message, 'timestamp', None),
                remote_flag=1 if message.remote else 0,
                extern_flag=1 if message.extended else 0,
            ))
            if len(frames) >= max_frames:
                break
        return frames

    def close_device(self):
        if self.device is not None:
            for channel in range(2):
                if self.channels_init[channel]:
                    try:
                        self.device.stop(channel)
                    except Exception:
                        pass
            close_fn = getattr(self.device, 'close', None)
            if callable(close_fn):
                try:
                    close_fn()
                except Exception:
                    pass
            self.device = None

        self.device_opened = False
        self.channels_init = [False, False]


class SocketCANBackend(CANBackend):
    backend_name = 'socketcan'

    def __init__(self):
        super().__init__()
        self.buses = [None, None]
        self.interfaces = self._load_interfaces()

    @staticmethod
    def _module():
        import can
        return can

    def _load_interfaces(self):
        configured = os.environ.get('MASTERARM_SOCKETCAN_INTERFACES', '')
        if configured.strip():
            return [name.strip() for name in configured.split(',') if name.strip()]

        interfaces = []
        for _, name in socket.if_nameindex():
            if name.startswith(('can', 'vcan')):
                interfaces.append(name)
        return sorted(interfaces)

    def scan_devices(self):
        self.interfaces = self._load_interfaces()
        return [f'socketcan:{name}' for name in self.interfaces]

    def open_device(self):
        self._module()
        self.interfaces = self._load_interfaces()
        self.device_opened = bool(self.interfaces)
        return self.device_opened

    def _interface_for_channel(self, channel):
        if channel >= len(self.interfaces):
            raise RuntimeError(
                'SocketCAN channel mapping is incomplete. Set '
                'MASTERARM_SOCKETCAN_INTERFACES, for example can0,can1.'
            )
        return self.interfaces[channel]

    def _run_ip(self, *args):
        command = ['ip', *args]
        subprocess.run(command, check=True, capture_output=True, text=True)

    def _maybe_configure_interface(self, interface_name, baudrate_kbps):
        auto_config = os.environ.get(
            'MASTERARM_SOCKETCAN_AUTO_CONFIG', '1').lower() not in ('0', 'false', 'no')
        if not auto_config:
            return

        bitrate = int(baudrate_kbps) * 1000
        try:
            self._run_ip('link', 'set', interface_name, 'down')
        except Exception:
            pass

        self._run_ip(
            'link',
            'set',
            interface_name,
            'type',
            'can',
            'bitrate',
            str(bitrate),
        )
        self._run_ip('link', 'set', interface_name, 'up')

    def init_channel(self, channel, baudrate_kbps=1000, mode=0):
        del mode
        interface_name = self._interface_for_channel(channel)
        self._maybe_configure_interface(interface_name, baudrate_kbps)
        can = self._module()
        self.buses[channel] = can.Bus(
            interface='socketcan',
            channel=interface_name,
        )
        self.channels_init[channel] = True
        return True

    def send_frame(
            self,
            channel,
            can_id,
            data,
            send_type=1,
            remote_flag=0,
            extern_flag=0):
        del send_type
        can = self._module()
        bus = self.buses[channel]
        message = can.Message(
            arbitration_id=can_id,
            data=bytes(data),
            is_extended_id=bool(extern_flag),
            is_remote_frame=bool(remote_flag),
        )
        bus.send(message)
        return True

    def receive_frames(self, channel, max_frames=2500, timeout=0):
        if not self.channels_init[channel]:
            return []

        bus = self.buses[channel]
        timeout_sec = max(float(timeout) / 1000.0, 0.0)
        frames = []
        while len(frames) < max_frames:
            message = bus.recv(timeout=timeout_sec if not frames else 0.0)
            if message is None:
                break

            data = list(message.data[:message.dlc])
            frames.append(_frame_dict(
                can_id=message.arbitration_id,
                data=data,
                channel=channel,
                timestamp=message.timestamp,
                remote_flag=1 if message.is_remote_frame else 0,
                extern_flag=1 if message.is_extended_id else 0,
            ))
        return frames

    def close_device(self):
        for index, bus in enumerate(self.buses):
            if bus is not None:
                try:
                    bus.shutdown()
                except Exception:
                    pass
                self.buses[index] = None

        self.device_opened = False
        self.channels_init = [False, False]


class CANController:
    """
    Unified CAN controller facade.

    Supported Linux backends:
      - `canalystii` USB CAN adapter
      - `socketcan` native Linux CAN interface, suitable for Jetson `can0/can1`

    Selection can be forced with:
      - `MASTERARM_CAN_BACKEND=canalystii`
      - `MASTERARM_CAN_BACKEND=socketcan`
    """

    def __init__(self, backend='auto'):
        self.backend_preference = self._normalize_backend_name(
            os.environ.get('MASTERARM_CAN_BACKEND', backend) or 'auto'
        )
        self.backend = None
        self.backend_name = 'uninitialized'
        self.device_opened = False
        self.channels_init = [False, False]
        self.last_error = ''
        self.last_scan_devices = []

    @staticmethod
    def _normalize_backend_name(name):
        normalized = str(name).strip().lower()
        aliases = {
            'canalyst': 'canalystii',
            'canalyst-ii': 'canalystii',
            'usbcan': 'canalystii',
            'socket_can': 'socketcan',
            'socket-can': 'socketcan',
        }
        return aliases.get(normalized, normalized)

    def _update_state(self):
        if self.backend is None:
            self.backend_name = 'uninitialized'
            self.device_opened = False
            self.channels_init = [False, False]
            return

        self.backend_name = self.backend.backend_name
        self.device_opened = self.backend.device_opened
        self.channels_init = list(self.backend.channels_init)

    def _build_backends(self):
        backends = []
        try:
            backends.append(('canalystii', CanalystiiBackend()))
        except Exception:
            pass

        try:
            backends.append(('socketcan', SocketCANBackend()))
        except Exception:
            pass

        return backends

    def _select_backend(self, require_devices=False):
        if self.backend is not None:
            return self.backend

        discovered = []
        for name, backend in self._build_backends():
            if self.backend_preference not in ('auto', name):
                continue

            try:
                devices = backend.scan_devices()
            except Exception as exc:
                discovered.append((name, backend, [], exc))
                continue

            discovered.append((name, backend, devices, None))
            if devices and (self.backend_preference == name or require_devices):
                self.backend = backend
                self.last_scan_devices = list(devices)
                self._update_state()
                return backend

        if self.backend_preference != 'auto':
            for name, backend, devices, error in discovered:
                if name == self.backend_preference:
                    # If the user explicitly chose a backend, keep that choice even if
                    # the scan phase was flaky; the real open step is more authoritative.
                    self.backend = backend
                    self.last_scan_devices = list(devices)
                    if error is not None:
                        self.last_error = f'{name} scan warning: {error}'
                    self._update_state()
                    return backend
            raise RuntimeError(f'Unsupported CAN backend: {self.backend_preference}')

        for name, backend, devices, error in discovered:
            if error is None:
                self.backend = backend
                self.last_scan_devices = list(devices)
                self._update_state()
                return backend

        raise RuntimeError('No CAN backend available on this system.')

    def scan_devices(self):
        devices = []
        if self.backend_preference == 'auto':
            for _, backend in self._build_backends():
                try:
                    devices.extend(backend.scan_devices())
                except Exception:
                    continue
            self.last_scan_devices = devices
            self.backend_name = 'auto'
            return devices

        backend = self._select_backend(require_devices=False)
        devices = backend.scan_devices()
        self.last_scan_devices = list(devices)
        self._update_state()
        return devices

    def open_device(self):
        try:
            backend = self._select_backend(require_devices=True)
            result = backend.open_device()
            self.last_error = ''
            self._update_state()
            return result
        except Exception as exc:
            self.last_error = str(exc)
            self._update_state()
            print(f"Open device failed: {exc}")
            return False

    def init_can(self, channel, baudrate_kbps=1000, mode=0):
        try:
            if not self.device_opened:
                raise RuntimeError('请先打开设备，再初始化 CAN 通道。')
            backend = self._select_backend(require_devices=True)
            result = backend.init_channel(channel, baudrate_kbps, mode)
            self.last_error = ''
            self._update_state()
            return result
        except Exception as exc:
            self.last_error = str(exc)
            self._update_state()
            print(f"CAN init failed: {exc}")
            return False

    def send_frame(
            self,
            channel,
            can_id,
            data,
            send_type=1,
            remote_flag=0,
            extern_flag=0):
        if channel >= len(self.channels_init) or not self.channels_init[channel]:
            raise RuntimeError(f"CAN{channel + 1} not initialized")
        if len(data) > 8:
            raise ValueError("Data length exceeds 8 bytes")

        result = self.backend.send_frame(
            channel,
            can_id,
            data,
            send_type=send_type,
            remote_flag=remote_flag,
            extern_flag=extern_flag,
        )
        self._update_state()
        return result

    def receive_frames(self, channel, max_frames=2500, timeout=0):
        if channel >= len(self.channels_init) or not self.channels_init[channel]:
            return []

        try:
            frames = self.backend.receive_frames(channel, max_frames, timeout)
            self.last_error = ''
            return frames
        except Exception as exc:
            self.last_error = str(exc)
            return []

    def close_device(self):
        if self.backend is None:
            return

        self.backend.close_device()
        self._update_state()
