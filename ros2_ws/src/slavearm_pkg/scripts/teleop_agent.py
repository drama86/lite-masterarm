#!/usr/bin/env python3
"""Headless Jetson endpoint. Startup is idle: no CAN socket and no motion."""
import json
import fcntl
import os
from pathlib import Path
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.srv import ChangeState
from std_msgs.msg import String
from teleop_interfaces.msg import TeleopAgentStatus, JointSample
from teleop_interfaces.srv import ControlTeleopAgent, ManageTeleop
from teleop_core.agent_protocol import STATUS_TOPIC, CONTROL_SERVICE, HEARTBEAT_TOPIC, decode_object
from teleop_core.ros_support import stream_qos, transport_age
from slavearm_runtime.agent_supervisor import Supervisor
from slavearm_runtime.entry_config import load_full
from slavearm_runtime.agent_config import full_values, save_full
import yaml


class TeleopAgent(Node):
    def __init__(self):
        super().__init__('teleop_agent')
        self.instance_lock = open('/tmp/masterarm-teleop-agent.lock', 'a')
        fcntl.flock(self.instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.declare_parameter('config', str(Path(get_package_share_directory('slavearm_pkg'))/'config/teleop_test.yaml'))
        self.saved_config = Path(os.environ.get('XDG_CONFIG_HOME', str(Path.home()/'.config')))/'masterarm/agent/teleop_test.yaml'
        self.config = str(self.saved_config) if self.saved_config.is_file() else self.get_parameter('config').value
        root = Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state')))/'masterarm/agent'
        self.supervisor = Supervisor(root)
        self.lock = threading.RLock()
        self.diagnostics, self.sample = {}, None
        self.responses = {}
        self.last_sequence = {}
        self.full_work = None
        self.raw_positions = {}
        group = ReentrantCallbackGroup()
        self.publisher = self.create_publisher(TeleopAgentStatus, STATUS_TOPIC, 1)
        self.create_service(ControlTeleopAgent, CONTROL_SERVICE, self.control, callback_group=group)
        self.create_subscription(String, HEARTBEAT_TOPIC, self.heartbeat, 10, callback_group=group)
        self.lifecycle = self.create_client(ChangeState, '/left_arm/manipulator_driver/change_state', callback_group=group)
        self.session_client = self.create_client(ManageTeleop, '/teleop/left_arm/session', callback_group=group)
        self.create_subscription(JointSample, '/left_arm/hal/manipulator/samples', self.feedback, stream_qos())
        from slavearm_pkg.msg import CanFrameManipulator
        self.create_subscription(CanFrameManipulator, '/hal/can_rx', self.raw_feedback, 200)
        self.create_timer(.05, self.tick)
        self.create_timer(2., self.check)
        self.check()

    def heartbeat(self, msg):
        with self.lock:
            try:
                self.supervisor.heartbeat(msg.data)
            except (ValueError, TypeError):
                pass

    def raw_feedback(self, msg):
        if msg.dlc == 5 and msg.data[0] == 8:
            self.raw_positions[msg.can_id] = time.monotonic()

    def feedback(self, msg):
        try:
            age = transport_age(msg.stamp)
            self.sample = dict(names=list(msg.names), positions=list(msg.positions), valid=list(msg.valid),
                               ages=[age*1000+a for a in msg.sample_age_ms], faults=list(msg.faults), at=time.monotonic())
        except ValueError:
            self.sample = None

    def check(self):
        try:
            full = load_full(self.config)
            link = json.loads(subprocess.check_output(
                ['ip', '-details', '-json', 'link', 'show', full['can_interface']], timeout=1))[0]
            can = link.get('linkinfo', {}).get('info_data', {})
            gpio = {name: subprocess.run(['systemctl', 'is-active', '--quiet', name], timeout=1).returncode == 0
                    for name in ('masterarm-can1-irq.service', 'masterarm-can1-transceiver.service')}
            with open(full['config']) as stream:
                calibrated = bool(yaml.safe_load(stream)['ad10_teleop']['ros__parameters']['hardware_calibrated'])
            with open(full['left_params']) as stream:
                ids = yaml.safe_load(stream)['/left_arm/manipulator_driver']['ros__parameters']['motor_can_ids']
            result = dict(can_interface=full['can_interface'], up='UP' in link.get('flags', []),
                          bitrate=can.get('bittiming', {}).get('bitrate'), can_state=can.get('state'),
                          ctrlmode=can.get('ctrlmode', []), gpio=gpio,
                          full_calibrated=calibrated, full_ids=ids, full_parameters=full_values(self.config), config=self.config)
            external = []
            with self.lock:
                owned_group = self.supervisor.process.pid if self.supervisor.process else None
            for cmdline in Path('/proc').glob('[0-9]*/cmdline'):
                try:
                    names = {Path(arg.decode(errors='replace')).name for arg in cmdline.read_bytes().split(b'\0')[:3] if arg}
                    if (names & {'teleop_test.py', 'check_single_joint_teleop.py', 'can_manager', 'manipulator_driver'}
                            and os.getpgid(int(cmdline.parent.name)) != owned_group):
                        external.append(dict(pid=int(cmdline.parent.name), programs=sorted(names)))
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    pass
            result['external_controllers'] = external
            result['ready'] = (result['up'] and result['bitrate'] == 1000000 and
                               result['can_state'] == 'ERROR-ACTIVE' and not result['ctrlmode'] and
                               not external and
                               (full['can_interface'] != 'can1' or all(gpio.values())))
        except Exception as exc:
            result = dict(ready=False, error=str(exc))
        with self.lock:
            self.diagnostics = result

    def transition(self, transition, generation):
        # This runs on a worker, so STOP and heartbeat callbacks stay responsive.
        deadline = time.monotonic()+8
        while not (self.lifecycle.service_is_ready() and self.session_client.service_is_ready()):
            with self.lock:
                if generation != self.supervisor.generation:
                    return False
            if time.monotonic() > deadline:
                raise ValueError('从臂生命周期服务未就绪')
            time.sleep(.05)
        with self.lock:
            if generation != self.supervisor.generation or self.supervisor.stop_at is not None:
                return False
            req = ChangeState.Request()
            req.transition.id = transition
            future = self.lifecycle.call_async(req)
        while not future.done():
            with self.lock:
                if generation != self.supervisor.generation:
                    return False
            if time.monotonic() > deadline:
                raise ValueError('生命周期请求超时，结果未确认')
            time.sleep(.01)
        if not future.result().success:
            raise ValueError('生命周期转换被驱动拒绝，请检查电机反馈和日志')
        return True

    def full_transition(self, transition, generation):
        try:
            if self.transition(transition, generation):
                with self.lock:
                    if generation == self.supervisor.generation:
                        self.supervisor.state = 'FULL_INACTIVE' if transition == 1 else 'FULL_ACTIVE'
                        self.supervisor.reason = '配置完成；未激活' if transition == 1 else '激活完成；请在上位机对齐参考'
        except Exception as exc:
            with self.lock:
                if generation == self.supervisor.generation:
                    self.supervisor.stop(str(exc), fault=True)
        finally:
            with self.lock:
                if self.full_work == generation:
                    self.full_work = None

    def control(self, req, res):
        try:
            if not req.request_id or len(req.request_id) > 128 or len(req.settings_json) > 8192:
                raise ValueError('invalid request')
            key = (req.client_id, req.request_id)
            with self.lock:
                if key in self.responses:
                    saved_op, saved_settings, saved = self.responses[key]
                    if (saved_op, saved_settings) != (req.operation, req.settings_json):
                        raise ValueError('request ID reused with different content')
                    res.success, res.message, res.result_json = saved
                    return res
                op = req.operation
                if not req.client_id or len(req.client_id) > 128 or not req.sequence:
                    raise ValueError('invalid client ID or sequence')
                if req.sequence <= self.last_sequence.get(req.client_id, 0):
                    raise ValueError('过期请求已取消；停止后的旧启动请求不会执行')
                if len(self.last_sequence) >= 256 and req.client_id not in self.last_sequence:
                    raise ValueError('客户端数量超过上限，请重启空闲管理服务')
                self.last_sequence[req.client_id] = req.sequence
                settings = decode_object(req.settings_json)
                s = self.supervisor
                if op == 'stop':
                    if self.diagnostics.get('external_controllers') and not s.busy:
                        raise ValueError('检测到独立终端启动的旧入口，本服务不接管它；请在原终端 Ctrl+C 停止')
                    s.stop()
                elif op in ('connect', 'check'):
                    if settings:
                        raise ValueError('此操作不接受参数')
                    if op == 'check':
                        threading.Thread(target=self.check, daemon=True).start()
                elif op == 'restart_can':
                    s.authorize(req.client_id)
                    if settings or s.busy:
                        raise ValueError('请先停止当前任务，再重新初始化 CAN')
                    # The installer grants only this fixed, root-owned unit.
                    # The bench lock also excludes independently launched CLI tests.
                    with open('/tmp/masterarm-single-joint-can1.lock', 'a') as lock:
                        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        for comm in Path('/proc').glob('[0-9]*/comm'):
                            try:
                                if comm.read_text().strip() in ('can_manager', 'manipulator_dri'):
                                    raise ValueError('发现独立运行的 CAN 驱动，请先停止旧入口')
                            except (FileNotFoundError, PermissionError):
                                pass
                        completed = subprocess.run(['sudo', '-n', '/usr/bin/systemctl', 'restart',
                                                    'masterarm-can1-link.service'], capture_output=True, text=True, timeout=3)
                        if completed.returncode:
                            raise ValueError('CAN 初始化失败，请先完成一次性服务安装：'+completed.stderr.strip())
                    self.check()
                    s.reason = 'can1 已重新初始化为正常 1M 模式；未发送电机指令'
                elif op == 'save_full_config':
                    s.authorize(req.client_id)
                    if s.busy:
                        raise ValueError('请先停止，再保存整臂配置')
                    self.config = save_full(self.config, self.saved_config, settings)
                    self.diagnostics['full_parameters'] = full_values(self.config)
                    self.diagnostics['full_calibrated'] = settings['hardware_calibrated']
                    self.diagnostics['config'] = self.config
                    s.reason = '整臂配置已保存；下一次准备整臂时生效'
                elif op == 'reset':
                    s.reset(req.client_id)
                elif op == 'prepare_full':
                    s.authorize(req.client_id)
                    if not self.diagnostics.get('ready'):
                        raise ValueError('CAN 未通过检查：需要正常 1M 模式和 GPIO 服务；请检查诊断')
                    if self.full_work is not None:
                        raise ValueError('等待上一次生命周期操作结束')
                    if settings:
                        raise ValueError('整臂参数取自 Jetson 已安装配置，不接受远程文件路径')
                    values = load_full(self.config)
                    if values['can_interface'] != self.diagnostics['can_interface']:
                        raise ValueError('整臂 CAN 接口必须与服务端部署配置一致')
                    command = ['ros2', 'launch', 'slavearm_pkg', 'ad10_teleop.launch.py',
                               *[f'{key}:={value}' for key, value in values.items()]]
                    self.raw_positions = {}
                    self.sample = None
                    generation = s.start(req.client_id, values, command)
                    self.full_work = generation
                    threading.Thread(target=self.full_transition, args=(1, generation), daemon=True).start()
                elif op == 'activate_full':
                    s.authorize(req.client_id)
                    if settings or s.mode != 'full_arm' or s.state != 'FULL_INACTIVE' or self.full_work is not None:
                        raise ValueError('请先完成整臂配置，等待当前操作结束')
                    if not self.diagnostics.get('full_calibrated'):
                        raise ValueError('整臂标定尚未验证（hardware_calibrated=false），禁止激活')
                    now = time.monotonic()
                    if not all(0 <= now-self.raw_positions.get(mid, -1e9) < .1 for mid in self.diagnostics['full_ids']):
                        raise ValueError('整臂五个 ID 必须全部有 100 ms 内的真实位置回包')
                    self.full_work = s.generation
                    threading.Thread(target=self.full_transition, args=(3, s.generation), daemon=True).start()
                else:
                    raise ValueError('unsupported operation')
                res.success, res.message = True, s.reason if op not in ('check', 'connect') else 'Jetson 管理服务已连接'
                res.result_json = json.dumps(dict(server_id=s.server_id, diagnostics=self.diagnostics))
                self.responses[key] = (op, req.settings_json, (res.success, res.message, res.result_json))
                if len(self.responses) > 256:
                    del self.responses[next(iter(self.responses))]
        except Exception as exc:
            res.success, res.message, res.result_json = False, str(exc), '{}'
        return res

    def tick(self):
        with self.lock:
            self.supervisor.tick()
            status = self.supervisor.snapshot()
            status['telemetry']['process_log'] = status['log_path']
            if self.supervisor.mode == 'full_arm' and self.sample:
                sample = dict(self.sample)
                age = (time.monotonic()-sample.pop('at'))*1000
                sample['ages'] = [a+age for a in sample['ages']]
                status['telemetry']['full_sample'] = sample
            msg = TeleopAgentStatus()
            msg.stamp = self.get_clock().now().to_msg()
            for key in ('server_id', 'owner_id', 'mode', 'state', 'busy', 'reason'):
                setattr(msg, key, status[key])
            msg.settings_json = json.dumps(status['settings'], allow_nan=False)
            msg.diagnostics_json = json.dumps(self.diagnostics, allow_nan=False)
            msg.telemetry_json = json.dumps(status['telemetry'], allow_nan=False)
        self.publisher.publish(msg)

    def close(self):
        with self.lock:
            self.supervisor.stop('Jetson 管理服务正在关闭')
        deadline = time.monotonic()+3
        while self.supervisor.process is not None and time.monotonic() < deadline:
            with self.lock:
                self.supervisor.tick()
            time.sleep(.02)
        self.instance_lock.close()


def main():
    rclpy.init()
    node = TeleopAgent()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
