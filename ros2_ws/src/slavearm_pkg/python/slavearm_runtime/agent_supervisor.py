"""Own only processes started by the headless agent; never run shell input."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
from teleop_core.agent_protocol import ACTIVE_STATES, OperatorLease


class Supervisor:
    def __init__(self, root, popen=subprocess.Popen, clock=time.monotonic):
        self.root, self.popen, self.clock = Path(root), popen, clock
        self.server_id = uuid.uuid4().hex
        self.process = None
        self.state, self.mode, self.reason = 'IDLE', 'full_arm', '等待上位机连接'
        self.owner, self.lease = '', None
        self.settings, self.telemetry = {}, {}
        self.folder, self.output = None, None
        self.stop_at, self.stop_fault, self.forced = None, False, False
        self.generation = 0

    @property
    def busy(self):
        return self.process is not None or self.state in ACTIVE_STATES

    def authorize(self, owner):
        if not owner or len(owner) > 128:
            raise ValueError('invalid client ID')
        if self.busy and owner != self.owner:
            raise ValueError('另一上位机正在使用从臂，请先停止')

    def start(self, owner, settings, command):
        self.authorize(owner)
        if self.busy:
            raise ValueError('请先停止当前任务，再开始新任务')
        if self.state == 'FAULT':
            raise ValueError('请先复位故障；复位不会启动电机')
        self.root.mkdir(parents=True, exist_ok=True)
        self.folder = self.root/(time.strftime('%Y%m%d_%H%M%S')+'-'+uuid.uuid4().hex[:8])
        self.folder.mkdir()
        self.output = (self.folder/'process.log').open('w')
        try:
            self.process = self.popen(command, stdout=self.output, stderr=subprocess.STDOUT,
                                      start_new_session=True)
        except Exception:
            self.output.close()
            self.output = None
            raise
        self.owner, self.settings = owner, dict(settings)
        self.lease = OperatorLease(owner, self.server_id, self.clock())
        self.state = 'FULL_STARTING'
        self.reason = '已接受启动，等待反馈确认'
        self.telemetry = {}
        self.stop_at, self.stop_fault, self.forced = None, False, False
        self.generation += 1
        return self.generation

    def heartbeat(self, payload):
        if self.lease:
            self.lease.receive(payload, self.clock())

    def stop(self, reason='上位机请求停止', fault=False):
        self.generation += 1  # Cancel pending lifecycle transitions before signalling.
        if self.process is None:
            if self.state != 'FAULT':
                self.state = 'STOPPED'
            self.reason = reason
            return
        if self.stop_at is None:
            self.reason, self.stop_fault = reason, fault
            self.stop_at = self.clock()
            self.state = 'STOPPING'
            try:
                os.killpg(self.process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

    def reset(self, owner):
        self.authorize(owner)
        if self.busy:
            raise ValueError('停止尚未确认，请等待进程退出')
        self.state, self.reason = 'IDLE', '已复位；未启动、未使能电机'
        self.telemetry = {}

    def tick(self):
        if self.process is None:
            return
        now = self.clock()
        if self.lease and self.lease.expired(now) and self.stop_at is None:
            self.stop('上位机心跳超过 500 ms；停止输出', fault=True)
        if self.stop_at is not None and now-self.stop_at > 2 and not self.forced and self.process.poll() is None:
            self.forced = self.stop_fault = True
            self.reason += '；进程未及时退出，已强制结束，保持位置未确认'
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        code = self.process.poll()
        if code is None:
            return
        if self.stop_at is not None:
            self.state = 'FAULT' if self.stop_fault else 'STOPPED'
        else:
            self.state = 'FAULT'
            self.reason = f'进程意外退出，退出码 {code}，查看 process.log'
        self.telemetry['exit_code'] = code
        self.telemetry['process_tail'] = (self.folder/'process.log').read_text(errors='replace')[-4000:]
        self.process = None
        self.lease = None
        if self.output:
            self.output.close()
            self.output = None

    def snapshot(self):
        return dict(server_id=self.server_id, owner_id=self.owner, mode=self.mode, state=self.state,
                    busy=self.busy, reason=self.reason, settings=dict(self.settings), telemetry=dict(self.telemetry),
                    log_path=str(self.folder or ''))
