"""Dual-host teleoperation page. Other GUI pages do not depend on this widget."""
import json
import math
from pathlib import Path
import sys
import time
import uuid

from PyQt5.QtCore import Qt, QProcess
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QPushButton, QDoubleSpinBox, QTableWidget,
    QTableWidgetItem, QHeaderView, QPlainTextEdit, QSplitter, QAbstractItemView, QCheckBox, QScrollArea)
from teleop_core.agent_protocol import STATE_TEXT, decode_object
from teleop_core.agent_client import RosTransport
from teleop_core.control import SOURCE, DIRECTION, source_age


class TeleopPanel(QWidget):
    def __init__(self, owner, transport=None, *, local_only=False):
        super().__init__()
        self.owner = owner
        self.local_only = local_only
        self.transport = transport
        if self.transport is None and owner.ros_bridge and not local_only:
            self.transport = RosTransport(owner.ros_bridge)
        self.client_id, self.server_id = 'gui-'+uuid.uuid4().hex, ''
        self.connected, self.sequence, self.last_heartbeat = False, 0, -math.inf
        self.pending = {}  # STOP has a separate slot and never waits for other RPCs.
        self.loaded_defaults = False
        self.last_state = None
        self.stop_session = False
        self.stop_requested = False
        self.full_process = QProcess(self)
        self.full_process.setProgram(sys.executable)
        self.full_process.setArguments([str(Path(__file__).with_name('teleop_client.py'))])
        self.full_process.setProcessChannelMode(QProcess.MergedChannels)
        self.full_process.readyReadStandardOutput.connect(self.read_client_log)
        self.connect_at = -math.inf
        self.local_locked = False
        self.full_coordinates = {}
        self._build()

    def _build(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(10)
        title = QLabel('双机遥操作控制台')
        title.setStyleSheet('font-size: 20px; font-weight: bold;')
        layout.addWidget(title)
        links = QGroupBox('连接与设备')
        grid = QGridLayout(links)
        self.pc_label = QLabel('主臂 · 笔记本\n等待主臂实测数据')
        self.jetson_label = QLabel('从臂 · Jetson\n等待管理服务')
        self.pc_label.setWordWrap(True)
        self.jetson_label.setWordWrap(True)
        grid.addWidget(self.pc_label, 0, 0)
        grid.addWidget(self.jetson_label, 0, 1)
        self.connect_button = QPushButton('连接 Jetson')
        self.connect_button.clicked.connect(lambda: self.request('connect'))
        self.disconnect_button = QPushButton('停止并断开')
        self.disconnect_button.clicked.connect(self.disconnect)
        self.check_button = QPushButton('检查从臂通信')
        self.check_button.clicked.connect(lambda: self.request('check'))
        self.restart_can_button = QPushButton('重新初始化从臂 CAN（1M）')
        self.restart_can_button.clicked.connect(lambda: self.request('restart_can'))
        row = QHBoxLayout()
        for widget in (self.connect_button, self.check_button, self.restart_can_button, self.disconnect_button):
            row.addWidget(widget)
        grid.addLayout(row, 1, 0, 1, 2)
        layout.addWidget(links)
        self.state_label = QLabel('未连接；启动上位机不会使能从臂')
        self.state_label.setStyleSheet('font-weight: bold; padding: 8px; background: #edf2f7; color: #243447;')
        self.state_label.setWordWrap(True)
        layout.addWidget(self.state_label)
        if self.local_only:
            self.connect_button.setEnabled(False)
            self.jetson_label.setText('Jetson · 需要双机 DDS 配置')
            self.state_label.setText('当前为本机模式。配置双机 DDS 后重启上位机。')
        self.full_help = QLabel('整臂流程：准备从臂 → 激活从臂 → 对齐参考 → 位置跟随。\n'
                               '需要五个从臂电机的有效反馈及两端已验证的标定。')
        self.full_help.setWordWrap(True)
        self.actions = {}
        controls = QWidget()
        controls_layout = QVBoxLayout(controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        self.full_settings = QGroupBox('整臂坐标和边界（停止后保存，下一次准备时生效）')
        full_layout = QVBoxLayout(self.full_settings)
        self.full_fields = {}
        full_table = QTableWidget(5, 6)
        self.full_table = full_table
        full_table.setHorizontalHeaderLabels(['从臂 ID', '比例', '零偏 °', '下界 °', '上界 °', '速度 °/s'])
        full_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        for i, motor in enumerate((1, 3, 5, 7, 9)):
            item = QTableWidgetItem(str(motor))
            item.setFlags(item.flags() & ~Qt.ItemIsEditable)
            full_table.setItem(i, 0, item)
            for column, key in enumerate(('scale', 'offset', 'lower', 'upper', 'max_velocity'), 1):
                field = QDoubleSpinBox()
                field.setDecimals(3)
                field.setRange(-5700, 5700)
                full_table.setCellWidget(i, column, field)
                self.full_fields.setdefault(key, []).append(field)
        full_layout.addWidget(full_table)
        self.calibrated = QCheckBox('已在实物逐关节核实方向、零位、减速比及机械边界')
        full_layout.addWidget(self.calibrated)
        self.save_full_button = QPushButton('保存整臂配置到 Jetson（不启动电机）')
        self.save_full_button.clicked.connect(lambda: self.request('save_full_config'))
        full_layout.addWidget(self.save_full_button)
        controls_layout.addWidget(self.full_settings)
        controls_layout.addWidget(self.full_help)
        for op, label in [('prepare_full', '① 准备整臂 / 配置驱动'), ('activate_full', '② 激活从臂'),
                          ('align', '③ 对齐主从参考'), ('full_follow', '④ 开始整臂位置跟随'),
                          ('reset', '故障复位')]:
            button = QPushButton(label)
            button.clicked.connect(lambda checked=False, action=op: self.request(action))
            self.actions[op] = button
            controls_layout.addWidget(button)
        self.stop_button = QPushButton('停止跟随 / 取消当前操作')
        self.stop_button.setMinimumHeight(42)
        self.stop_button.setStyleSheet('background: #b93636; color: white; font-weight: bold;')
        self.stop_button.clicked.connect(self.stop)
        help_label = QLabel('停止后需重新准备、激活和对齐。查看状态确认从臂已停止。')
        help_label.setWordWrap(True)
        controls_layout.addWidget(help_label)
        controls_layout.addStretch()
        data_widget = QWidget()
        data_layout = QVBoxLayout(data_widget)
        data_layout.setContentsMargins(0, 0, 0, 0)
        self.table = QTableWidget(5, 7)
        self.table.setHorizontalHeaderLabels(['映射', '主臂 °', '目标 °', '从臂 °', '偏差 °', '反馈 ms', '故障'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setMinimumHeight(170)
        data_layout.addWidget(self.table)
        details_button = QPushButton('显示 / 隐藏诊断和日志路径')
        data_layout.addWidget(details_button)
        self.details = QPlainTextEdit()
        self.details.setReadOnly(True)
        self.details.setMaximumHeight(130)
        self.details.setVisible(False)
        details_button.clicked.connect(lambda: self.details.setVisible(not self.details.isVisible()))
        data_layout.addWidget(self.details)
        self.events = QPlainTextEdit()
        self.events.setReadOnly(True)
        self.events.setMaximumBlockCount(250)
        data_layout.addWidget(self.events)
        split = QSplitter(Qt.Horizontal)
        controls_scroll = QScrollArea()
        controls_scroll.setWidgetResizable(True)
        controls_scroll.setWidget(controls)
        controls_scroll.setMinimumWidth(355)
        split.addWidget(controls_scroll)
        split.addWidget(data_widget)
        split.setStretchFactor(1, 1)
        layout.addWidget(split, 1)
        layout.addWidget(self.stop_button)

    def log(self, text):
        self.events.appendPlainText(time.strftime('%H:%M:%S')+'  '+text)

    def locked(self):
        return self.local_locked

    def preflight(self):
        if self.owner.j2_lock_enabled:
            raise ValueError('请先解除 J2 锁定')
        if self.owner.controller.gravity_active:
            raise ValueError('请先点击“全部停止发送”结束本机重力补偿，再进入整臂流程')
        if self.owner._pending_motor_zero:
            raise ValueError('请等待电机零位回读完成')

    def request(self, operation):
        try:
            if self.local_only:
                raise ValueError('当前为本机模式，请先配置双机 DDS 并重启上位机')
            t = self.transport
            if not t or not t.ready():
                raise ValueError('未发现 Jetson 管理服务，请检查网线、DDS 配置和服务安装')
            if operation != 'connect' and not self.connected:
                raise ValueError('请先连接 Jetson')
            if operation != 'connect' and (time.monotonic()-t.status_at >= 1 or
                    t.status is None or t.status.server_id != self.server_id):
                raise ValueError('Jetson 状态过期，请重新连接')
            if t.duplicate():
                raise ValueError('发现多个 Jetson 管理服务，已禁止启动；请关闭重复实例')
            if self.pending:
                raise ValueError('当前请求尚未确认；可随时点击停止')
            settings = {}
            if operation == 'reset' and t.status.state == 'FULL_ACTIVE':
                self.full_action(4)
                return
            if operation == 'save_full_config':
                if not self.loaded_defaults:
                    raise ValueError('尚未取得 Jetson 配置')
                settings = {key: [field.value() if key == 'scale' else math.radians(field.value())
                                  for field in fields] for key, fields in self.full_fields.items()}
                settings['hardware_calibrated'] = self.calibrated.isChecked()
            if operation in ('prepare_full', 'activate_full', 'align', 'full_follow'):
                self.preflight()
            if operation in ('align', 'full_follow'):
                self.full_action(0 if operation == 'align' else 1)
                return
            future = t.request(operation, self.client_id, settings)
            self.pending[operation] = (future, time.monotonic())
            if operation in ('prepare_full', 'activate_full'):
                self.local_locked = True
            self.log('已发送：'+operation+'；等待 Jetson 确认')
        except Exception as exc:
            self.log(str(exc))

    def full_action(self, operation):
        from teleop_interfaces.srv import ManageTeleop
        bridge = self.owner.ros_bridge
        if not bridge.teleop_client.service_is_ready():
            if operation != ManageTeleop.Request.CREATE:
                return
            if self.full_process.state() == QProcess.NotRunning:
                self.stop_session = False
                self.full_process.start()
                self.log('正在启动笔记本整臂 DDS 客户端；服务就绪后再次点击对齐')
            return
        req = ManageTeleop.Request()
        req.operation, req.owner_id, req.request_id = operation, self.client_id, uuid.uuid4().hex
        future = bridge.teleop_client.call_async(req)
        self.pending['full_'+str(operation)] = (future, time.monotonic())
        if operation in (0, 1):
            self.local_locked = True

    def read_client_log(self):
        data = bytes(self.full_process.readAllStandardOutput()).decode(errors='replace').strip()
        if data:
            self.log(data[-2000:])

    def stop(self):
        self.stop_requested = True
        # Independent of pending requests, status freshness, ownership and mode.
        for future, _ in self.pending.values():
            future.cancel()
        self.pending.clear()
        controller = getattr(self.owner, 'controller', None)
        if controller and controller.owned:
            controller.release('GUI requested teleop stop')
        if self.transport and self.transport.ready():
            self.pending['stop'] = (self.transport.request('stop', self.client_id, {}), time.monotonic())
            self.log('停止已发送；等待从臂进程退出确认')
        else:
            self.log('管理服务不可达；已停止界面心跳，远端租约将在 500 ms 内过期；停止状态未确认')
            self.connected = False
        bridge = getattr(self.owner, 'ros_bridge', None)
        if bridge and bridge.teleop_client.service_is_ready():
            self.full_action(3)
        self.stop_session = True

    def disconnect(self):
        self.stop()
        self.connected = False
        self.server_id = ''
        self.log('已断开操作连接；保留接收状态用于确认停止')

    def _complete(self, now):
        for op, (future, started) in list(self.pending.items()):
            if op not in self.pending:
                continue
            if not future.done() and now-started < 4:
                continue
            del self.pending[op]
            if not future.done():
                future.cancel()
                self.log(op+' 请求超时，结果未知；启动请求不会自动重试')
                if op in ('prepare_full', 'activate_full', 'full_0', 'full_1'):
                    self.stop()
                continue
            try:
                result = future.result()
                self.log(('成功：' if result.success else '拒绝：')+result.message)
                if op == 'connect' and result.success:
                    response = decode_object(result.result_json)
                    self.server_id = response['server_id']
                    self.connected = True
                    self.connect_at = now
                    self.apply_full_defaults(response.get('diagnostics', {}).get('full_parameters', {}))
            except Exception as exc:
                self.log('请求失败：'+str(exc))

    def apply_full_defaults(self, values):
        if not values:
            return
        for key, fields in self.full_fields.items():
            for field, value in zip(fields, values[key]):
                field.setValue(value if key == 'scale' else math.degrees(value))
        self.loaded_defaults = True
        self.calibrated.setChecked(values.get('hardware_calibrated', False))
        for i, motor in enumerate(values.get('ids', [])):
            self.full_table.item(i, 0).setText(str(motor))

    def refresh(self):
        now, t = time.monotonic(), self.transport
        self._complete(now)
        if self.stop_session and 'full_3' not in self.pending:
            self._stop_local_session()
        if not t:
            return
        age = now-t.status_at
        fresh = t.status is not None and 0 <= age < 1 and not t.duplicate()
        master = t.master
        if master and now-t.master_at < .2:
            try:
                age_ms = source_age(master.stamp.sec+master.stamp.nanosec*1e-9, time.time())*1000
                valid = sum(v and 0 <= a+age_ms < 100 for v, a in zip(master.valid, master.sample_age_ms))
                self.pc_label.setText(f'主臂 · 笔记本\n实测反馈：{valid}/6 个关节有效；请在 CAN 配置页检查设备')
            except Exception:
                self.pc_label.setText('主臂反馈格式无效')
        else:
            self.pc_label.setText('主臂 · 笔记本\n未收到有效实测反馈，请打开主臂 CAN')
        if self.connected and now-self.connect_at > .5 and (not fresh or t.status.server_id != self.server_id):
            self.connected = False
            self.log('Jetson 状态过期或服务已重启；停止心跳并请求停止，需要重新连接')
            self.stop()
        if self.connected and fresh and not self.stop_requested and now-self.last_heartbeat >= .1:
            self.sequence += 1
            t.heartbeat(self.client_id, self.server_id, self.sequence)
            self.last_heartbeat = now
        if not fresh:
            self.state_label.setText('Jetson 离线 / 状态过期；从臂停止状态未确认')
            self.jetson_label.setText('从臂 · Jetson\n未收到有效 DDS 状态'+('；发现重复服务' if t.duplicate() else ''))
            self.table.clearContents()
        else:
            msg = t.status
            try:
                diagnostics, telemetry, settings = map(decode_object, (msg.diagnostics_json, msg.telemetry_json, msg.settings_json))
                telemetry['status_age_ms'] = age*1000
                self.full_coordinates = diagnostics.get('full_parameters', {})
            except ValueError as exc:
                self.log('状态解析失败：'+str(exc))
                return
            # Retain the interlock while a start RPC or remote task exists.
            self.local_locked = bool(msg.busy or any(op in self.pending for op in ('prepare_full', 'activate_full', 'full_0', 'full_1', 'stop', 'full_3')))
            if not self.local_locked:
                self.stop_requested = False
            state_key = (msg.state, msg.reason)
            if self.last_state != state_key:
                self.log(STATE_TEXT.get(msg.state, msg.state)+'：'+msg.reason)
                if msg.state == 'FAULT' and telemetry.get('process_tail'):
                    self.log(telemetry['process_tail'])
                self.last_state = state_key
            self.state_label.setText(STATE_TEXT.get(msg.state, msg.state)+' · '+msg.reason)
            if msg.busy and msg.owner_id != self.client_id:
                self.state_label.setText(self.state_label.text()+' · 另一上位机正在操作')
            self.jetson_label.setText(f"从臂 · Jetson · 状态年龄 {age*1000:.0f} ms\n"
                                     f"{diagnostics.get('can_interface', '?')} · {diagnostics.get('bitrate', '?')} bit/s · {diagnostics.get('can_state', '?')} · "
                                     +('检查通过' if diagnostics.get('ready') else '检查未通过'))
            self.show_data(telemetry, now)
            self.details.setPlainText('生效参数：'+json.dumps(settings, ensure_ascii=False)+'\n'
                                 +'诊断：'+json.dumps(diagnostics, ensure_ascii=False)+'\n'
                                 +'Jetson 日志：'+str(telemetry.get('process_log', '')))
        busy = self.local_locked
        self.full_settings.setEnabled(not busy)
        enabled = self.connected and fresh and not self.pending
        if fresh and t.status.busy and t.status.owner_id != self.client_id:
            enabled = False
        for action, button in self.actions.items():
            allowed = enabled
            state = t.status.state if fresh else ''
            if action == 'prepare_full':
                allowed = allowed and not busy and not self.stop_requested
            if action == 'reset':
                allowed = allowed and (not busy or state == 'FULL_ACTIVE')
            if action == 'activate_full':
                allowed = allowed and state == 'FULL_INACTIVE'
            if action in ('align', 'full_follow'):
                allowed = allowed and state == 'FULL_ACTIVE' and not self.stop_requested
            if action == 'full_follow':
                full_status = getattr(self.owner.ros_bridge, 'teleop_status', None)
                full_age = now-getattr(self.owner.ros_bridge, 'teleop_status_at', -math.inf)
                allowed = allowed and bool(full_status and full_age < .5 and full_status.state == 1 and self.owner.controller.owned)
            if action == 'align':
                allowed = allowed and not self.owner.controller.owned
            button.setEnabled(allowed)
        self.check_button.setEnabled(self.connected and fresh and not self.pending)
        self.restart_can_button.setEnabled(enabled and not busy)
        self.connect_button.setEnabled(not self.connected and not self.pending)
        self.save_full_button.setEnabled(enabled and not busy and self.loaded_defaults)
        self.stop_button.setEnabled(True)

    def show_data(self, data, now):
        def number(value):
            return '—' if value is None else f'{value:.2f}' if isinstance(value, (int, float)) else str(value)
        sample = data.get('full_sample', {})
        master = self.transport.master
        coordinates = self.full_coordinates
        for i, motor in enumerate(coordinates.get('ids', (1, 3, 5, 7, 9))):
            source = SOURCE[i]
            sample_age = sample['ages'][i]+data.get('status_age_ms', 0) if i < len(sample.get('ages', [])) else math.inf
            fresh = sample_age < 100 and sample['valid'][i]
            master_q = math.degrees(master.positions[source]) if master and now-self.transport.master_at < .1 and len(master.positions) > source and len(master.valid) > source and master.valid[source] else None
            slave = (coordinates.get('scale', [1.]*5)[i]*sample['positions'][i]+coordinates.get('offset', [0.]*5)[i]) if fresh else None
            target_msg = getattr(self.transport, 'target', None)
            target = None
            if (target_msg and now-getattr(self.transport, 'target_at', -math.inf) < .1 and
                    len(target_msg.positions) > i and len(target_msg.valid) > i and target_msg.valid[i]):
                age = time.time()-(target_msg.stamp.sec+target_msg.stamp.nanosec*1e-9)
                if -.02 <= age < .1:
                    target = target_msg.positions[i]
            values = [f'J{source+1}{"−" if DIRECTION[i] < 0 else "+"} → ID {motor}', master_q,
                      math.degrees(target) if target is not None else None,
                      math.degrees(slave) if slave is not None else None,
                      math.degrees(target-slave) if target is not None and slave is not None else None,
                      sample_age if fresh else None, sample['faults'][i] if fresh else None]
            for column, value in enumerate(values):
                self.table.setItem(i, column, QTableWidgetItem(number(value)))
        status = getattr(self.owner.ros_bridge, 'teleop_status', None)
        stamp = getattr(self.owner.ros_bridge, 'teleop_status_at', -math.inf)
        if status and now-stamp < .5:
            self.state_label.setText(self.state_label.text()+f' · 主臂会话状态 {status.state}：{status.reason}')

    def _stop_local_session(self):
        self.stop_session = False
        if self.full_process.state() != QProcess.NotRunning:
            self.full_process.terminate()

    def shutdown(self):
        if self.local_locked or self.connected or self.pending:
            self.stop()
        self.connected = False
        self._stop_local_session()
        if self.full_process.state() != QProcess.NotRunning:
            if not self.full_process.waitForFinished(500):
                self.full_process.kill()
                self.full_process.waitForFinished(500)
