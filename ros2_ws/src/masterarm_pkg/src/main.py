#!/usr/bin/env python3
if __name__ == '__main__':
    from package_layout import ensure_pc_environment
    ensure_pc_environment(__file__)

import sys
import time
import os
import math
from functools import wraps
from inspect import signature
import numpy as np
import pinocchio as pin
import yaml
from datetime import datetime
from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *
from master_hardware import ScheduledCANController as CANController
from hardware_ros import HardwareROS
from teleop_panel import TeleopPanel
from package_layout import resolve_package_file
from teleop_interfaces.msg import TeleopStatus
from teleop_interfaces.srv import ManageTeleop

import rclpy


# ================= 常量配置 =================
ERROR_MESSAGES = {
    0: "无", 1: "使能",
    8: "超压", 9: "欠压", 10: "过电流", 11: "MOS过温",
    12: "电机过温", 13: "通讯丢失", 14: "过载"
}

TAIWEI_FAULT_MESSAGES = {
    0b00000001: "电压故障", 0b00000010: "电流故障",
    0b00000100: "温度故障", 0b00001000: "编码器故障",
    0b01000000: "硬件故障", 0b10000000: "软件故障"
}

MODE_NAMES = {1: "MIT模式", 2: "位置速度模式"}
KOTECH_MODE_NAMES = {1: "开环控制", 2: "速度闭环", 3: "位置闭环"}

# MIT模式默认参数
DEFAULT_MIT_PARAMS = {
    'position': 0.0, 'velocity': 0.0, 'kp': 0.0, 'kd': 0.3, 'torque': 0.0
}

DEFAULT_TAIWEI_PARAMS = {
    'pos_max': 95.5, 'vel_max': 45.0, 't_max': 18.0
}

PERFORMANCE_PROFILE = {
    'master_mit_interval_ms': 20,
    'feedback_query_interval_ms': 20,
    'taiwei_control_interval_ms': 20,
    'taiwei_feedback_query_interval_div': 1,
    'taiwei_abs_pos_query_interval_div': 5,
    'kotech_control_interval_ms': 20,
    'kotech_feedback_query_interval_div': 1,
    'kotech_angle_query_interval_div': 1,
    'kotech_status_query_interval_div': 10,
}

GRAVITY_OFFSET_JOINT_IDS = (2, 3, 4)
MOTOR_ZERO_READBACK_TIMEOUT_S = 2.0
MOTOR_ZERO_READBACK_TOLERANCE_RAD = 0.01
KOTECH_DEFAULT_MAX_SPEED_DPS = 115

# ================= CAN工作线程 =================
class CANWorker(QObject):
    """接收线程工作类，轮询指定通道"""
    frame_received = pyqtSignal(dict)

    def __init__(self, controller, channel):
        super().__init__()
        self.controller = controller
        self.channel = channel
        self.running = True

    @pyqtSlot()
    def run(self):
        while self.running:
            try:
                frames = self.controller.receive_frames(self.channel, max_frames=10, timeout=0)
                for frame in frames:
                    # Timestamp before the Qt signal crosses into the GUI thread.
                    received_frame = dict(frame)
                    received_frame['host_rx_mono_ns'] = time.monotonic_ns()
                    self.frame_received.emit(received_frame)
                time.sleep(0.01)
            except Exception as e:
                print(f"CANWorker error: {e}")
                time.sleep(0.1)

    def stop(self):
        self.running = False

# ================= 主窗口 =================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.local_only = os.environ.get('MASTERARM_PC_MODE') == 'local'
        self.controller = None
        self.workers = [None, None]
        self.worker_threads = [None, None]
        
        # 数据字典 - 简化结构
        self.motor_states = {}
        self.motor_params = {}  # 统一的参数存储
        self.motor_labels = {}
        self.motor_timers = {}
        self.motor_running = {}
        self.motor_modes = {}
        self._last_position_feedback_monotonic = {
            motor_id: 0.0 for motor_id in range(1, 7)
        }
        self._pending_motor_zero = {}
        self.master_mit_interval_ms = PERFORMANCE_PROFILE['master_mit_interval_ms']
        self.feedback_query_interval_ms = PERFORMANCE_PROFILE['feedback_query_interval_ms']
        self.taiwei_control_interval_ms = PERFORMANCE_PROFILE['taiwei_control_interval_ms']
        self.taiwei_feedback_query_interval_div = PERFORMANCE_PROFILE['taiwei_feedback_query_interval_div']
        self.taiwei_abs_pos_query_interval_div = PERFORMANCE_PROFILE['taiwei_abs_pos_query_interval_div']
        self.kotech_control_interval_ms = PERFORMANCE_PROFILE['kotech_control_interval_ms']
        self.kotech_feedback_query_interval_div = PERFORMANCE_PROFILE['kotech_feedback_query_interval_div']
        self.kotech_angle_query_interval_div = PERFORMANCE_PROFILE['kotech_angle_query_interval_div']
        self.kotech_status_query_interval_div = PERFORMANCE_PROFILE['kotech_status_query_interval_div']
        self.soft_limits_enabled = False
        self.j2_lock_enabled = False
        self.j2_lock_options = {
            "0°": 0.0,
            "-90°": -math.pi / 2.0,
        }
        self.j2_lock_label = "0°"
        self.j2_lock_velocity = 0.8
        
        for mid in range(1, 7):
            self.motor_states[mid] = {'enabled': False, 'position': 0.0, 'velocity': 0.0,
                                       'torque': 0.0, 'mos_temp': 0, 'rotor_temp': 0,
                                       'error_state': 0, 'motor_status': 0x10,
                                       'bus_voltage': 0.0, 'bus_current': 0.0,
                                       'encoder_raw': 0, 'raw_position': 0.0}
            self.motor_modes[mid] = 0
            self.motor_running[mid] = False
        self._pos_initialized = set()  # 记录已初始化位置的电机ID
        self._gravity_filtered = {}  # 重力力矩低通滤波缓存
        self.package_root = os.path.dirname(os.path.dirname(resolve_package_file('urdf', 'new_urdf.urdf')))
        self.calibration_path = os.path.join(
            os.environ.get('XDG_CONFIG_HOME', os.path.expanduser('~/.config')),
            'masterarm', 'masterarm_calibration.yaml')
        legacy_calibration = resolve_package_file('config', 'masterarm_calibration.yaml')
        if not os.path.exists(self.calibration_path) and os.path.isfile(legacy_calibration):
            import shutil
            os.makedirs(os.path.dirname(self.calibration_path), exist_ok=True)
            shutil.copyfile(legacy_calibration, self.calibration_path)
        self.gravity_calibrated = False
        self.calibration_updated_at = None
        self.joint_limits = self._default_q_limits()
        self.motor_joint_limits = {}
        self._uncalibrated_soft_limit_warned = set()
        self._gravity_diag_counter = 0
        
        self.gravity_enabled = False
        self.gravity_torques = {}
        self._last_gravity_time = 0.0
        self.pin_model = None
        self.pin_data = None
        self.gravity_gains = {1: 1, 2: 0.96, 3: 0.96, 4: 1.9}
        self.gravity_offsets = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        self.attachment_offsets = {5: 0.0}
        self.startup_zero_offsets = {5: None, 6: None}
        self._pending_taiwei_mit_start = False

        # 如果画面某个关节弯曲方向和实体相反，只需在这里把对应ID的 1.0 改为 -1.0
        self.urdf_signs = {1: 1.0, 2: 1.0, 3: -1.0, 4: 1.0, 5: -1.0, 6: 1.0}
        self.mit_overrides = {
            1: {'kd': 0.03},
            2: {'kd': 0.08},
            3: {'kd': 0.005},
            4: {'kd': 0.03},
            5: {'kd': 0.01},
            6: {'kd': 0.02},
        }
        urdf_path = os.path.join(self.package_root, 'urdf', 'new_urdf.urdf')
        try:
            self.pin_model = pin.buildModelFromUrdf(urdf_path)
            self.pin_data = self.pin_model.createData()
            self._load_joint_limits_from_model()
            self.gravity_enabled = True
            print(f"[重力补偿] URDF加载成功(new_urdf) 关节数: {self.pin_model.nq}")
            print("[重力补偿] 标定提示: 摆到新URDF零位后，点击[保存当前姿态为重力零位]")

        except Exception as e:
            print(f"[重力补偿] URDF加载失败: {e}, 重力补偿将禁用")
            print(f"[重力补偿] 尝试路径: {urdf_path}")

        self._load_calibration_config()

        if not rclpy.ok():
            rclpy.init()
        self.controller = CANController()
        self.ros_bridge = HardwareROS(self.controller)
        self.master_control_timer = None
        self._query_running = False
        self._query_cycle = 0

        self.init_ui()
        self._update_calibration_status_ui()
        self.check_device()
        self._setup_teleop()
        self.gui_timer = QTimer(self)
        self.gui_timer.timeout.connect(self.refresh_gui)
        self.gui_timer.start(50) # 50ms 刷新一次面板足够了

        self.master_control_timer = QTimer(self)
        self.master_control_timer.timeout.connect(self._send_master_mit_batch)
    def init_ui(self):
        self.setWindowTitle("Masterarm 机械臂上位机")
        self.setMinimumSize(1000, 800)
        self.resize(1400, 1000)
        
        # 查询反馈定时器：性能模式默认提升到 20ms
        self.query_timer = QTimer(self)
        self.query_timer.timeout.connect(self.send_query_commands)
        self.query_timer.start(self.feedback_query_interval_ms)
        
        # 样式表
        self.setStyleSheet("""
            QMainWindow { background-color: #f5f5f5; }
            QGroupBox { font-weight: bold; border: 2px solid #cccccc; border-radius: 5px; margin-top: 10px; padding-top: 10px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QPushButton { background-color: #4CAF50; color: white; border: none; padding: 8px 16px; border-radius: 4px; font-weight: bold; }
            QPushButton:hover { background-color: #45a049; }
            QPushButton:pressed { background-color: #3d8b40; }
            QPushButton:disabled { background-color: #d8dee5; color: #52606d; }
            QLineEdit { padding: 5px; border: 1px solid #ddd; border-radius: 3px; }
            QComboBox { padding: 5px; border: 1px solid #ddd; border-radius: 3px; }
            QTextEdit { background-color: #1e1e1e; color: #00ff00; font-family: 'Courier New', monospace; font-size: 10pt; border: 2px solid #333; border-radius: 5px; }
            QTabWidget::pane { border: 1px solid #cccccc; background: white; }
            QTabBar::tab { background: #ecf0f1; color: #2c3e50; padding: 8px 20px; border: 1px solid #bdc3c7; border-bottom: none; margin-right: 2px; }
            QTabBar::tab:selected { background: #3498db; color: white; font-weight: bold; }
            QTabBar::tab:hover:!selected { background: #3498db; }
        """)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)

        # 状态栏
        self.device_status_label = QLabel("设备未连接")
        self.device_status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
        self.statusBar().addWidget(self.device_status_label)
        self.calibration_status_label = QLabel("")
        self.statusBar().addPermanentWidget(self.calibration_status_label)
        mode = os.environ.get('MASTERARM_PC_MODE')
        if mode in {'local', 'dual'}:
            label = '本机模式 · ROS domain 168' if self.local_only else '双机模式 · ROS domain 42'
            self.statusBar().addPermanentWidget(QLabel(label))

        # 工具栏
        toolbar = self.addToolBar("控制")
        toolbar.addAction("刷新设备", self.check_device)
        toolbar.addAction("打开设备", self.open_device)
        toolbar.addAction("关闭设备", self.close_device)

        # 主选项卡
        self.main_tab_widget = QTabWidget()
        self.main_tab_widget.addTab(self.create_can_tab(), "CAN配置")
        self.main_tab_widget.addTab(self.create_motor_tab(), "电机控制")
        self.main_tab_widget.addTab(self.create_teleop_tab(), "主从遥操作")
        layout.addWidget(self.main_tab_widget)

    def create_can_tab(self):
        """创建CAN配置选项卡"""
        widget = QWidget()
        layout = QVBoxLayout(widget)

        # CAN参数设置
        params_group = QGroupBox("CAN通道参数设置")
        params_layout = QGridLayout(params_group)

        # CAN1
        params_layout.addWidget(QLabel("CAN1 参数"), 0, 0)
        baud1_combo = QComboBox()
        baud1_combo.addItems(["125", "250", "500", "1000"])
        baud1_combo.setCurrentText("1000")
        self.baud1_combo = baud1_combo
        params_layout.addWidget(QLabel("波特率:"), 0, 1)
        params_layout.addWidget(baud1_combo, 0, 2)
        
        mode1_combo = QComboBox()
        mode1_combo.addItem("正常模式", 0)
        self.mode1_combo = mode1_combo
        params_layout.addWidget(QLabel("模式:"), 0, 3)
        params_layout.addWidget(mode1_combo, 0, 4)
        
        init1_btn = QPushButton("初始化CAN1")
        init1_btn.setStyleSheet("background-color: #3498db;")
        init1_btn.clicked.connect(lambda: self.init_can(0))
        params_layout.addWidget(init1_btn, 0, 5)
        self.init1_status = QLabel("未初始化")
        self.init1_status.setStyleSheet("color: #95a5a6;")
        params_layout.addWidget(self.init1_status, 0, 6)

        # CAN2
        params_layout.addWidget(QLabel("CAN2 参数"), 1, 0)
        baud2_combo = QComboBox()
        baud2_combo.addItems(["125", "250", "500", "1000"])
        baud2_combo.setCurrentText("1000")
        self.baud2_combo = baud2_combo
        params_layout.addWidget(QLabel("波特率:"), 1, 1)
        params_layout.addWidget(baud2_combo, 1, 2)
        
        mode2_combo = QComboBox()
        mode2_combo.addItem("正常模式", 0)
        self.mode2_combo = mode2_combo
        params_layout.addWidget(QLabel("模式:"), 1, 3)
        params_layout.addWidget(mode2_combo, 1, 4)
        
        init2_btn = QPushButton("初始化CAN2")
        init2_btn.setStyleSheet("background-color: #e74c3c;")
        init2_btn.clicked.connect(lambda: self.init_can(1))
        params_layout.addWidget(init2_btn, 1, 5)
        self.init2_status = QLabel("未初始化")
        self.init2_status.setStyleSheet("color: #95a5a6;")
        params_layout.addWidget(self.init2_status, 1, 6)

        self.auto_enable_check = QCheckBox("初始化后自动使能 J1–J5（MIT模式）")
        self.auto_enable_check.setChecked(True)
        self.auto_enable_check.setToolTip("只使能发送通道与本次初始化通道一致的 J1–J5；不会开始持续控制。")
        params_layout.addWidget(self.auto_enable_check, 2, 0, 1, 7)

        layout.addWidget(params_group)

        # 手动发送
        send_group = QGroupBox("手动发送")
        send_layout = QGridLayout(send_group)
        send_layout.addWidget(QLabel("发送通道:"), 0, 0)
        self.send_channel_combo = QComboBox()
        self.send_channel_combo.addItem("CAN1", 0)
        self.send_channel_combo.addItem("CAN2", 1)
        send_layout.addWidget(self.send_channel_combo, 0, 1)
        
        send_layout.addWidget(QLabel("ID (hex):"), 0, 2)
        self.send_id_edit = QLineEdit("0x01")
        send_layout.addWidget(self.send_id_edit, 0, 3)
        
        send_layout.addWidget(QLabel("数据 (hex, 空格分隔):"), 0, 4)
        self.send_data_edit = QLineEdit("FF FF FF FF FF FF FF FC")
        send_layout.addWidget(self.send_data_edit, 0, 5)
        
        send_layout.addWidget(QCheckBox("远程帧"), 0, 6)
        self.remote_check = send_layout.itemAt(6).widget()
        send_layout.addWidget(QCheckBox("扩展帧"), 0, 7)
        self.extended_check = send_layout.itemAt(7).widget()
        
        send_btn = QPushButton("发送")
        send_btn.clicked.connect(self.send_manual)
        send_layout.addWidget(send_btn, 0, 8)
        layout.addWidget(send_group)

        # 接收显示
        display_group = QGroupBox("接收显示")
        display_layout = QVBoxLayout(display_group)
        
        legend_layout = QHBoxLayout()
        legend_layout.addWidget(QLabel("图例:"))
        legend_layout.addWidget(QLabel("● 发送"))
        legend_layout.addWidget(QLabel("● CAN1接收"))
        legend_layout.addWidget(QLabel("● CAN2接收"))
        display_layout.addLayout(legend_layout)
        
        mode_layout = QHBoxLayout()
        mode_layout.addWidget(QLabel("模式:"))
        self.send_only_check = QCheckBox("隐藏接收日志")
        self.send_only_check.setToolTip("勾选后不显示接收内容（数据仍正常接收处理）")
        self.send_only_check.setChecked(True)
        mode_layout.addWidget(self.send_only_check)
        
        mode_layout.addWidget(QLabel("过滤电机:"))
        self.motor_filter_combo = QComboBox()
        self.motor_filter_combo.addItem("全部电机", 0)
        for i in range(1, 7):
            name = f"电机{i}" if i != 5 else "电机5(泰威)" if i == 5 else f"电机{i}"
            if i == 6:
                name = "电机6(凌空)"
            self.motor_filter_combo.addItem(name, i)
        mode_layout.addWidget(self.motor_filter_combo)
        display_layout.addLayout(mode_layout)
        
        self.recv_text = QTextEdit()
        self.recv_text.document().setMaximumBlockCount(500)
        self.recv_text.setReadOnly(True)
        self.recv_text.setPlaceholderText("取消勾选“隐藏接收日志”即可查看接收帧。")
        display_layout.addWidget(self.recv_text)
        layout.addWidget(display_group)

        clear_btn = QPushButton("清空显示")
        clear_btn.clicked.connect(self.recv_text.clear)
        display_layout.addWidget(clear_btn)

        return widget

    def create_motor_tab(self):
        """创建电机控制选项卡"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        # Keep the complete status/parameter panels at their natural minimum
        # height. A small window scrolls instead of squeezing labels together.
        layout.setSizeConstraint(QLayout.SetMinimumSize)
        
        reset_layout = QGridLayout()
        self.enable_all_btn = QPushButton("全部使能 J1–J5 (MIT)")
        self.enable_all_btn.clicked.connect(lambda: self.auto_enable_all_motors())
        reset_layout.addWidget(self.enable_all_btn, 0, 0)
        self.start_all_btn = QPushButton("全部开始发送")
        self.start_all_btn.setStyleSheet(
            "background-color: #27ae60; color: white; font-weight: bold; "
            "padding: 10px 24px; border-radius: 6px; font-size: 14px;"
        )
        self.start_all_btn.clicked.connect(self.start_all_motors)
        reset_layout.addWidget(self.start_all_btn, 0, 1)
        self.stop_all_btn = QPushButton("全部停止发送")
        self.stop_all_btn.setStyleSheet(
            "background-color: #e74c3c; color: white; font-weight: bold; "
            "padding: 10px 24px; border-radius: 6px; font-size: 14px;"
        )
        self.stop_all_btn.clicked.connect(self.stop_all_motors)
        reset_layout.addWidget(self.stop_all_btn, 0, 2)

        self.save_zero_btn = QPushButton("保存当前姿态为重力零位")
        self.save_zero_btn.setStyleSheet(
            "background-color: #2980b9; color: white; font-weight: bold; "
            "padding: 10px 20px; border-radius: 6px; font-size: 14px;"
        )
        self.save_zero_btn.clicked.connect(self.capture_current_pose_as_gravity_zero)
        reset_layout.addWidget(self.save_zero_btn, 1, 1)

        self.reload_zero_btn = QPushButton("重新加载重力标定")
        self.reload_zero_btn.setStyleSheet(
            "background-color: #16a085; color: white; font-weight: bold; "
            "padding: 10px 20px; border-radius: 6px; font-size: 14px;"
        )
        self.reload_zero_btn.clicked.connect(self.reload_gravity_calibration)
        reset_layout.addWidget(self.reload_zero_btn, 1, 2)

        self.soft_limit_check = QCheckBox("启用软件限位")
        self.soft_limit_check.setChecked(self.soft_limits_enabled)
        self.soft_limit_check.setToolTip("默认关闭，调试手感时建议先关闭；确认安全后再启用。")
        self.soft_limit_check.toggled.connect(self._on_soft_limit_toggled)
        reset_layout.addWidget(self.soft_limit_check, 2, 0)

        self.j2_lock_check = QCheckBox("锁定J2")
        self.j2_lock_check.setChecked(self.j2_lock_enabled)
        self.j2_lock_check.setToolTip("将 J2 切到位置速度模式并锁在指定角度，其它关节保持正常拖动。")
        self.j2_lock_check.toggled.connect(self._on_j2_lock_toggled)
        lock_layout = QHBoxLayout()
        lock_layout.addWidget(self.j2_lock_check)

        self.j2_lock_combo = QComboBox()
        for label, q_target in self.j2_lock_options.items():
            self.j2_lock_combo.addItem(label, q_target)
        self.j2_lock_combo.setCurrentText(self.j2_lock_label)
        self.j2_lock_combo.currentTextChanged.connect(self._on_j2_lock_target_changed)
        lock_layout.addWidget(self.j2_lock_combo)
        reset_layout.addLayout(lock_layout, 2, 1)

        self.home_status_label = QLabel("")
        self.home_status_label.setStyleSheet("color: #e67e22; font-weight: bold; font-size: 13px;")
        self.home_status_label.setWordWrap(True)
        reset_layout.addWidget(self.home_status_label, 3, 0, 1, 4)
        # === 新增：恢复重力补偿按钮 ===
        self.restore_mit_btn = QPushButton("恢复重力补偿(MIT)")
        self.restore_mit_btn.setStyleSheet(
            "background-color: #8e44ad; color: white; font-weight: bold; "
            "padding: 10px 24px; border-radius: 6px; font-size: 14px;"
        )
        self.restore_mit_btn.clicked.connect(self.restore_mit_mode)
        reset_layout.addWidget(self.restore_mit_btn, 0, 3)

        layout.addLayout(reset_layout)

        layout.addWidget(self.create_motor_feedback())

        # 电机选项卡
        self.motor_tabs = QTabWidget()
        layout.addWidget(self.motor_tabs)
        
        # 为每个电机创建控制面板
        for motor_id in range(1, 7):
            if motor_id <= 4:
                motor_widget = self.create_motor_widget(motor_id)
                self.motor_tabs.addTab(motor_widget, f"电机 {motor_id}")
            elif motor_id == 5:
                motor_widget = self.create_motor_widget(motor_id)
                self.motor_tabs.addTab(motor_widget, "电机 5")
            else:
                motor_widget = self.create_kotech_motor_widget(motor_id)
                self.motor_tabs.addTab(motor_widget, "电机 6")
        
        self.motor_control_scroll = QScrollArea()
        self.motor_control_scroll.setWidgetResizable(True)
        self.motor_control_scroll.setFrameShape(QFrame.NoFrame)
        self.motor_control_scroll.setWidget(widget)
        return self.motor_control_scroll

    def create_motor_widget(self, motor_id):
        """创建电机控制面板（适用于达妙和泰威电机）"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # 电机状态显示
        status_group = QGroupBox("电机状态")
        status_layout = QGridLayout(status_group)
        status_layout.setVerticalSpacing(8)
        status_group.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        
        enable_label = QLabel("状态: 未使能")
        enable_label.setStyleSheet("color: #e74c3c; font-weight: bold; padding: 5px; background-color: #fadbd8; border-radius: 3px;")
        status_layout.addWidget(enable_label, 0, 0)
        
        mode_label = QLabel("模式: 未设置")
        mode_label.setStyleSheet("color: #3498db; font-weight: bold; padding: 5px; background-color: #d5dbdb; border-radius: 3px;")
        status_layout.addWidget(mode_label, 0, 1)
        
        # 数据标签
        data_labels = {}
        for i, (name, unit) in enumerate([("位置", "rad"), ("速度", "rad/s"), ("力矩", "Nm"), ("MOS温度", "°C"), ("电机温度", "°C")]):
            status_layout.addWidget(QLabel(f"{name} ({unit}):"), i+1, 0)
            label = QLabel("0.000")
            label.setStyleSheet("font-family: 'Courier New', monospace; font-weight: bold; font-size: 12pt;")
            status_layout.addWidget(label, i+1, 1)
            data_labels[name] = label
        
        # MIT参数显示
        status_layout.addWidget(QLabel("MIT参数:"), 6, 0)
        mit_params_label = QLabel("P:0.0 V:0.0 Kp:0.0 Kd:0.0 T:0.0")
        mit_params_label.setStyleSheet("font-family: 'Courier New', monospace; font-size: 9pt; color: #7f8c8d;")
        status_layout.addWidget(mit_params_label, 6, 1)
        
        layout.addWidget(status_group)
        
        # 控制设置
        control_group = QGroupBox("控制设置")
        control_layout = QHBoxLayout(control_group)
        
        control_layout.addWidget(QLabel("发送通道:"))
        send_channel_combo = QComboBox()
        send_channel_combo.addItem("CAN1", 0)
        send_channel_combo.addItem("CAN2", 1)
        control_layout.addWidget(send_channel_combo)
        
        control_layout.addWidget(QLabel("控制模式:"))
        control_mode_combo = QComboBox()
        control_mode_combo.addItem("MIT模式", 1)
        control_mode_combo.addItem("位置速度模式", 2)
        control_layout.addWidget(control_mode_combo)
        
        switch_mode_btn = QPushButton("切换模式")
        switch_mode_btn.clicked.connect(lambda _, mid=motor_id: self.switch_motor_mode(mid))
        control_layout.addWidget(switch_mode_btn)
        control_layout.addStretch()
        layout.addWidget(control_group)
        
        # 控制面板选项卡
        control_tabs = QTabWidget()
        
        # MIT模式选项卡
        mit_widget = self.create_mit_widget(motor_id)
        control_tabs.addTab(mit_widget, "MIT模式")
        
        # 位置速度模式选项卡
        pos_vel_widget = self.create_pos_vel_widget(motor_id)
        control_tabs.addTab(pos_vel_widget, "位置速度模式")
        
        layout.addWidget(control_tabs)
        
        # 控制按钮
        button_layout = QHBoxLayout()
        button_specs = [("使能", "#27ae60", self.enable_motor),
                        ("失能", "#e74c3c", self.disable_motor),
                        ("清除错误", "#f39c12", self.clear_error)]
        if motor_id <= 4:
            button_specs.append(("保存零点", "#9b59b6", self.save_zero))
        zero_button = None
        for text, color, func in button_specs:
            btn = QPushButton(text)
            btn.setStyleSheet(f"background-color: {color}; color: white; font-weight: bold; padding: 8px 16px; border-radius: 4px;")
            btn.clicked.connect(lambda _, mid=motor_id, f=func: f(mid))
            button_layout.addWidget(btn)
            if text == "保存零点":
                zero_button = btn
                btn.setToolTip("将当前机械位置设为电机零点；回读确认后同步该关节的模型零位。")
        button_layout.addStretch()
        
        start_btn = QPushButton("开始发送")
        start_btn.setStyleSheet("background-color: #27ae60;")
        start_btn.clicked.connect(lambda _, mid=motor_id: self.start_motor_control(mid))
        button_layout.addWidget(start_btn)
        
        stop_btn = QPushButton("停止发送")
        stop_btn.setStyleSheet("background-color: #e74c3c;")
        stop_btn.clicked.connect(lambda _, mid=motor_id: self.stop_motor_control(mid))
        button_layout.addWidget(stop_btn)
        layout.addLayout(button_layout)
        
        # 初始化定时器和参数
        self.motor_timers[motor_id] = QTimer(self)
        self.motor_timers[motor_id].timeout.connect(lambda mid=motor_id: self.send_motor_command(mid))
        self.motor_running[motor_id] = False
        self.motor_modes[motor_id] = 0
        
        # 初始化参数
        mit_params = DEFAULT_MIT_PARAMS.copy()
        if motor_id in self.mit_overrides:
            mit_params.update(self.mit_overrides[motor_id])
        self.motor_params[motor_id] = {
            'mit': mit_params,
            'pos_vel': {'position': 0.0, 'velocity': 0.0},
        }
        
        # 存储标签引用
        self.motor_labels[motor_id] = {
            'enable': enable_label,
            'mode': mode_label,
            'data': data_labels,
            'mit_params': mit_params_label,
            'channel': send_channel_combo,
            'mode_combo': control_mode_combo,
            'zero_button': zero_button,
        }
        
        return widget

    def create_mit_widget(self, motor_id):
        """创建MIT模式控件"""
        widget = QWidget()
        layout = QGridLayout(widget)
        
        params = [
            ("目标位置 (rad):", "position"),
            ("目标速度 (rad/s):", "velocity"),
            ("Kp (0-500):", "kp"),
            ("Kd (0-5):", "kd"),
            ("前馈力矩 (Nm):", "torque"),
        ]
        
        for row, (label, key) in enumerate(params):
            layout.addWidget(QLabel(label), row, 0)
            edit = QLineEdit("0.0")
            layout.addWidget(edit, row, 1)
            confirm_btn = QPushButton("确认")
            confirm_btn.setStyleSheet("background-color: #27ae60;")
            confirm_btn.clicked.connect(lambda _, mid=motor_id, k=key, e=edit: self.confirm_param(mid, k, e.text()))
            layout.addWidget(confirm_btn, row, 2)
        
        send_btn = QPushButton("发送MIT指令")
        send_btn.setStyleSheet("background-color: #3498db;")
        send_btn.clicked.connect(lambda _, mid=motor_id: self.send_mit_command(mid))
        layout.addWidget(send_btn, len(params), 0, 1, 3)
        
        return widget

    def create_pos_vel_widget(self, motor_id):
        """创建位置速度模式控件"""
        widget = QWidget()
        layout = QGridLayout(widget)
        
        layout.addWidget(QLabel("目标位置 (rad):"), 0, 0)
        pos_edit = QLineEdit("0.0")
        layout.addWidget(pos_edit, 0, 1)
        pos_confirm = QPushButton("确认")
        pos_confirm.setStyleSheet("background-color: #27ae60;")
        pos_confirm.clicked.connect(lambda _, mid=motor_id, e=pos_edit: self.confirm_param(mid, 'position', e.text(), mode='pos_vel'))
        layout.addWidget(pos_confirm, 0, 2)
        
        layout.addWidget(QLabel("目标速度 (rad/s):"), 1, 0)
        vel_edit = QLineEdit("0.0")
        layout.addWidget(vel_edit, 1, 1)
        vel_confirm = QPushButton("确认")
        vel_confirm.setStyleSheet("background-color: #27ae60;")
        vel_confirm.clicked.connect(lambda _, mid=motor_id, e=vel_edit: self.confirm_param(mid, 'velocity', e.text(), mode='pos_vel'))
        layout.addWidget(vel_confirm, 1, 2)
        
        send_btn = QPushButton("发送位置速度指令")
        send_btn.setStyleSheet("background-color: #3498db;")
        send_btn.clicked.connect(lambda _, mid=motor_id: self.send_pos_vel_command(mid))
        layout.addWidget(send_btn, 2, 0, 1, 3)
        
        return widget

    def create_kotech_motor_widget(self, motor_id):
        """创建凌空电机控制面板"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        
        # 状态显示
        status_group = QGroupBox("电机状态 (凌空协议)")
        status_layout = QGridLayout(status_group)
        
        enable_label = QLabel("状态: 未使能")
        enable_label.setStyleSheet("color: #e74c3c; font-weight: bold; padding: 5px; background-color: #fadbd8; border-radius: 3px;")
        status_layout.addWidget(enable_label, 0, 0)
        
        mode_label = QLabel("模式: 待选择")
        mode_label.setStyleSheet("color: #3498db; font-weight: bold; padding: 5px; background-color: #d5dbdb; border-radius: 3px;")
        status_layout.addWidget(mode_label, 0, 1)
        
        data_labels = {}
        for i, (name, unit) in enumerate([("位置", "rad"), ("速度", "rad/s"), ("扭矩/电流", ""), ("电机温度", "°C")]):
            status_layout.addWidget(QLabel(f"{name} ({unit}):"), i+1, 0)
            label = QLabel("0.000")
            label.setStyleSheet("font-family: 'Courier New', monospace; font-weight: bold; font-size: 12pt;")
            status_layout.addWidget(label, i+1, 1)
            data_labels[name] = label
        
        layout.addWidget(status_group)
        
        # 控制设置
        control_group = QGroupBox("控制设置")
        control_layout = QHBoxLayout(control_group)
        
        control_layout.addWidget(QLabel("发送通道:"))
        send_channel_combo = QComboBox()
        send_channel_combo.addItem("CAN1", 0)
        send_channel_combo.addItem("CAN2", 1)
        control_layout.addWidget(send_channel_combo)
        
        control_layout.addWidget(QLabel("控制模式:"))
        control_mode_combo = QComboBox()
        control_mode_combo.addItem("开环控制", 1)
        control_mode_combo.addItem("速度闭环", 2)
        control_mode_combo.addItem("位置闭环", 3)
        control_layout.addWidget(control_mode_combo)
        switch_mode_btn = QPushButton("切换模式")
        switch_mode_btn.clicked.connect(lambda _, mid=motor_id: self.switch_motor_mode(mid))
        control_layout.addWidget(switch_mode_btn)
        control_layout.addStretch()
        layout.addWidget(control_group)

        position_group = QGroupBox("位置闭环控制")
        position_layout = QGridLayout(position_group)

        position_layout.addWidget(QLabel("目标位置 (rad):"), 0, 0)
        pos_edit = QLineEdit("0.0")
        position_layout.addWidget(pos_edit, 0, 1)
        pos_confirm_btn = QPushButton("确认")
        pos_confirm_btn.setStyleSheet("background-color: #27ae60;")
        pos_confirm_btn.clicked.connect(
            lambda _, mid=motor_id, e=pos_edit: self.confirm_param(
                mid, 'position', e.text(), mode='kotech_position'))
        position_layout.addWidget(pos_confirm_btn, 0, 2)

        position_layout.addWidget(QLabel("最大速度 (dps):"), 1, 0)
        speed_edit = QLineEdit(str(KOTECH_DEFAULT_MAX_SPEED_DPS))
        position_layout.addWidget(speed_edit, 1, 1)
        speed_confirm_btn = QPushButton("确认")
        speed_confirm_btn.setStyleSheet("background-color: #27ae60;")
        speed_confirm_btn.clicked.connect(
            lambda _, mid=motor_id, e=speed_edit: self.confirm_param(
                mid, 'max_speed_dps', e.text(), mode='kotech_position'))
        position_layout.addWidget(speed_confirm_btn, 1, 2)

        send_btn = QPushButton("发送位置指令")
        send_btn.setStyleSheet("background-color: #3498db;")
        send_btn.clicked.connect(lambda _, mid=motor_id: self.send_kotech_position_command(mid))
        position_layout.addWidget(send_btn, 2, 0, 1, 3)

        layout.addWidget(position_group)
        
        # 控制按钮
        button_layout = QHBoxLayout()
        for text, color, func in [("使能", "#27ae60", self.enable_motor),
                                   ("失能", "#e74c3c", self.disable_motor),
                                   ("清除错误", "#f39c12", self.clear_error)]:
            btn = QPushButton(text)
            btn.setStyleSheet(f"background-color: {color}; color: white; font-weight: bold; padding: 8px 16px; border-radius: 4px;")
            btn.clicked.connect(lambda _, mid=motor_id, f=func: f(mid))
            button_layout.addWidget(btn)
        
        start_btn = QPushButton("开始连续控制")
        start_btn.setStyleSheet("background-color: #27ae60;")
        start_btn.clicked.connect(lambda _, mid=motor_id: self.start_motor_control(mid))
        button_layout.addWidget(start_btn)

        stop_btn = QPushButton("停止待机")
        stop_btn.setStyleSheet("background-color: #e74c3c;")
        stop_btn.clicked.connect(lambda _, mid=motor_id: self.stop_motor_control(mid))
        button_layout.addWidget(stop_btn)

        button_layout.addStretch()
        layout.addLayout(button_layout)

        self.motor_timers[motor_id] = QTimer(self)
        self.motor_timers[motor_id].timeout.connect(lambda mid=motor_id: self.send_motor_command(mid))
        self.motor_running[motor_id] = False
        self.motor_modes[motor_id] = 0
        
        # 存储标签引用
        self.motor_labels[motor_id] = {
            'enable': enable_label,
            'mode': mode_label,
            'data': data_labels,
            'channel': send_channel_combo,
            'mode_combo': control_mode_combo,
        }
        
        self.motor_params[motor_id] = {
            'power': 0,
            'speed': 0,
            'position': 0,
            'kotech_position': {
                'position': 0.0,
                'max_speed_dps': float(KOTECH_DEFAULT_MAX_SPEED_DPS),
            },
        }
        
        return widget

    def create_motor_feedback(self):
        group = QGroupBox("电机反馈")
        layout = QVBoxLayout(group)
        self.motors_table = QTableWidget(6, 8)
        self.motors_table.setHorizontalHeaderLabels([
            "电机", "状态", "模式", "位置 (rad)", "速度 (rad/s)", "力矩 (N·m)", "MOS (°C)", "转子 (°C)",
        ])
        self.motors_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.motors_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout.addWidget(self.motors_table)
        return group

    def update_motor_display(self, motor_id):
        """更新单个电机的显示"""
        if motor_id not in self.motor_states or motor_id not in self.motor_labels:
            return
        
        state = self.motor_states[motor_id]
        labels = self.motor_labels[motor_id]
        is_running = self.motor_running.get(motor_id, False)
        
        # 更新使能状态
        if motor_id == 6 and state.get('error_state', 0):
            labels['enable'].setText(f"状态: 错误 0x{state.get('error_state', 0):02X}")
            labels['enable'].setStyleSheet("color: #c0392b; font-weight: bold; padding: 5px; background-color: #f9d6d5; border-radius: 3px;")
        elif state['enabled']:
            labels['enable'].setText("状态: 已使能")
            labels['enable'].setStyleSheet("color: #27ae60; font-weight: bold; padding: 5px; background-color: #d5f5e3; border-radius: 3px;")
        else:
            labels['enable'].setText("状态: 未使能")
            labels['enable'].setStyleSheet("color: #e74c3c; font-weight: bold; padding: 5px; background-color: #fadbd8; border-radius: 3px;")

        if motor_id == 6 and 'mode' in labels:
            mode_name = self._get_mode_name(motor_id)
            if self.motor_running.get(motor_id, False) and self.motor_modes.get(motor_id, 0) == 3:
                labels['mode'].setText(f"模式: {mode_name} / 连续控制")
            elif self.motor_modes.get(motor_id, 0) == 3:
                labels['mode'].setText(f"模式: {mode_name} / 停止待机")
            else:
                labels['mode'].setText(f"模式: {mode_name} / 未接入")
        
        # 更新数据
        if 'data' in labels:
            for name, label in labels['data'].items():
                if name == "位置":
                    label.setText(f"{state['position']:.3f}")
                elif name == "速度":
                    # 点击"开始发送"后才显示速度
                    if is_running or motor_id == 6:
                        label.setText(f"{state['velocity']:.3f}")
                    else:
                        label.setText("--")
                elif name == "力矩" or name == "扭矩/电流":
                    # 点击"开始发送"后才显示力矩
                    if is_running or motor_id == 6:
                        label.setText(f"{state['torque']:.3f}")
                    else:
                        label.setText("--")
                elif name == "MOS温度":
                    label.setText(str(state.get('mos_temp', 0)))
                elif name == "电机温度":
                    label.setText(str(state.get('rotor_temp', 0)))
        
        # 更新MIT参数
        if 'mit_params' in labels and motor_id in self.motor_params:
            if 'mit' in self.motor_params[motor_id]:
                mit = self.motor_params[motor_id]['mit']
                labels['mit_params'].setText(
                    f"P:{mit.get('position', 0):.1f} "
                    f"V:{mit.get('velocity', 0):.1f} "
                    f"Kp:{mit.get('kp', 0):.1f} "
                    f"Kd:{mit.get('kd', 0):.2f} "
                    f"T:{mit.get('torque', 0):.1f}"
                )
    def refresh_gui(self):
        """定时轻量级刷新界面，告别卡顿"""
        self._check_motor_zero_timeouts()
        for motor_id in self.motor_states:
            self.update_motor_display(motor_id)
        self.update_motors_table()

    def update_motors_table(self):
        """更新所有电机状态表格"""
        for motor_id in range(1, 7):
            if motor_id in self.motor_states:
                state = self.motor_states[motor_id]
                is_running = self.motor_running.get(motor_id, False)
                row = motor_id - 1
                
                self.motors_table.setItem(row, 0, QTableWidgetItem(str(motor_id)))
                
                if motor_id == 6 and state.get('error_state', 0):
                    status = f"错误0x{state.get('error_state', 0):02X}"
                else:
                    status = "已使能" if state['enabled'] else "未使能"
                self.motors_table.setItem(row, 1, QTableWidgetItem(status))
                
                mode = self._get_mode_name(motor_id)
                self.motors_table.setItem(row, 2, QTableWidgetItem(mode))
                
                self.motors_table.setItem(row, 3, QTableWidgetItem(f"{state['position']:.3f}"))
                always_show_runtime = (motor_id == 6)
                vel_item = QTableWidgetItem(f"{state['velocity']:.3f}" if (is_running or always_show_runtime) else "—")
                tor_item = QTableWidgetItem(f"{state['torque']:.3f}" if (is_running or always_show_runtime) else "—")
                if not is_running and not always_show_runtime:
                    dim = QColor(180, 180, 180)
                    vel_item.setForeground(dim)
                    tor_item.setForeground(dim)
                self.motors_table.setItem(row, 4, vel_item)
                self.motors_table.setItem(row, 5, tor_item)
                self.motors_table.setItem(row, 6, QTableWidgetItem(str(state.get('mos_temp', 0))))
                self.motors_table.setItem(row, 7, QTableWidgetItem(str(state.get('rotor_temp', 0))))

    def create_teleop_tab(self):
        self.teleop_panel = TeleopPanel(self, local_only=self.local_only)
        return self.teleop_panel

    def _setup_teleop(self):
        self._teleop_was_owned = False
        self._local_gravity_was_active = False
        self._teleop_note = None
        with open(resolve_package_file('config', 'master_hardware.yaml'), encoding='utf-8') as stream:
            self._hardware_profile = yaml.safe_load(stream)
        self._teleop_timer = QTimer(self)
        self._teleop_timer.timeout.connect(self._refresh_teleop)
        self._teleop_timer.start(50)

    def _refresh_teleop(self):
        owned = bool(self.controller and self.controller.owned)
        local_gravity = bool(self.controller and self.controller.gravity_active)
        if owned and not self._teleop_was_owned:
            for mid, timer in self.motor_timers.items():
                timer.stop()
                self.motor_running[mid] = False
            self.master_control_timer.stop()
        self._teleop_was_owned = owned
        if local_gravity != self._local_gravity_was_active:
            self._set_local_gravity_ui(local_gravity)
            if not local_gravity and self.teleop_panel.locked():
                self.teleop_panel.log('本机重力支撑已停止：'+self.controller.reason)
                self.teleop_panel.stop()
        if self.controller and not owned and not local_gravity:
            scale = [self.urdf_signs.get(i, 1.) for i in range(1, 7)]
            offsets = []
            for i, sign in enumerate(scale, 1):
                raw_offset = self.gravity_offsets.get(i, 0.)
                if i in (5, 6):
                    raw_offset += (self.startup_zero_offsets.get(i) or 0.) + self.attachment_offsets.get(i, 0.)
                offsets.append(-sign*raw_offset)
            config = dict(self._hardware_profile)
            config.update(scale=scale, offset=offsets,
                lower=[self.joint_limits.get(i, (-3.14, 3.14))[0] for i in range(1, 7)],
                upper=[self.joint_limits.get(i, (-3.14, 3.14))[1] for i in range(1, 7)],
                channels=[self._get_motor_channel(i) for i in range(1, 7)],
                gravity_gain=[self.gravity_gains.get(i, 0.) for i in range(1, 7)],
                kd=[self.mit_overrides.get(i, {}).get('kd', .02) for i in range(1, 6)],
                calibrated=bool(self.gravity_calibrated and not self._pending_motor_zero and not self.j2_lock_enabled and
                    all(self.motor_modes.get(i) == 1 and self.motor_states[i].get('enabled', False)
                        for i in range(1, 6))))
            try:
                self.controller.configure(config, resolve_package_file('urdf', 'new_urdf.urdf'))
            except Exception as exc:
                note = str(exc)
                if note != self._teleop_note:
                    self.teleop_panel.log('主臂控制配置失败：'+note)
                self._teleop_note = note
            else:
                self._teleop_note = None
        self.teleop_panel.refresh()

    def _set_local_gravity_ui(self, active):
        self._local_gravity_was_active = active
        self.master_control_timer.stop()
        for mid in range(1, 6):
            self.motor_timers[mid].stop()
            self.motor_running[mid] = active
            self.motor_states[mid]['enabled'] = active
        if active:
            self.home_status_label.setText('本机重力补偿运行中 · CAN 独立线程')
        else:
            self.home_status_label.setText('本机重力补偿已停止：'+self.controller.reason)

    def _local_gravity_preflight(self):
        if self.controller.owned:
            raise ValueError('主臂已被整臂客户端占用，请先停止')
        if self._pending_motor_zero:
            raise ValueError('请等待电机零位回读完成')
        if self.j2_lock_enabled:
            raise ValueError('请先解除 J2 锁定')
        if self.controller.gravity_active:
            return
        for mid, running in self.motor_running.items():
            if not running:
                continue
            mit = self.motor_params[mid].get('mit', {})
            if (mid == 6 or self.motor_modes[mid] != 1 or not self.gravity_enabled or
                    any(float(mit.get(key, 0.)) != 0. for key in ('kp', 'velocity', 'torque'))):
                raise ValueError('请先停止主臂位置、速度或附加力矩控制')

    def _start_local_gravity(self):
        """Start local gravity support through the CAN scheduler."""
        self._local_gravity_preflight()
        if self.controller.gravity_active:
            return
        if not self.gravity_calibrated or self.pin_model is None:
            raise ValueError('请先完成主臂重力零位标定')
        if (not self.controller.device_opened or
                any(not self.controller.channels_init[self._get_motor_channel(mid)] for mid in range(1, 6))):
            raise ValueError('请先打开主臂设备并初始化 J1–J5 对应 CAN 通道')
        self._refresh_teleop()
        sample = self.controller.snapshot()
        now = time.monotonic()
        if not sample or any(now-t > .1 for t in sample[1][:5]) or any(sample[2][:5]):
            raise ValueError('重力支撑需要 J1–J5 新鲜且无故障的实测位置，请检查主臂反馈')
        if any(not lo <= q <= hi for q, lo, hi in zip(sample[0][:5],
                    self.controller.config['lower'][:5], self.controller.config['upper'][:5])):
            raise ValueError('主臂位置超出标定后的模型限位，请先检查零位和当前姿态')
        # A healthy legacy gravity loop can hand its current output to the
        # native writer. A first start ramps from zero with existing slew limits.
        initial = [self.gravity_torques.get(mid, 0.) for mid in range(1, 6)] if self._has_active_master_mit() else None
        self.master_control_timer.stop()
        self._pending_taiwei_mit_start = False
        for mid in range(1, 7):
            self.motor_timers[mid].stop()
            self.motor_running[mid] = False
        try:
            self._enter_kotech_standby(send_stop=True)
            for mid in range(1, 6):
                channel = self._get_motor_channel(mid)
                if mid <= 4 and self.motor_modes[mid] != 1:
                    if not self.controller.send_frame(channel, 0x7FF, [mid, 0, 0x55, 0x0A, 1, 0, 0, 0], send_type=1):
                        raise ValueError(f'J{mid} 切换 MIT 模式失败')
                if self.motor_modes[mid] != 1 or not self.motor_states[mid]['enabled']:
                    if not self.controller.send_frame(channel, mid, [255]*7+[0xFC] if mid <= 4 else [0xAF], send_type=1):
                        raise ValueError(f'J{mid} 使能失败')
                self.motor_modes[mid] = 1
                self.motor_states[mid]['enabled'] = True
                self.motor_labels[mid]['mode_combo'].setCurrentIndex(self.motor_labels[mid]['mode_combo'].findData(1))
                self.motor_params[mid]['mit'].update(position=self.motor_states[mid]['position'],
                    velocity=0., kp=0., kd=self.mit_overrides.get(mid, {}).get('kd', .02), torque=0.)
            self.gravity_enabled = True
            self._refresh_teleop()
            success, reason = self.controller.start_local_gravity(initial)
            if not success:
                raise ValueError('本机重力补偿启动失败：'+reason)
            self._set_local_gravity_ui(True)
        except Exception:
            for mid in range(1, 6):
                self.controller.send_frame(self._get_motor_channel(mid), mid, [255]*7+[0xFD] if mid <= 4 else [0xCF], send_type=1)
                self.motor_states[mid]['enabled'] = False
            raise

    def _teleop_locked(self):
        return bool((self.controller and self.controller.owned) or
                    (getattr(self, 'teleop_panel', None) and self.teleop_panel.locked()))

    def check_device(self):
        try:
            if self.controller is None:
                self.controller = CANController()

            devices = self.controller.scan_devices()
            device_count = len(devices)
            backend = self.controller.backend_name
            if device_count > 0:
                summary = ', '.join(devices[:2])
                if device_count > 2:
                    summary += ', ...'
                self.device_status_label.setText(
                    f"发现 {device_count} 个接口 [{backend}] {summary}"
                )
                self.device_status_label.setStyleSheet("color: #2ecc71; font-weight: bold;")
            else:
                self.device_status_label.setText("未发现设备")
                self.device_status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
        except Exception as e:
            detail = str(e) or getattr(self.controller, 'last_error', '')
            self.device_status_label.setText(
                f"设备检查失败{': ' + detail if detail else ''}"
            )
            self.device_status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")

    def open_device(self):
        if self.controller is None:
            self.controller = CANController()
        
        if self.controller.open_device():
            self.device_status_label.setText(
                f"设备已打开 [{self.controller.backend_name}]"
            )
            self.device_status_label.setStyleSheet("color: #2ecc71; font-weight: bold;")
            QMessageBox.information(self, "成功", "设备打开成功")
        else:
            error_message = self.controller.last_error or "设备打开失败"
            QMessageBox.critical(self, "错误", error_message)

    def close_device(self):
        if self.controller:
            if self.controller.owned:
                self.teleop_panel.stop()
            self.controller.close_device()
            for motor_id, timer in self.motor_timers.items():
                timer.stop()
                self.motor_running[motor_id] = False
                self.motor_states[motor_id]['enabled'] = False
            self.master_control_timer.stop()
            self.device_status_label.setText("设备已关闭")
            self.device_status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")

    def init_can(self, channel):
        if self.controller is None or not self.controller.device_opened:
            QMessageBox.warning(self, "警告", "请先点击顶部工具栏的“打开设备”，再初始化 CAN 通道。")
            return
        
        baud = self.baud1_combo.currentText() if channel == 0 else self.baud2_combo.currentText()
        mode = self.mode1_combo.currentData() if channel == 0 else self.mode2_combo.currentData()
        channel_name = f"CAN{channel + 1}"
        status_label = self.init1_status if channel == 0 else self.init2_status

        try:
            initialized = self.controller.init_can(channel, int(baud), mode)
        except Exception as exc:
            status_label.setText("初始化未完成")
            status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
            QMessageBox.critical(self, "错误", f"{channel_name}初始化未完成：{exc}")
            return
        
        if initialized:
            status_label.setText(
                f"已初始化 [{self.controller.backend_name}] ({baud} kbps)"
            )
            status_label.setStyleSheet("color: #2ecc71; font-weight: bold;")
            
            self.start_receiver(channel)
            if self.auto_enable_check.isChecked():
                QTimer.singleShot(500, lambda ch=channel: self.auto_enable_all_motors(ch))
            else:
                QMessageBox.information(
                    self, "成功", f"{channel_name}初始化成功（{baud} kbps）。\n"
                    "可在“电机控制”页点击“全部使能 J1–J5 (MIT)”或单独使能电机。")
        else:
            status_label.setText("初始化失败")
            status_label.setStyleSheet("color: #ff6b6b; font-weight: bold;")
            error_message = self.controller.last_error or f"{channel_name}初始化失败"
            QMessageBox.critical(self, "错误", error_message)

    def start_receiver(self, channel):
        if self.workers[channel] is not None:
            self.workers[channel].stop()
            self.worker_threads[channel].quit()
            self.worker_threads[channel].wait()
        
        self.workers[channel] = CANWorker(self.controller, channel)
        self.worker_threads[channel] = QThread()
        self.workers[channel].moveToThread(self.worker_threads[channel])
        self.worker_threads[channel].started.connect(self.workers[channel].run)
        self.workers[channel].frame_received.connect(self.on_frame_received)
        self.worker_threads[channel].start()

    def _motor_channels_ready(self, motor_ids):
        if self.controller is None or not self.controller.device_opened:
            QMessageBox.warning(self, "设备未打开", "请先打开 CAN 设备。")
            return False
        missing = [f"J{mid} / CAN{self._get_motor_channel(mid)+1}" for mid in motor_ids
                   if not self.controller.channels_init[self._get_motor_channel(mid)]]
        if missing:
            QMessageBox.warning(self, "通道未初始化", "请先初始化对应通道：" + "、".join(missing))
            return False
        return True

    def auto_enable_all_motors(self, channel=None):
        """按各电机的发送通道批量切换 MIT 并使能 J1–J5。"""
        motor_ids = [mid for mid in range(1, 6)
                     if channel is None or self._get_motor_channel(mid) == channel]
        if not motor_ids:
            return
        if not self._motor_channels_ready(motor_ids):
            return
        enabled, failures = [], []
        for motor_id in motor_ids:
            try:
                motor_channel = self._get_motor_channel(motor_id)
                if motor_id <= 4:
                    if not self.controller.send_frame(
                            motor_channel, 0x7FF, [motor_id, 0x00, 0x55, 0x0A, 0x01, 0, 0, 0], send_type=1):
                        raise RuntimeError('模式切换命令发送失败')
                    time.sleep(0.02)
                data = [0xFF]*7+[0xFC] if motor_id <= 4 else [0xAF]
                if not self.controller.send_frame(motor_channel, motor_id, data, send_type=1):
                    raise RuntimeError('使能命令发送失败')
                self.motor_states[motor_id]['enabled'] = True
                self.motor_modes[motor_id] = 1
                combo = self.motor_labels[motor_id]['mode_combo']
                combo.setCurrentIndex(combo.findData(1))
                self.motor_labels[motor_id]['mode'].setText("模式: MIT模式")
                self.update_motor_display(motor_id)
                enabled.append(f'J{motor_id}')
                time.sleep(0.03)
            except Exception as exc:
                failures.append(f'J{motor_id}: {exc}')

        self.update_motors_table()
        if failures:
            QMessageBox.critical(self, "批量使能未完成", '\n'.join(failures))
        else:
            QMessageBox.information(self, "提示", '、'.join(enabled) + " 已发送 MIT 使能命令；尚未开始持续控制。")

    def send_manual(self):
        """手动发送CAN帧"""
        if self.controller is None:
            QMessageBox.warning(self, "警告", "请先打开设备")
            return
        
        try:
            channel = self.send_channel_combo.currentData()
            can_id = int(self.send_id_edit.text(), 16)
            data = [int(x, 16) for x in self.send_data_edit.text().split()]
            remote = self.remote_check.isChecked()
            extended = self.extended_check.isChecked()
            
            if self.controller.send_frame(channel, can_id, data, remote_flag=remote, extern_flag=extended):
                ch_name = "CAN1" if channel == 0 else "CAN2"
                timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                msg = f"<span style='color: #e67e22;'>[{timestamp}] [发送 {ch_name}] ID=0x{can_id:X} 数据={self._format_data(data)}</span>"
                self.recv_text.append(msg)
        except Exception as e:
            QMessageBox.critical(self, "错误", f"发送异常: {e}")

    def _format_data(self, data):
        """格式化数据为十六进制字符串"""
        return ' '.join(f"{b:02X}" for b in data)

    def on_frame_received(self, frame):
        """处理接收到的CAN帧"""
        try:
            hide_display = self.send_only_check.isChecked()
            filter_motor = self.motor_filter_combo.currentData()
            
            # 解析帧
            self._frame_received_at = frame.get('host_rx_mono_ns', time.monotonic_ns())*1e-9
            motor_id = self.parse_frame(frame)
            if motor_id and filter_motor != 0 and filter_motor != motor_id:
                return

            # 显示日志
            if not hide_display:
                ch_name = f"CAN{frame['channel']}"
                timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                color = "#3498db" if frame['channel'] == 1 else "#e74c3c"
                data_str = self._format_data(frame['data'])
                msg = f"<span style='color: {color};'>[{timestamp}] [接收 {ch_name}] ID=0x{frame['id']:X} 数据={data_str}</span>"
                self.recv_text.append(msg)
        except Exception as e:
            print(f"Frame processing error: {e}")

    def _mark_position_feedback(self, motor_id):
        """Record only frames that contain an absolute/current joint position."""
        self._last_position_feedback_monotonic[motor_id] = getattr(
            self, '_frame_received_at', time.monotonic())

    def parse_frame(self, frame):
        """解析CAN帧，返回电机ID"""
        motor_id = None
        
        # 凌空协议 (0x146)
        if frame['id'] == 0x146:
            motor_id = 6
            if 6 not in self.motor_states:
                self.motor_states[6] = {'enabled': False, 'position': 0.0, 'velocity': 0.0,
                                        'torque': 0.0, 'mos_temp': 0, 'rotor_temp': 0,
                                        'error_state': 0, 'motor_status': 0x10,
                                        'bus_voltage': 0.0, 'bus_current': 0.0,
                                        'encoder_raw': 0}

            state = self.motor_states[6]
            data = frame['data']
            cmd = data[0] if len(data) >= 1 else 0

            if cmd in (0x9A, 0x9B) and len(data) >= 8:
                temp = int.from_bytes(bytes([data[1]]), 'little', signed=True)
                voltage = int.from_bytes(bytes(data[2:4]), 'little', signed=True) * 0.01
                current = int.from_bytes(bytes(data[4:6]), 'little', signed=True) * 0.01
                motor_status = data[6]
                error_state = data[7]

                state['rotor_temp'] = temp
                state['mos_temp'] = temp
                state['bus_voltage'] = voltage
                state['bus_current'] = current
                state['motor_status'] = motor_status
                state['error_state'] = error_state
                state['enabled'] = (motor_status & 0x10) == 0
            elif cmd in (0x9C, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8) and len(data) >= 8:
                temp = int.from_bytes(bytes([data[1]]), 'little', signed=True)
                power_or_iq = int.from_bytes(bytes(data[2:4]), 'little', signed=True)
                speed_dps = int.from_bytes(bytes(data[4:6]), 'little', signed=True)
                encoder_raw = int.from_bytes(bytes(data[6:8]), 'little', signed=False)

                state['rotor_temp'] = temp
                state['mos_temp'] = temp
                state['torque'] = float(power_or_iq)
                state['velocity'] = math.radians(float(speed_dps))
                state['encoder_raw'] = encoder_raw
            elif cmd == 0x94 and len(data) >= 8:
                angle_raw = int.from_bytes(bytes(data[4:8]), 'little', signed=False)
                pos_rad = math.radians(angle_raw * 0.01)
                if pos_rad > math.pi:
                    pos_rad -= 2.0 * math.pi
                state['raw_position'] = pos_rad
                state['position'] = self._apply_startup_zero(6, pos_rad)
                self._mark_position_feedback(6)
            elif cmd == 0x81:
                state['velocity'] = 0.0
            elif cmd == 0x80:
                state['enabled'] = False
                state['velocity'] = 0.0
            elif cmd == 0x88:
                state['enabled'] = True
            
            return motor_id
        
        # 泰威协议 (设备地址=5)
        if frame['id'] == 5:
            motor_id = 5
            if 5 not in self.motor_states:
                self.motor_states[5] = {'enabled': False, 'position': 0.0, 'velocity': 0.0, 'torque': 0.0, 'mos_temp': 0, 'rotor_temp': 0}
            state = self.motor_states[5]
            cmd = frame['data'][0] if len(frame['data']) >= 1 else 0

            if cmd == 0xA4 and len(frame['data']) >= 8:
                state['rotor_temp'] = frame['data'][1]
                q_current = int.from_bytes(bytes(frame['data'][2:4]), 'little', signed=True)
                speed_rpm = int.from_bytes(bytes(frame['data'][4:6]), 'little', signed=True)
                angle_raw = int.from_bytes(bytes(frame['data'][6:8]), 'little', signed=False)
                state['velocity'] = speed_rpm * 0.01 * (2 * np.pi / 60)
                state['torque'] = q_current * 0.001 * 0.1
                pos_rad = angle_raw * (2 * np.pi / 16384)
                if pos_rad > np.pi:
                    pos_rad -= 2 * np.pi
                state['raw_position'] = pos_rad
                state['position'] = self._apply_attachment_offset(5, pos_rad)
                self._mark_position_feedback(5)
                self._pos_initialized.add(5)
                if 5 in self.motor_params and 'mit' in self.motor_params[5]:
                    self.motor_params[5]['mit']['position'] = state['position']
                if self._pending_taiwei_mit_start:
                    self._pending_taiwei_mit_start = False
                    QTimer.singleShot(0, lambda: self.start_motor_control(5))

            elif cmd == 0xA3 and len(frame['data']) >= 7:
                angle_raw = int.from_bytes(bytes(frame['data'][1:3]), 'little', signed=False)
                pos_rad = angle_raw * (2 * np.pi / 16384)
                if pos_rad > np.pi:
                    pos_rad -= 2 * np.pi
                state['raw_position'] = pos_rad
                state['position'] = self._apply_attachment_offset(5, pos_rad)
                self._mark_position_feedback(5)
                self._pos_initialized.add(5)
                if 5 in self.motor_params and 'mit' in self.motor_params[5]:
                    self.motor_params[5]['mit']['position'] = state['position']
                if self._pending_taiwei_mit_start:
                    self._pending_taiwei_mit_start = False
                    QTimer.singleShot(0, lambda: self.start_motor_control(5))

            elif cmd == 0xF1 and len(frame['data']) >= 7:
                pos_raw = int.from_bytes(bytes(frame['data'][1:3]), 'big', signed=False)
                vel_12bit = (frame['data'][3] << 4) | ((frame['data'][4] >> 4) & 0x0F)
                tor_12bit = ((frame['data'][4] & 0x0F) << 8) | frame['data'][5]
                raw_position = (pos_raw / 65535.0) * 2 * 95.5 - 95.5
                state['raw_position'] = raw_position
                state['position'] = self._apply_attachment_offset(5, raw_position)
                self._mark_position_feedback(5)
                state['velocity'] = (vel_12bit / 4095.0) * 2 * 45.0 - 45.0
                state['torque'] = (tor_12bit / 4095.0) * 2 * 18.0 - 18.0
                state['enabled'] = bool(frame['data'][6] & 0x01)
                if frame['data'][6] & 0x02:
                    state['enabled'] = False
                self._pos_initialized.add(5)
                if 5 in self.motor_params and 'mit' in self.motor_params[5]:
                    self.motor_params[5]['mit']['position'] = state['position']
                if self._pending_taiwei_mit_start:
                    self._pending_taiwei_mit_start = False
                    QTimer.singleShot(0, lambda: self.start_motor_control(5))

            elif cmd == 0xAE and len(frame['data']) >= 8:
                state['rotor_temp'] = frame['data'][5]
                mos_temp = frame['data'][5]
                state['mos_temp'] = mos_temp
                fault = frame['data'][7]
                state['error_state'] = fault
                if fault != 0 and state['enabled']:
                    state['enabled'] = False

            return motor_id
        
        # 达妙协议 (跳过泰威ID=5)
        if frame['id'] != 5 and len(frame['data']) == 8:
            # 寄存器读取响应帧 (0x33) - 包含位置、温度等信息
            if frame['data'][2] == 0x33:
                import struct
                motor_id = frame['data'][0]
                rid = frame['data'][3]
                
                if motor_id not in self.motor_states:
                    self.motor_states[motor_id] = {'enabled': False, 'position': 0.0, 'velocity': 0.0, 
                                                    'torque': 0.0, 'mos_temp': 0, 'rotor_temp': 0}
                
                data_bytes = frame['data'][4:8]
                value = struct.unpack('<f', bytes(data_bytes))[0]
                state = self.motor_states[motor_id]
                
                if rid == 0x50:  # 电机当前位置
                    if not math.isfinite(value):
                        return motor_id
                    # 直接赋值，拒绝延迟
                    state['position'] = value
                    self._mark_position_feedback(motor_id)
                    self._confirm_motor_zero(motor_id, value, frame)
                    
                    
                elif rid == 0x3D:  # 驱动板温度
                    state['mos_temp'] = int(value)
                elif rid == 0x3E:  # 电机温度
                    state['rotor_temp'] = int(value)
                
                return motor_id
            
            # 传统反馈帧 - 包含速度、力矩、温度
            motor_id = frame['data'][0] & 0x0F
            if motor_id not in self.motor_states:
                self.motor_states[motor_id] = {'enabled': False, 'position': 0.0, 'velocity': 0.0, 
                                                'torque': 0.0, 'mos_temp': 0, 'rotor_temp': 0}
                                                
            state = self.motor_states[motor_id]
            vel_raw = (frame['data'][3] << 4) | ((frame['data'][4] >> 4) & 0x0F)
            torque_raw = ((frame['data'][4] & 0x0F) << 8) | frame['data'][5]
            
            # 直接赋值，剔除所有的低通滤波
            state['velocity'] = (vel_raw - 2047) / 201.0
            state['torque'] = (torque_raw - 2047) / 227.0
            state['mos_temp'] = frame['data'][6]
            state['rotor_temp'] = frame['data'][7]
            
            return motor_id
        
        return motor_id

    def _get_motor_channel(self, motor_id):
        try:
            if motor_id in self.motor_labels and 'channel' in self.motor_labels[motor_id]:
                ch = self.motor_labels[motor_id]['channel'].currentData()
                if ch is not None:
                    return ch
        except Exception:
            pass
        return 0

    def _get_mode_name(self, motor_id, mode=None):
        if mode is None:
            mode = self.motor_modes.get(motor_id, 0)
        if motor_id == 6:
            return KOTECH_MODE_NAMES.get(mode, "待机")
        return MODE_NAMES.get(mode, "未知")

    def _request_taiwei_position_refresh(self):
        if self.controller is None:
            return
        channel = self._get_motor_channel(5)
        if not (0 <= channel < len(self.controller.channels_init)):
            return
        if not self.controller.channels_init[channel]:
            return
        try:
            self.controller.send_frame(channel, 5, [0xA3], send_type=1)
            self.controller.send_frame(channel, 5, [0xA4], send_type=1)
        except Exception:
            pass

    @staticmethod
    def _normalize_kotech_target_rad(target_rad):
        tau = 2.0 * math.pi
        wrapped = math.fmod(float(target_rad), tau)
        if wrapped < 0.0:
            wrapped += tau
        return wrapped

    def _enter_kotech_standby(self, send_stop=True):
        self.motor_running[6] = False
        if 6 in self.motor_timers:
            self.motor_timers[6].stop()
        if send_stop and self.controller is not None and self.controller.device_opened:
            channel = self._get_motor_channel(6)
            if self.controller.channels_init[channel]:
                self.controller.send_frame(channel, 0x140 + 6, [0x81, 0, 0, 0, 0, 0, 0, 0], send_type=1)
            self.motor_states[6]['velocity'] = 0.0
        if 6 in self.motor_labels:
            mode_name = self._get_mode_name(6)
            self.motor_labels[6]['mode'].setText(f"模式: {mode_name} / 停止待机")

    def send_kotech_position_command(self, motor_id):
        if self.controller is None or motor_id != 6:
            return

        params = self.motor_params.get(motor_id, {}).get('kotech_position', {})
        target_rad = self._raw_startup_zero_position(
            motor_id, float(params.get('position', 0.0)))
        max_speed_dps = int(max(1.0, min(60000.0, float(params.get('max_speed_dps', KOTECH_DEFAULT_MAX_SPEED_DPS)))))

        target_wrapped = self._normalize_kotech_target_rad(target_rad)
        angle_control = int(round(math.degrees(target_wrapped) * 100.0))

        current_pos = self.motor_states.get(motor_id, {}).get('raw_position', 0.0)
        current_wrapped = self._normalize_kotech_target_rad(current_pos)
        delta = (target_wrapped - current_wrapped + math.pi) % (2.0 * math.pi) - math.pi
        spin_direction = 0x00 if delta >= 0.0 else 0x01

        data = [
            0xA6,
            spin_direction,
            max_speed_dps & 0xFF,
            (max_speed_dps >> 8) & 0xFF,
            angle_control & 0xFF,
            (angle_control >> 8) & 0xFF,
            (angle_control >> 16) & 0xFF,
            (angle_control >> 24) & 0xFF,
        ]
        channel = self._get_motor_channel(motor_id)
        self.controller.send_frame(channel, 0x140 + motor_id, data, send_type=1)

    def switch_motor_mode(self, motor_id):
        """切换电机控制模式"""
        if self.controller is None or motor_id not in self.motor_labels:
            return
        
        mode = self.motor_labels[motor_id]['mode_combo'].currentData()
        self.motor_modes[motor_id] = mode
        channel = self._get_motor_channel(motor_id)
        
        if motor_id <= 4:
            self.controller.send_frame(channel, 0x7FF, [motor_id, 0x00, 0x55, 0x0A, mode, 0, 0, 0], send_type=1)
            if self.motor_running.get(motor_id, False):
                self.motor_timers[motor_id].stop()
                if mode == 1:
                    self._update_master_control_timer()
                else:
                    self._update_master_control_timer()
                    self.motor_timers[motor_id].start(self._get_direct_control_interval_ms(motor_id))
        elif motor_id == 5 and mode == 1:
            self.controller.send_frame(channel, 5, [0xAF], send_type=1)
            time.sleep(0.01)
            if 5 in self._pos_initialized:
                current_pos = self.motor_states.get(5, {}).get('position', 0.0)
                self.motor_params[5]['mit']['position'] = current_pos
                if self.motor_running.get(motor_id, False):
                    self.send_taiwei_mit_command(motor_id)
            else:
                self._request_taiwei_position_refresh()
                print("[J5] MIT模式等待位置回读后再锁定当前位置，避免上位机重启时使用默认0位。")
            self.motor_states[5]['enabled'] = True
            if self.motor_running.get(motor_id, False):
                self.motor_timers[motor_id].stop()
                self.motor_timers[motor_id].start(self._get_direct_control_interval_ms(motor_id))
        elif motor_id == 5 and self.motor_running.get(motor_id, False):
            self.motor_timers[motor_id].stop()
            self.motor_timers[motor_id].start(self._get_direct_control_interval_ms(motor_id))
        elif motor_id == 6:
            if self.motor_running.get(motor_id, False):
                if mode == 3:
                    self.motor_timers[motor_id].stop()
                    self.motor_timers[motor_id].start(self._get_direct_control_interval_ms(motor_id))
                else:
                    self._enter_kotech_standby(send_stop=True)
            if mode == 3 and not self.motor_running.get(motor_id, False):
                self.motor_labels[motor_id]['mode'].setText(f"模式: {self._get_mode_name(motor_id, mode)} / 停止待机")
                return
        self.motor_labels[motor_id]['mode'].setText(f"模式: {self._get_mode_name(motor_id, mode)}")

    def enable_motor(self, motor_id):
        """使能电机"""
        if self.controller is None:
            return
        
        channel = self._get_motor_channel(motor_id)
        if motor_id <= 4:
            self.controller.send_frame(channel, motor_id, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC], send_type=1)
        elif motor_id == 5:
            self.controller.send_frame(channel, 5, [0xAF], send_type=1)
        else:
            self.controller.send_frame(channel, 0x146, [0x88, 0, 0, 0, 0, 0, 0, 0], send_type=1)
        
        self.motor_states[motor_id]['enabled'] = True
        self.update_motor_display(motor_id)

    def disable_motor(self, motor_id):
        if self.controller and self.controller.gravity_active:
            self.controller.release('operator disabled motor')
        if self._teleop_locked():
            self.controller.release('operator disabled motor')
            self.teleop_panel.stop()
        """失能电机"""
        if self.controller is None:
            return
        
        channel = self._get_motor_channel(motor_id)
        if motor_id <= 4:
            self.controller.send_frame(channel, motor_id, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD], send_type=1)
        elif motor_id == 5:
            self.controller.send_frame(channel, 5, [0xCF], send_type=1)
        else:
            self.controller.send_frame(channel, 0x146, [0x80, 0, 0, 0, 0, 0, 0, 0], send_type=1)
        
        self.motor_states[motor_id]['enabled'] = False
        self.update_motor_display(motor_id)

    def clear_error(self, motor_id):
        """清除电机错误"""
        if self.controller is None:
            return
        
        channel = self._get_motor_channel(motor_id)
        if motor_id <= 4:
            self.controller.send_frame(channel, motor_id, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB], send_type=1)
        elif motor_id == 5:
            self.controller.send_frame(channel, 5, [0xAF], send_type=1)
        else:
            self.controller.send_frame(channel, 0x146, [0x9B, 0, 0, 0, 0, 0, 0, 0], send_type=1)

    def save_zero(self, motor_id):
        """Save the hardware zero, then reconcile the model after a real readback."""
        if self.controller is None:
            return

        if motor_id in (5, 6):
            print(f"[J{motor_id}] 已改为启动自动置零，不再提供手动保存零点。")
            return
        if not self._motor_channels_ready([motor_id]):
            return
        if motor_id == 2 and self.j2_lock_enabled:
            QMessageBox.warning(self, "保存零点", "请先解除 J2 锁定，再保存电机零点。")
            return
        if motor_id in self._pending_motor_zero:
            return
        # Old position commands belong to the old encoder origin. Stop their
        # periodic transmission before changing it, and never auto-resume.
        self.stop_motor_control(motor_id)
        channel = self._get_motor_channel(motor_id)
        requested = time.monotonic()
        try:
            sent = self.controller.send_frame(channel, motor_id, [0xFF]*7+[0xFE], send_type=1)
        except Exception as exc:
            QMessageBox.warning(self, "保存零点失败", str(exc))
            return
        if not sent:
            QMessageBox.warning(self, "保存零点失败", f"J{motor_id} 零点指令发送失败；原标定未修改。")
            return
        self._pending_motor_zero[motor_id] = {'requested': requested, 'channel': channel}
        button = self.motor_labels[motor_id]['zero_button']
        button.setText("等待零位回读…")
        button.setEnabled(False)
        self._refresh_teleop()
        try:
            self.controller.send_frame(channel, 0x7FF, [motor_id, 0, 0x33, 0x50, 0, 0, 0, 0], send_type=1)
        except Exception as exc:
            print(f"[J{motor_id}零位] 请求回读失败，等待周期查询：{exc}")

    def _finish_motor_zero(self, motor_id, message):
        self._pending_motor_zero.pop(motor_id, None)
        button = self.motor_labels[motor_id]['zero_button']
        button.setEnabled(True)
        button.setText("保存零点")
        button.setToolTip(message)
        print(f"[J{motor_id}零位] {message}")

    def _check_motor_zero_timeouts(self):
        now = time.monotonic()
        for motor_id, pending in list(self._pending_motor_zero.items()):
            if now-pending['requested'] > MOTOR_ZERO_READBACK_TIMEOUT_S:
                message = f"J{motor_id} 未收到归零后的有效位置回读；原标定未修改，请检查反馈后重试。"
                self._finish_motor_zero(motor_id, message)
                QMessageBox.warning(self, "保存零点未确认", message)

    def _confirm_motor_zero(self, motor_id, position, frame):
        pending = self._pending_motor_zero.get(motor_id)
        if pending is None:
            return
        received = frame.get('host_rx_mono_ns', time.monotonic_ns())*1e-9
        if (received <= pending['requested'] or received-pending['requested'] > MOTOR_ZERO_READBACK_TIMEOUT_S or
                frame.get('channel') != pending['channel']+1 or
                abs(position) > MOTOR_ZERO_READBACK_TOLERANCE_RAD):
            return
        # The hardware origin is now this joint's chosen model zero. Retaining
        # the previous gravity offset would subtract it a second time (J2-J4).
        old_offset = self.gravity_offsets[motor_id]
        self.gravity_offsets[motor_id] = 0.0
        self.calibration_updated_at = datetime.now().isoformat(timespec='seconds')
        self._refresh_motor_limit_cache()
        save_error = None
        try:
            self._save_calibration_config()
        except OSError as exc:
            # The hardware origin has changed even if the file cannot be
            # written. Keep the live coordinates correct, but block calibrated
            # control until the operator can persist a new calibration.
            self.gravity_calibrated = False
            save_error = f"硬件零位已确认，但本机标定保存失败：{exc}；请修复文件后重新标定。"
        for mode in ('mit', 'pos_vel'):
            self.motor_params[motor_id][mode]['position'] = 0.0
        self._finish_motor_zero(motor_id, f"位置回读已确认，模型零偏 {old_offset:+.4f} → 0；持续发送保持停止。")
        self._update_calibration_status_ui()
        self.compute_gravity()
        self.update_motor_display(motor_id)
        self._refresh_teleop()
        if save_error:
            QMessageBox.warning(self, "标定保存失败", save_error)

    def start_all_motors(self):
        """全部电机开始发送"""
        for motor_id in range(1, 7):
            if motor_id in self.motor_timers:
                self.start_motor_control(motor_id)
        print("[发送] 全部电机已开始发送")

    def stop_all_motors(self):
        if self.controller and self.controller.gravity_active:
            self.controller.release('operator stopped all motors')
        if self._teleop_locked():
            self.controller.release('operator stopped all motors')
            self.teleop_panel.stop()
        for motor_id in range(1, 7):
            if motor_id in self.motor_timers:
                self.stop_motor_control(motor_id)
        print("[发送] 全部电机已停止发送")

    def confirm_param(self, motor_id, key, value, mode='mit'):
        """确认参数"""
        try:
            if mode == 'mit':
                self.motor_params[motor_id]['mit'][key] = float(value)
            else:
                self.motor_params[motor_id][mode][key] = float(value)
        except ValueError:
            QMessageBox.warning(self, "警告", f"参数 {key} 格式错误")

    def send_mit_command(self, motor_id):
        if self.controller is None or motor_id not in self.motor_params:
            return

        mit = self.motor_params[motor_id]['mit']
        
        # 【修复】：用局部变量提取目标，绝不能污染 mit 字典里的插值轨迹
        target_pos = mit['position']
        target_vel = mit['velocity']
        kp_val = mit['kp']
        kd_val = mit['kd']
        tau_user = mit['torque']
        tau_g = 0.0
        torque_target = tau_user
        
        if self.gravity_enabled:
            tau_g = self.gravity_torques.get(motor_id, 0.0)
            torque_target += tau_g

        if self._soft_limit_available(motor_id):
            lo, hi = self._get_motor_limits(motor_id)
            cur = self.motor_states[motor_id]['position']
            wall_margin = 0.15
            kp_wall = 0.0
            if cur < lo + wall_margin:
                kp_wall = (lo + wall_margin - cur) * 4.0
                target_pos = lo  # 【修复】只改局部变量
            elif cur > hi - wall_margin:
                kp_wall = (cur - hi + wall_margin) * 4.0
                target_pos = hi  # 【修复】只改局部变量
            kp_wall = min(3.0, kp_wall)
            if kp_wall > kp_val:
                kp_val = kp_wall
                kd_val = max(kd_val, 0.08)
                tau_g = self.gravity_torques.get(motor_id, 0.0)
                torque_target = tau_g

        SAFE_TORQUE_LIMIT = 10.0
        if torque_target > SAFE_TORQUE_LIMIT:
            torque_target = SAFE_TORQUE_LIMIT
        elif torque_target < -SAFE_TORQUE_LIMIT:
            torque_target = -SAFE_TORQUE_LIMIT
        # 这里使用 target_pos 和 target_vel
        pos = self.float_to_uint(target_pos, -12.5, 12.5, 16)
        vel = self.float_to_uint(target_vel, -45, 45, 12)
        kp = self.float_to_uint(kp_val, 0, 500, 12)
        kd = self.float_to_uint(kd_val, 0, 5, 12)
        tor = self.float_to_uint(torque_target, -18, 18, 12)

        data = [
            (pos >> 8) & 0xFF, pos & 0xFF,
            (vel >> 4) & 0xFF, ((vel & 0xF) << 4) | ((kp >> 8) & 0xF),
            kp & 0xFF,
            (kd >> 4) & 0xFF, ((kd & 0xF) << 4) | ((tor >> 8) & 0xF),
            tor & 0xFF
        ]
        
        channel = self._get_motor_channel(motor_id)
        self.controller.send_frame(channel, motor_id, data, send_type=1)

    def send_pos_vel_command(self, motor_id):
        """发送位置速度指令 (遵循V1.4手册协议)"""
        if self.controller is None:
            return

        params = self.motor_params[motor_id]['pos_vel']
        channel = self._get_motor_channel(motor_id)

        if motor_id == 5:
            # 泰威电机逻辑保持不变
            raw_target = self._raw_attachment_position(5, params['position'])
            pos_count = int(raw_target * 16384 / (2 * np.pi))
            data = [0xC2,
                    pos_count & 0xFF, (pos_count >> 8) & 0xFF,
                    (pos_count >> 16) & 0xFF, (pos_count >> 24) & 0xFF]
            self.controller.send_frame(channel, motor_id, data, send_type=1)
        else:
            # 达妙电机 PV 模式逻辑 (0x100 + ID，直接传 float 字节)
            import struct
            pos = float(params['position'])
            vel = float(params['velocity'])
            
            # 使用 struct.pack 打包为 4字节 float (小端模式 '<f')
            pos_bytes = struct.pack('<f', pos)
            vel_bytes = struct.pack('<f', vel)
            
            # 组合成 8 字节的列表
            data = list(pos_bytes + vel_bytes)
            
            # 帧 ID 加上 0x100 偏移
            self.controller.send_frame(channel, 0x100 + motor_id, data, send_type=1)

    def send_taiwei_mit_command(self, motor_id):
        """发送泰威MIT指令"""
        if self.controller is None:
            return

        channel = self._get_motor_channel(motor_id)

        params = self.motor_params.get(motor_id, {})
        mit = params.get('mit', DEFAULT_MIT_PARAMS.copy())
        taiwei_params = params.get('taiwei', DEFAULT_TAIWEI_PARAMS.copy())

        target_position = mit['position']
        if motor_id == 5:
            target_position = self._raw_attachment_position(5, target_position)

        pos = self.float_to_uint(target_position, -taiwei_params['pos_max'], taiwei_params['pos_max'], 16)
        vel = self.float_to_uint(mit['velocity'], -taiwei_params['vel_max'], taiwei_params['vel_max'], 12)
        kp_val = mit['kp']
        kd_val = mit['kd']
        torque_target = mit['torque']
        if self.gravity_enabled:
            gravity_add = self.gravity_torques.get(motor_id, 0.0)
            torque_target += gravity_add

        kp = self.float_to_uint(kp_val, 0, 500, 12)
        kd = self.float_to_uint(kd_val, 0, 5, 12)
        tor = self.float_to_uint(torque_target, -taiwei_params['t_max'], taiwei_params['t_max'], 12)
        
        data = [
            (pos >> 8) & 0xFF, pos & 0xFF,
            (vel >> 4) & 0xFF, ((vel & 0xF) << 4) | ((kp >> 8) & 0xF),
            kp & 0xFF,
            (kd >> 4) & 0xFF, ((kd & 0xF) << 4) | ((tor >> 8) & 0xF),
            tor & 0xFF
        ]
        
        self.controller.send_frame(channel, 0x405, data, send_type=1)

    def send_motor_command(self, motor_id):
        """持续发送电机控制指令"""
        if not self.motor_running.get(motor_id, False) or self.controller is None:
            return

        mode = self.motor_modes.get(motor_id, 0)
        if motor_id == 6:
            if mode == 3:
                self.send_kotech_position_command(motor_id)
            return

        if mode == 1:
            if motor_id <= 4:
                self.send_mit_command(motor_id)
                return
            if motor_id == 5:
                self.send_taiwei_mit_command(motor_id)
            else:
                self.send_mit_command(motor_id)
        elif mode == 2:
            self.send_pos_vel_command(motor_id)

    def _has_active_master_mit(self):
        for motor_id in range(1, 5):
            if self.motor_running.get(motor_id, False) and self.motor_modes.get(motor_id, 0) == 1:
                return True
        return False

    def _get_direct_control_interval_ms(self, motor_id):
        if motor_id == 5:
            return self.taiwei_control_interval_ms
        if motor_id == 6:
            return self.kotech_control_interval_ms
        return 30

    def _update_master_control_timer(self):
        if self.master_control_timer is None:
            return
        if self.controller.gravity_active:
            self.master_control_timer.stop()
        elif self._has_active_master_mit():
            if not self.master_control_timer.isActive():
                self.master_control_timer.start(self.master_mit_interval_ms)
        elif self.master_control_timer.isActive():
            self.master_control_timer.stop()

    def _send_master_mit_batch(self):
        if self.controller and self.controller.gravity_active:
            return
        if self.controller is None or not self._has_active_master_mit():
            self._update_master_control_timer()
            return

        self.compute_gravity()
        self._last_gravity_time = time.time()
        for motor_id in range(1, 5):
            if self.motor_running.get(motor_id, False) and self.motor_modes.get(motor_id, 0) == 1:
                self.send_mit_command(motor_id)

    def start_motor_control(self, motor_id):
        """开始持续控制电机"""
        if self.controller is None:
            return

        if motor_id == 6:
            mode = self.motor_labels[motor_id]['mode_combo'].currentData()
            self.motor_modes[motor_id] = mode
            if mode != 3:
                print("[J6] 当前仅支持位置闭环的连续控制，请切换到[位置闭环]模式。")
                self._enter_kotech_standby(send_stop=False)
                return
        elif motor_id == 5:
            mode = self.motor_labels[motor_id]['mode_combo'].currentData()
            if mode == 1 and 5 not in self._pos_initialized:
                self._pending_taiwei_mit_start = True
                self._request_taiwei_position_refresh()
                print("[J5] 尚未收到位置回读，先请求A3/A4反馈，收到后再自动进入MIT保持。")
                return
        
        self.motor_running[motor_id] = True
        
        # 清空速度和力矩的历史数据，避免显示之前的旧数据
        
        # 记录开始时间，用于跳过初始抖动

        mode = self.motor_labels[motor_id]['mode_combo'].currentData()
        self.motor_modes[motor_id] = mode
        self.motor_timers[motor_id].stop()
        if motor_id <= 4 and mode == 1:
            self._update_master_control_timer()
        else:
            if motor_id <= 4:
                self._update_master_control_timer()
            self.motor_timers[motor_id].start(self._get_direct_control_interval_ms(motor_id))

        channel = self._get_motor_channel(motor_id)

        if motor_id <= 4:
            self.controller.send_frame(channel, 0x7FF, [motor_id, 0x00, 0x55, 0x0A, mode, 0, 0, 0], send_type=1)

    def stop_motor_control(self, motor_id):
        if self.controller and self.controller.gravity_active:
            self.controller.release('operator stopped motor')
        if self._teleop_locked():
            self.controller.release('operator stopped motor')
            self.teleop_panel.stop()
        """停止持续控制电机"""
        self.motor_running[motor_id] = False
        self.motor_timers[motor_id].stop()
        if motor_id == 6:
            self._enter_kotech_standby(send_stop=True)
            return
        if motor_id <= 4:
            self._update_master_control_timer()

    @staticmethod
    def float_to_uint(value, min_val, max_val, bits):
        """浮点数转无符号整数"""
        value = max(min(value, max_val), min_val)
        span = max_val - min_val
        return int((value - min_val) * ((2 ** bits) - 1) / span)

    @staticmethod
    def _default_q_limits():
        return {
            1: (-3.14, 3.14),
            2: (-1.57, 0.3),
            3: (-0.3, 5.24),
            4: (-5.24, 0.3),
        }

    @staticmethod
    def _wrap_to_pi(angle):
        wrapped = (float(angle) + math.pi) % (2.0 * math.pi) - math.pi
        if wrapped <= -math.pi:
            wrapped += 2.0 * math.pi
        return wrapped

    def _build_default_calibration_data(self):
        return {
            'calibrated': False,
            'updated_at': None,
            'gravity_offsets': {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0},
            'attachment_offsets': {5: 0.0},
        }

    def _normalize_offset_map(self, raw_offsets):
        normalized = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        if not isinstance(raw_offsets, dict):
            return normalized
        for motor_id in GRAVITY_OFFSET_JOINT_IDS:
            value = raw_offsets.get(motor_id, raw_offsets.get(str(motor_id), 0.0))
            try:
                normalized[motor_id] = float(value)
            except (TypeError, ValueError):
                normalized[motor_id] = 0.0
        # J1 保持机械零位语义，不参与重力零位标定偏置。
        normalized[1] = 0.0
        return normalized

    def _normalize_attachment_offset_map(self, raw_offsets):
        normalized = {5: 0.0}
        if not isinstance(raw_offsets, dict):
            return normalized
        value = raw_offsets.get(5, raw_offsets.get('5', 0.0))
        try:
            normalized[5] = self._wrap_to_pi(float(value))
        except (TypeError, ValueError):
            normalized[5] = 0.0
        return normalized

    def _format_offsets(self):
        return " ".join(
            f"J{motor_id}={self.gravity_offsets.get(motor_id, 0.0):+.4f}"
            for motor_id in range(1, 5)
        )

    def _write_calibration_file(self, data):
        os.makedirs(os.path.dirname(self.calibration_path), exist_ok=True)
        with open(self.calibration_path, 'w', encoding='utf-8') as fh:
            yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)

    def _load_joint_limits_from_model(self):
        self.joint_limits = self._default_q_limits()
        if self.pin_model is None:
            return

        for motor_id in range(1, min(5, self.pin_model.nq + 1)):
            idx = motor_id - 1
            lo = float(self.pin_model.lowerPositionLimit[idx])
            hi = float(self.pin_model.upperPositionLimit[idx])
            if not np.isfinite(lo) or not np.isfinite(hi) or lo >= hi:
                continue
            self.joint_limits[motor_id] = (lo, hi)

        limit_text = " ".join(
            f"J{motor_id}=[{lo:+.2f},{hi:+.2f}]"
            for motor_id, (lo, hi) in sorted(self.joint_limits.items())
        )
        print(f"[关节限位] q空间限位: {limit_text}")

    def _load_calibration_config(self):
        data = self._build_default_calibration_data()
        should_rewrite = False
        should_reset_attachment_offset = False
        try:
            if os.path.exists(self.calibration_path):
                with open(self.calibration_path, 'r', encoding='utf-8') as fh:
                    loaded = yaml.safe_load(fh) or {}
                if isinstance(loaded, dict):
                    data.update({
                        'calibrated': bool(loaded.get('calibrated', False)),
                        'updated_at': loaded.get('updated_at'),
                        'gravity_offsets': self._normalize_offset_map(
                            loaded.get('gravity_offsets', {})),
                        'attachment_offsets': self._normalize_attachment_offset_map(
                            loaded.get('attachment_offsets', {})),
                    })
                    raw_offsets = loaded.get('gravity_offsets', {})
                    j1_raw = raw_offsets.get(1, raw_offsets.get('1', 0.0)) if isinstance(raw_offsets, dict) else 0.0
                    try:
                        should_rewrite = abs(float(j1_raw)) > 1e-9
                    except (TypeError, ValueError):
                        should_rewrite = False
                    raw_attachment = loaded.get('attachment_offsets', {})
                    if isinstance(raw_attachment, dict):
                        try:
                            should_reset_attachment_offset = abs(float(
                                raw_attachment.get(5, raw_attachment.get('5', 0.0))
                            )) > 1e-9
                        except (TypeError, ValueError):
                            should_reset_attachment_offset = False
            else:
                self._write_calibration_file(data)
        except Exception as exc:
            print(f"[重力标定] 读取失败，回退默认配置: {exc}")
            self._write_calibration_file(data)

        self.gravity_offsets = data['gravity_offsets']
        # J5 现阶段改为完全信任泰威驱动板持久化零位，不再跨重启保留软件偏置，
        # 避免和 0xB1 的硬件零点叠加后产生固定偏置。
        self.attachment_offsets = {5: 0.0}
        self.gravity_calibrated = bool(data.get('calibrated', False))
        self.calibration_updated_at = data.get('updated_at')
        self._uncalibrated_soft_limit_warned.clear()
        self._refresh_motor_limit_cache()

        if should_rewrite:
            print("[重力标定] 检测到历史 J1 offset，已自动清零以保持复位零点一致。")
            self._save_calibration_config()
        elif should_reset_attachment_offset:
            print("[J5零位] 检测到历史软件偏置，已自动清零并改为信任驱动板硬件零位。")
            self._save_calibration_config()

        status = "已加载" if self.gravity_calibrated else "未标定"
        print(f"[重力标定] {status}: {self.calibration_path}")
        print(f"[重力标定] offsets: {self._format_offsets()}")
        if not self.gravity_calibrated:
            print("[重力标定] J2-J4 软件限位已禁用，请先保存新的重力零位。")

    def _save_calibration_config(self):
        data = self._build_default_calibration_data()
        data['calibrated'] = bool(self.gravity_calibrated)
        data['updated_at'] = self.calibration_updated_at
        data['gravity_offsets'] = {1: 0.0}
        for motor_id in GRAVITY_OFFSET_JOINT_IDS:
            data['gravity_offsets'][motor_id] = float(
                self.gravity_offsets.get(motor_id, 0.0))
        data['attachment_offsets'] = {
            5: 0.0,
        }
        self._write_calibration_file(data)

    def _update_calibration_status_ui(self):
        if self.gravity_calibrated:
            updated = self.calibration_updated_at or "未知时间"
            if self.soft_limits_enabled:
                text = f"重力零位: 已标定 ({updated}) | 软件限位: 开"
                style = "color: #27ae60; font-weight: bold;"
                hint = "重力零位已加载，J2-J4 软件限位已启用"
                hint_style = "color: #27ae60; font-weight: bold; font-size: 13px;"
            else:
                text = f"重力零位: 已标定 ({updated}) | 软件限位: 关"
                style = "color: #f39c12; font-weight: bold;"
                hint = "当前软件限位已关闭，便于调试手感"
                hint_style = "color: #f39c12; font-weight: bold; font-size: 13px;"
        else:
            text = "重力零位: 未标定，J2-J4软件限位已禁用"
            style = "color: #e67e22; font-weight: bold;"
            hint = "请摆到新URDF零位后点击[保存当前姿态为重力零位]"
            hint_style = "color: #e67e22; font-weight: bold; font-size: 13px;"

        if hasattr(self, 'calibration_status_label'):
            self.calibration_status_label.setText(text)
            self.calibration_status_label.setStyleSheet(style)
        if hasattr(self, 'home_status_label') and not self.controller.gravity_active:
            if self.j2_lock_enabled:
                hint = f"{hint} | J2锁定={self.j2_lock_label}"
            self.home_status_label.setText(hint)
            self.home_status_label.setStyleSheet(hint_style)

    def _on_soft_limit_toggled(self, checked):
        self.soft_limits_enabled = bool(checked)
        state = "开启" if self.soft_limits_enabled else "关闭"
        print(f"[软件限位] 已{state}")
        self._update_calibration_status_ui()

    def _get_j2_lock_q_target(self):
        return float(self.j2_lock_options.get(self.j2_lock_label, 0.0))

    def _on_j2_lock_toggled(self, checked):
        self.j2_lock_enabled = bool(checked)
        state = "开启" if self.j2_lock_enabled else "关闭"
        print(f"[J2锁定] 已{state}，目标={self.j2_lock_label}")
        self._apply_j2_lock_state()
        self._update_calibration_status_ui()

    def _on_j2_lock_target_changed(self, text):
        if text in self.j2_lock_options:
            self.j2_lock_label = text
            print(f"[J2锁定] 目标切换为 {text}")
            self._apply_j2_lock_state()
            self._update_calibration_status_ui()

    def _apply_j2_lock_target(self):
        if 2 not in self.motor_params:
            return
        target = self.q_to_motor_position(2, self._get_j2_lock_q_target())
        target = self._clamp_motor_target(2, target)
        self.motor_params[2]['pos_vel']['position'] = target
        self.motor_params[2]['pos_vel']['velocity'] = self.j2_lock_velocity

    def _apply_j2_lock_state(self):
        if 2 not in self.motor_params:
            return
        if self.j2_lock_enabled:
            self._apply_j2_lock_target()
            combo = self.motor_labels.get(2, {}).get('mode_combo')
            if combo is not None:
                idx = combo.findData(2)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
            if self.controller is not None:
                if self.motor_modes.get(2) != 2:
                    self.switch_motor_mode(2)
                    time.sleep(0.05)
                    self.enable_motor(2)
                elif not self.motor_states.get(2, {}).get('enabled', False):
                    self.enable_motor(2)
                if not self.motor_running.get(2):
                    self.start_motor_control(2)
        else:
            mit = self.motor_params[2]['mit']
            mit['position'] = self.motor_states.get(2, {}).get('position', mit.get('position', 0.0))
            mit['velocity'] = 0.0
            mit['kp'] = 0.0
            mit['kd'] = self.mit_overrides.get(2, {}).get('kd', 0.02)
            mit['torque'] = 0.0
            combo = self.motor_labels.get(2, {}).get('mode_combo')
            if combo is not None:
                idx = combo.findData(1)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
            if self.controller is not None:
                if self.motor_modes.get(2) != 1:
                    self.switch_motor_mode(2)
                    time.sleep(0.05)
                    self.enable_motor(2)
                elif not self.motor_states.get(2, {}).get('enabled', False):
                    self.enable_motor(2)
                if not self.motor_running.get(2):
                    self.start_motor_control(2)

    def reload_gravity_calibration(self):
        self._load_calibration_config()
        self._update_calibration_status_ui()
        self.compute_gravity()
        QMessageBox.information(self, "重力标定", "已重新加载重力零位标定。")

    def capture_current_pose_as_gravity_zero(self):
        if self.controller is None:
            QMessageBox.warning(self, "警告", "请先打开 CAN 设备并读取当前关节位置。")
            return

        self.gravity_offsets[1] = 0.0
        for motor_id in GRAVITY_OFFSET_JOINT_IDS:
            self.gravity_offsets[motor_id] = float(
                self.motor_states.get(motor_id, {}).get('position', 0.0))

        self.gravity_calibrated = True
        self.calibration_updated_at = datetime.now().isoformat(timespec='seconds')
        self._uncalibrated_soft_limit_warned.clear()
        self._refresh_motor_limit_cache()
        self._save_calibration_config()
        self._update_calibration_status_ui()
        self.compute_gravity()

        print(f"[重力标定] 已保存新零位: {self._format_offsets()}")
        QMessageBox.information(
            self,
            "重力标定",
            "已将当前姿态保存为重力零位，J2-J4 软件限位和重力补偿已刷新。",
        )

    def motor_to_q(self, motor_id, motor_pos=None):
        if motor_pos is None:
            motor_pos = self.motor_states.get(motor_id, {}).get('position', 0.0)
        offset = self.gravity_offsets.get(motor_id, 0.0)
        sign = self.urdf_signs.get(motor_id, 1.0)
        q = (float(motor_pos) - offset) * sign
        equivalent = self._equivalent_q_in_joint_limits(motor_id, q)
        return q if equivalent is None else equivalent

    def _equivalent_q_in_joint_limits(self, motor_id, q):
        """Return the 2*pi-equivalent angle inside this joint's URDF interval.

        J2-J4 have asymmetric intervals, so a generic [-pi, pi] wrap would
        describe a different pose for some valid encoder branches.  A value is
        only transformed when exactly equivalent modulo one revolution and
        inside the configured interval.
        """
        limits = self.joint_limits.get(motor_id)
        if limits is None or not math.isfinite(q):
            return None
        lo, hi = limits
        period = 2.0 * math.pi
        lower_turn = math.ceil((lo - q) / period)
        upper_turn = math.floor((hi - q) / period)
        if lower_turn > upper_turn:
            return None
        candidates = [q + period * turn for turn in range(lower_turn, upper_turn + 1)]
        # All configured intervals are no wider than one turn.  Retaining this
        # tie-breaker keeps behavior deterministic if a future model changes.
        return min(candidates, key=lambda value: abs(value - q))

    def _apply_attachment_offset(self, motor_id, raw_pos):
        logical_pos = float(raw_pos)
        if motor_id in self.attachment_offsets:
            logical_pos = self._wrap_to_pi(
                logical_pos - float(self.attachment_offsets.get(motor_id, 0.0)))
        return self._apply_startup_zero(motor_id, logical_pos)

    def _raw_attachment_position(self, motor_id, logical_pos):
        raw_pos = self._raw_startup_zero_position(motor_id, logical_pos)
        if motor_id not in self.attachment_offsets:
            return raw_pos
        return self._wrap_to_pi(
            raw_pos + float(self.attachment_offsets.get(motor_id, 0.0)))

    def _apply_startup_zero(self, motor_id, raw_pos):
        if motor_id not in self.startup_zero_offsets:
            return float(raw_pos)
        raw_pos = float(raw_pos)
        zero = self.startup_zero_offsets.get(motor_id)
        if zero is None:
            self.startup_zero_offsets[motor_id] = raw_pos
            zero = raw_pos
            print(f"[J{motor_id}零位] 启动自动置零，参考位置={zero:+.4f} rad")
        return self._wrap_to_pi(raw_pos - float(zero))

    def _raw_startup_zero_position(self, motor_id, logical_pos):
        if motor_id not in self.startup_zero_offsets:
            return float(logical_pos)
        zero = self.startup_zero_offsets.get(motor_id)
        if zero is None:
            return float(logical_pos)
        return self._wrap_to_pi(float(logical_pos) + float(zero))

    def _angular_error(self, current, target):
        return abs(self._wrap_to_pi(float(current) - float(target)))

    def _rebase_attachment_target(self, motor_id, logical_target, old_offset, new_offset):
        if motor_id not in self.attachment_offsets:
            return float(logical_target)
        raw_target = self._wrap_to_pi(float(logical_target) + float(old_offset))
        return self._wrap_to_pi(raw_target - float(new_offset))

    def motor_velocity_to_q(self, motor_id, motor_vel=None):
        if motor_vel is None:
            motor_vel = self.motor_states.get(motor_id, {}).get('velocity', 0.0)
        sign = self.urdf_signs.get(motor_id, 1.0)
        return float(motor_vel) * sign

    def q_to_motor_position(self, motor_id, q_pos):
        sign = self.urdf_signs.get(motor_id, 1.0)
        if abs(sign) < 1e-8:
            return float(q_pos)
        offset = self.gravity_offsets.get(motor_id, 0.0)
        return float(q_pos) / sign + offset

    def q_to_motor_limit(self, motor_id, q_lo, q_hi):
        m0 = self.q_to_motor_position(motor_id, q_lo)
        m1 = self.q_to_motor_position(motor_id, q_hi)
        return (min(m0, m1), max(m0, m1))

    def _refresh_motor_limit_cache(self):
        self.motor_joint_limits = {}
        for motor_id, (q_lo, q_hi) in self.joint_limits.items():
            self.motor_joint_limits[motor_id] = self.q_to_motor_limit(
                motor_id, q_lo, q_hi)

    def _soft_limit_available(self, motor_id):
        if not self.soft_limits_enabled:
            return False
        if motor_id not in self.joint_limits:
            return False
        if motor_id in (2, 3, 4) and not self.gravity_calibrated:
            if motor_id not in self._uncalibrated_soft_limit_warned:
                print(f"[软件限位] J{motor_id} 未完成重力零位标定，暂不启用该关节的软件限位。")
                self._uncalibrated_soft_limit_warned.add(motor_id)
            return False
        return True

    def _get_motor_limits(self, motor_id):
        if motor_id not in self.motor_joint_limits and motor_id in self.joint_limits:
            q_lo, q_hi = self.joint_limits[motor_id]
            self.motor_joint_limits[motor_id] = self.q_to_motor_limit(
                motor_id, q_lo, q_hi)
        return self.motor_joint_limits.get(motor_id, (-3.14, 3.14))

    def _clamp_motor_target(self, motor_id, target):
        if not self._soft_limit_available(motor_id):
            return float(target)
        lo, hi = self._get_motor_limits(motor_id)
        return max(lo, min(hi, float(target)))

    def compute_gravity(self):
        """计算当前关节位置下的重力力矩"""
        if not self.gravity_enabled or self.pin_model is None:
            return
        try:
            nq = self.pin_model.nq
            q = getattr(self, '_gravity_q_buf', None)
            if q is None or len(q) != nq:
                self._gravity_q_buf = np.zeros(nq)
                q = self._gravity_q_buf
            q.fill(0.0)
            for motor_id in range(1, min(nq, 4) + 1):
                if motor_id in self.motor_states:
                    q[motor_id - 1] = self.motor_to_q(motor_id)

            g = pin.computeGeneralizedGravity(self.pin_model, self.pin_data, q)
            self.gravity_torques = {}

            for motor_id in range(1, nq + 1):
                idx = motor_id - 1
                if motor_id in (2, 3, 4) and idx < len(g):
                    raw_torque = float(g[idx])
                    gain = self.gravity_gains.get(motor_id, 1.0)
                    sign = self.urdf_signs.get(motor_id, 1.0)
                    target = raw_torque * gain * sign
                    self._gravity_filtered[motor_id] = target
                    self.gravity_torques[motor_id] = target
                else:
                    self.gravity_torques[motor_id] = 0.0

            self._gravity_diag_counter += 1
            if self._gravity_diag_counter % 25 == 0:
                diag = " ".join(
                    f"J{mid}:motor={self.motor_states[mid]['position']:+.3f}->q={q[mid-1]:+.3f}"
                    for mid in (2, 3, 4)
                    if mid - 1 < len(q)
                )
                grav = " ".join(
                    f"g{mid}={self.gravity_torques.get(mid, 0.0):+.4f}"
                    for mid in (2, 3, 4)
                )
                print(f"[重力诊断] offsets[{self._format_offsets()}] {diag} {grav}")

        except Exception as e:
            print(f"[重力补偿] 计算失败: {e}")

     

    def send_query_commands(self):
        """定期发送查询指令"""
        if self.controller is None or self._query_running:
            return
        self._query_running = True
        try:
            self._query_cycle += 1
            kotech_channel = self._get_motor_channel(6)
            if (0 <= kotech_channel < len(self.controller.channels_init)
                    and self.controller.channels_init[kotech_channel]):
                if self._query_cycle % self.kotech_feedback_query_interval_div == 0:
                    try:
                        self.controller.send_frame(kotech_channel, 0x146, [0x9C, 0, 0, 0, 0, 0, 0, 0], send_type=1)
                    except Exception:
                        pass
                if self._query_cycle % self.kotech_angle_query_interval_div == 0:
                    try:
                        self.controller.send_frame(kotech_channel, 0x146, [0x94, 0, 0, 0, 0, 0, 0, 0], send_type=1)
                    except Exception:
                        pass
                if self._query_cycle % self.kotech_status_query_interval_div == 0:
                    try:
                        self.controller.send_frame(kotech_channel, 0x146, [0x9A, 0, 0, 0, 0, 0, 0, 0], send_type=1)
                    except Exception:
                        pass

            taiwei_channel = self._get_motor_channel(5)
            if (0 <= taiwei_channel < len(self.controller.channels_init)
                    and self.controller.channels_init[taiwei_channel]):
                if self._query_cycle % self.taiwei_feedback_query_interval_div == 0:
                    try:
                        self.controller.send_frame(taiwei_channel, 5, [0xA4], send_type=1)
                    except Exception:
                        pass
                if self._query_cycle % self.taiwei_abs_pos_query_interval_div == 0:
                    try:
                        self.controller.send_frame(taiwei_channel, 5, [0xA3], send_type=1)
                    except Exception:
                        pass

            for motor_id in range(1, 5):
                rids = [0x50]
                if self._query_cycle % 10 == 0:
                    rids.extend([0x3D, 0x3E])
                for rid in rids:
                    data = [motor_id & 0xFF, (motor_id >> 8) & 0xFF, 0x33, rid, 0, 0, 0, 0]
                    for channel in [0, 1]:
                        if self.controller.channels_init[channel]:
                            try:
                                self.controller.send_frame(channel, 0x7FF, data, send_type=1)
                            except Exception:
                                pass

        finally:
            self._query_running = False

    def restore_mit_mode(self):
        """一键切回 MIT 模式，恢复主手的默认重力补偿漂浮状态"""
        if not self.gravity_calibrated:
            QMessageBox.warning(self, '重力补偿不可用', '请先完成主臂重力零位标定')
            return
        if not self.j2_lock_enabled:
            try:
                self._start_local_gravity()
            except (ValueError, OSError) as exc:
                QMessageBox.warning(self, '重力补偿不可用', str(exc))
            return
        if not self._motor_channels_ready(range(1, 6)):
            return
        if self.pin_model is None or self.pin_data is None:
            QMessageBox.warning(self, "重力补偿不可用", "未成功加载重力模型，请检查启动终端中的 URDF 加载错误。")
            return
        self.gravity_enabled = True

        self._enter_kotech_standby(send_stop=True)

        for mid in range(1, 6):
            target_mode = 2 if mid == 2 and self.j2_lock_enabled else 1
            idx = self.motor_labels[mid]['mode_combo'].findData(target_mode)
            if idx >= 0:
                self.motor_labels[mid]['mode_combo'].setCurrentIndex(idx)
            
            mode_changed = self.motor_modes.get(mid) != target_mode
            if mode_changed:
                self.switch_motor_mode(mid)
                time.sleep(0.05)
            if mode_changed or not self.motor_states[mid].get('enabled', False):
                self.enable_motor(mid)

            if mid == 2 and self.j2_lock_enabled:
                self._apply_j2_lock_target()
            else:
                # 1. 继承当前位置，防止任何可能的跳变
                cur_pos = self.motor_states[mid]['position']
                self.motor_params[mid]['mit']['position'] = cur_pos
                self.motor_params[mid]['mit']['velocity'] = 0.0
                
                # 2. 默认回归零刚度（纯重力漂浮），分配微小阻尼
                self.motor_params[mid]['mit']['kp'] = 0.0
                self.motor_params[mid]['mit']['kd'] = self.mit_overrides.get(mid, {}).get('kd', 0.02)
                self.motor_params[mid]['mit']['torque'] = 0.0
            
            if not self.motor_running.get(mid):
                self.start_motor_control(mid)
                
        if self.gravity_calibrated and self.soft_limits_enabled:
            self.home_status_label.setText("默认状态：重力补偿漂浮，软件限位已启用，J6停止待机")
            self.home_status_label.setStyleSheet("color: #8e44ad; font-weight: bold; font-size: 13px;")
        elif self.gravity_calibrated:
            self.home_status_label.setText("默认状态：重力补偿漂浮，软件限位已关闭，J6停止待机")
            self.home_status_label.setStyleSheet("color: #f39c12; font-weight: bold; font-size: 13px;")
        else:
            self.home_status_label.setText("默认状态：重力补偿漂浮，J2-J4软件限位未启用，J6停止待机")
            self.home_status_label.setStyleSheet("color: #e67e22; font-weight: bold; font-size: 13px;")
    def closeEvent(self, event):
        self.teleop_panel.shutdown()
        for timer in self.findChildren(QTimer):
            timer.stop()
        for worker in self.workers:
            if worker is not None:
                worker.stop()
        for thread in self.worker_threads:
            if thread is not None:
                thread.quit()
                thread.wait(1000)
        self.ros_bridge.close()
        self.controller.shutdown()
        super().closeEvent(event)


def _guard_manual_operation(method):
    @wraps(method)
    def guarded(self, *args, **kwargs):
        if self._teleop_locked() or (self.controller.gravity_active and method.__name__ != 'restore_mit_mode'):
            QMessageBox.warning(self, "遥操作占用", "请先停止主从遥操作，并点击“全部停止发送”结束本机重力支撑，再使用手动运动或修改标定。")
            return
        if self._pending_motor_zero and method.__name__ != 'save_zero':
            QMessageBox.warning(self, "正在保存零点", "请等待电机零位回读完成，再启动控制或修改标定。")
            return
        return method(self, *args, **kwargs)

    if len(signature(method).parameters) == 1:
        # Qt inspects the callable's positional arity when adapting clicked(bool)
        # and triggered(bool). Keep no-argument slots at that arity; forwarding
        # *args makes Qt pass the checked flag to methods that cannot accept it.
        @wraps(method)
        def guarded_no_args(self):
            return guarded(self)
        return guarded_no_args
    return guarded


for _operation_name in (
        'start_motor_control', 'send_manual', 'save_zero',
        'switch_motor_mode', 'confirm_param', 'capture_current_pose_as_gravity_zero',
        'reload_gravity_calibration', '_on_j2_lock_toggled', 'auto_enable_all_motors',
        'start_all_motors', 'enable_motor', 'init_can', 'open_device', 'restore_mit_mode'):
    setattr(MainWindow, _operation_name, _guard_manual_operation(getattr(MainWindow, _operation_name)))


def main():
    if '--check-environment' in sys.argv[1:]:
        from rclpy.type_support import check_for_type_support
        check_for_type_support(TeleopStatus)
        check_for_type_support(ManageTeleop)
        from teleop_interfaces.msg import TeleopAgentStatus
        from teleop_interfaces.srv import ControlTeleopAgent
        check_for_type_support(TeleopAgentStatus)
        check_for_type_support(ControlTeleopAgent)
        print('PC 环境检查通过：teleop_core、ROS 接口及类型支持已加载；未打开 GUI 或 CAN。')
        if os.environ.get('MASTERARM_PC_MODE'):
            print(f'ROS 启动环境 {os.environ["MASTERARM_PC_MODE"]}, domain {os.environ["ROS_DOMAIN_ID"]}')
        return
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    try:
        result = app.exec_()
    finally:
        rclpy.try_shutdown()
    sys.exit(result)

if __name__ == '__main__':
    main()
