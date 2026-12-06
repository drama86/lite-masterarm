"""ROS endpoint for the GUI-owned CAN scheduler, spun independently of Qt."""
import math
import threading
import time
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import SetBool
from teleop_interfaces.msg import JointSample, MasterTorque, TeleopStatus
from teleop_interfaces.srv import ManageTeleop
from teleop_core.control import MASTER_NAMES
from teleop_core.ros_support import stream_qos, fill_stamp, stamp_seconds


class HardwareROS(Node):
    def __init__(self, hardware):
        super().__init__('master_hardware')
        self.hardware = hardware
        self.samples = self.create_publisher(JointSample, '/master/hardware/samples', stream_qos())
        self.create_subscription(MasterTorque, '/master/hardware/feedback_torque', self.torque, stream_qos())
        self.create_service(SetBool, '/master/hardware/claim', self.claim)
        self.teleop_status, self.teleop_status_at = None, -math.inf
        self.teleop_client = self.create_client(ManageTeleop, '/master/teleop/control')
        self.create_subscription(TeleopStatus, '/master/teleop/status', self.on_teleop_status, 1)
        self.hardware.publish_sample = self.sample
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self.thread = threading.Thread(target=self._executor.spin, name='master-hardware-ros', daemon=True)
        self.thread.start()

    def on_teleop_status(self, msg):
        self.teleop_status = msg
        self.teleop_status_at = time.monotonic()

    def sample(self, q, sample_times, faults):
        now = time.monotonic()
        msg = JointSample()
        fill_stamp(msg.stamp, time.time())
        msg.names, msg.positions = list(MASTER_NAMES), list(q)
        ages = [max(0., now-t) for t in sample_times]
        msg.sample_age_ms = [a*1000 if math.isfinite(a) else 1e9 for a in ages]
        msg.valid = [a <= .1 for a in ages]
        msg.faults = list(faults)
        msg.control_claimed = self.hardware.owned
        msg.control_reason = self.hardware.reason
        self.samples.publish(msg)

    def torque(self, msg):
        try:
            self.hardware.set_torque(msg.session_id, msg.sequence, stamp_seconds(msg.stamp),
                                     msg.torque, msg.active)
        except ValueError as exc:
            self.get_logger().debug('Rejected torque: '+str(exc))

    def claim(self, request, response):
        if request.data:
            response.success, response.message = self.hardware.claim()
        else:
            self.hardware.release('teleoperation released')
            response.success, response.message = True, 'released; motors disabled'
        return response

    def close(self):
        self.hardware.publish_sample = None
        self._executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.destroy_node()
