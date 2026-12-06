"""AD10 adapter or explicit hardware-free mock; no masterarm_pkg dependency."""
import time
import rclpy
from rclpy.node import Node
from teleop_interfaces.msg import TeleopCommand, TeleopFeedback, TeleopStatus, JointSample, ArmCommand
from teleop_interfaces.srv import ManageTeleop
from std_msgs.msg import Bool
from .control import Coordinates, MAPPING_VERSION, MODEL_LOWER, MODEL_UPPER
from .session import SlaveSession, FOLLOWING, FORCE_FEEDBACK, FAULT
from .ros_support import stream_qos, fill_stamp, stamp_seconds, transport_age


class SlaveTeleopNode(Node):
    def __init__(self):
        super().__init__('ad10_teleop')
        defaults = {
            'mock': False, 'hardware_calibrated': False,
            'scale': [1.]*5, 'offset': [0.]*5,
            'driver_lower': [-3.14, -2.5, -2.5, 0., -1.57],
            'driver_upper': [3.14, 2.5, 2.5, 1., 1.57],
            'max_velocity': [.3]*5, 'mock_blocked': False,
            'mock_freeze_feedback': False, 'mock_feedback_delay_ms': 0.,
            'driver_joint_names': [f'left_joint_{i}' for i in range(1, 6)],
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.mock = self.get_parameter('mock').value
        self.coordinates = Coordinates(tuple(self.get_parameter('scale').value),
                                       tuple(self.get_parameter('offset').value))
        lo, hi = self.coordinates.intersect_limits(
            self.get_parameter('driver_lower').value, self.get_parameter('driver_upper').value,
            MODEL_LOWER[:5], MODEL_UPPER[:5])
        self.session = SlaveSession(lo+(-1.57,), hi+(1.57,),
                                    tuple(self.get_parameter('max_velocity').value)+(1.,),
                                    calibrated=self.mock or self.get_parameter('hardware_calibrated').value)
        prefix = '/teleop/left_arm/'
        self.fb_pub = self.create_publisher(TeleopFeedback, prefix+'feedback', stream_qos())
        self.status_pub = self.create_publisher(TeleopStatus, prefix+'status', 1)
        self.create_subscription(TeleopCommand, prefix+'command', self.command, stream_qos())
        self.create_service(ManageTeleop, prefix+'session', self.manage)
        self.driver_pub = self.create_publisher(ArmCommand, '/left_arm/hal/manipulator/stream_cmd', stream_qos())
        self.create_subscription(JointSample, '/left_arm/hal/manipulator/samples', self.sample, stream_qos())
        self.create_subscription(Bool, '/left_arm/hal/manipulator/fault', self.fault, 1)
        self.sequence, self._cycles = 0, 0
        self._mock_q = [-.2, 0., -.2, .2, 0., 0.]
        self._mock_history = []
        from rcl_interfaces.msg import SetParametersResult
        def parameters_changed(parameters):
            allowed = {'mock_blocked', 'mock_freeze_feedback', 'mock_feedback_delay_ms'}
            ok = self.mock and all(p.name in allowed for p in parameters)
            return SetParametersResult(successful=ok, reason='' if ok else 'restart required for hardware/config changes')
        self.add_on_set_parameters_callback(parameters_changed)
        self.create_timer(.02, self.tick)
        self.get_logger().info('MOCK: no CAN device is opened' if self.mock else
                               'AD10 adapter: requires slavearm_pkg driver and calibrated coordinates')

    def fault(self, msg):
        if msg.data:
            self.session.trip('driver reported fault')

    def sample(self, msg):
        if self.mock:
            return
        try:
            if list(msg.names) != list(self.get_parameter('driver_joint_names').value):
                raise ValueError('driver joint order mismatch')
            age = transport_age(msg.stamp)
            q = self.coordinates.model(msg.positions)+(0.,)
            ages = tuple(float(x)*.001+age for x in msg.sample_age_ms)+(.0,)
            faults = list(msg.faults)
            self.session.feedback(q, ages, list(msg.valid)+[False], time.monotonic(),
                                  'motor fault' if any(faults) else '')
        except (ValueError, TypeError) as exc:
            if self.session.state in (FOLLOWING, FORCE_FEEDBACK):
                self.session.trip(str(exc))

    def command(self, msg):
        try:
            self.session.accept(msg.session_id, msg.sequence, stamp_seconds(msg.stamp),
                                msg.validity_ms, msg.mapping_version, msg.positions, msg.valid,
                                time.monotonic(), time.time())
        except ValueError as exc:
            self.get_logger().debug('Rejected command: '+str(exc))

    def manage(self, req, res):
        result = self.session.manage(req.operation, req.owner_id, req.request_id,
                                     req.session_id, req.mapping_version,
                                     req.master_reference, time.monotonic())
        res.success, res.message = result.success, result.message
        res.session_id, res.state = result.session_id, result.state
        res.slave_reference = list(result.reference)
        res.lower_limits, res.upper_limits = list(result.lower), list(result.upper)
        return res

    def tick(self):
        now, wall = time.monotonic(), time.time()
        if self.mock:
            if not self.get_parameter('mock_blocked').value:
                for i in range(5):
                    delta = max(-.006, min(.006, self.session.output[i]-self._mock_q[i]))
                    if self.session.state in (FOLLOWING, FORCE_FEEDBACK):
                        self._mock_q[i] += delta
            self._mock_history.append((now, tuple(self._mock_q)))
            self._mock_history = self._mock_history[-250:]
            delay = max(0., self.get_parameter('mock_feedback_delay_ms').value*.001)
            ready = [item for item in self._mock_history if item[0] <= now-delay]
            if ready and not self.get_parameter('mock_freeze_feedback').value:
                stamp, q = ready[-1]
                self.session.feedback(q, (now-stamp,)*6, [True]*5+[False], now)
        output = self.session.tick(now, wall)
        if not self.mock and self.session.healthy(now):
            cmd = ArmCommand()
            # Preserve the ORIGINAL PC generation time for streamed targets.
            streaming = self.session.state in (FOLLOWING, FORCE_FEEDBACK) and self.session.origin_stamp is not None
            fill_stamp(cmd.stamp, self.session.origin_stamp if streaming else wall)
            cmd.sequence = self.session.last_sequence
            cmd.validity_ms, cmd.hold = 100, not streaming
            positions = output[:5] if streaming else tuple(self.session.position[:5])
            cmd.positions = list(self.coordinates.driver(positions))
            self.driver_pub.publish(cmd)
        self.sequence += 1
        feedback = TeleopFeedback()
        fill_stamp(feedback.stamp, wall)
        feedback.session_id, feedback.mapping_version = self.session.session_id, MAPPING_VERSION
        feedback.sequence, feedback.accepted_command_sequence = self.sequence, self.session.last_sequence
        feedback.positions = list(self.session.position)
        ages = [max(0., now-t) for t in self.session.sample_time]
        feedback.valid = [age <= .1 for age in ages]
        feedback.valid[5] = False
        feedback.sample_age_ms = [age*1000 if age < 1e6 else 1e9 for age in ages]
        feedback.fault, feedback.reason = self.session.state == FAULT, self.session.reason
        self.fb_pub.publish(feedback)
        self._cycles += 1
        if self._cycles % 5 == 0:
            status = TeleopStatus()
            status.stamp = feedback.stamp
            status.state, status.session_id = self.session.state, self.session.session_id
            status.owner_id = self.session.owner
            status.feedback_enabled = status.state == FORCE_FEEDBACK
            status.limited, status.reason = self.session.limited, self.session.reason
            self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = SlaveTeleopNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
