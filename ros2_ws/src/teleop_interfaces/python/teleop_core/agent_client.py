"""ROS client for the operator panel; no Qt or CAN dependency."""
import json
import math
import time
import uuid
from .agent_protocol import STATUS_TOPIC, CONTROL_SERVICE, HEARTBEAT_TOPIC
from .control import source_age


class RosTransport:
    def __init__(self, bridge):
        from teleop_interfaces.msg import TeleopAgentStatus, JointSample, TeleopCommand
        from teleop_interfaces.srv import ControlTeleopAgent
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.status, self.master = None, None
        self.status_at, self.master_at = -math.inf, -math.inf
        self.servers = {}
        self.request_sequence = 0
        self.target, self.target_at = None, -math.inf
        self.client = bridge.create_client(ControlTeleopAgent, CONTROL_SERVICE)
        self.pub = bridge.create_publisher(String, HEARTBEAT_TOPIC, 1)
        bridge.create_subscription(TeleopAgentStatus, STATUS_TOPIC, self.on_status, 1)
        bridge.create_subscription(JointSample, '/master/hardware/samples', self.on_master,
                                   QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        bridge.create_subscription(TeleopCommand, '/teleop/left_arm/command', self.on_target,
                                   QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_status(self, msg):
        # Drop delayed DDS packets and clock mismatches, not just stale caches.
        try:
            age = source_age(msg.stamp.sec+msg.stamp.nanosec*1e-9, time.time(), validity_s=1.)
        except ValueError:
            return
        self.servers[msg.server_id] = time.monotonic()-age
        self.status, self.status_at = msg, time.monotonic()-age

    def on_master(self, msg):
        try:
            age = source_age(msg.stamp.sec+msg.stamp.nanosec*1e-9, time.time())
        except ValueError:
            return
        self.master, self.master_at = msg, time.monotonic()-age

    def on_target(self, msg):
        self.target, self.target_at = msg, time.monotonic()

    def duplicate(self):
        now = time.monotonic()
        return sum(now-t < 1 for t in list(self.servers.values())) > 1

    def ready(self):
        return self.client.service_is_ready()

    def request(self, operation, client_id, settings):
        from teleop_interfaces.srv import ControlTeleopAgent
        req = ControlTeleopAgent.Request()
        req.operation, req.client_id, req.request_id = operation, client_id, uuid.uuid4().hex
        self.request_sequence += 1
        req.sequence = self.request_sequence
        req.settings_json = json.dumps(settings, allow_nan=False)
        return self.client.call_async(req)

    def heartbeat(self, client_id, server_id, sequence):
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(dict(client_id=client_id, server_id=server_id, sequence=sequence, wall_stamp=time.time()))
        self.pub.publish(msg)


