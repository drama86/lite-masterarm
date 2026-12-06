"""Small common ROS conversion helpers; imported only by ROS executables."""
import time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from .control import source_age


def stream_qos():
    from rclpy.duration import Duration
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE, lifespan=Duration(seconds=.1))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def fill_stamp(stamp, seconds):
    ns = int(seconds*1e9)
    stamp.sec, stamp.nanosec = divmod(ns, 1_000_000_000)


def transport_age(stamp, wall=None):
    return source_age(stamp_seconds(stamp), time.time() if wall is None else wall)
