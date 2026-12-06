"""AD10-native driver tests with CAN-topic feedback only; never opens SocketCAN.

Run on AD10 after sourcing install_ad10; do not build the slave on the PC to run it.
"""
import os
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from teleop_interfaces.msg import ArmCommand, JointSample
from slavearm_pkg.msg import CanFrameManipulator
from teleop_core.ros_support import fill_stamp


@pytest.fixture
def driver(tmp_path):
    rclpy.init()
    node = rclpy.create_node('stream_driver_test')
    log = (tmp_path/'driver.log').open('w+')
    process = subprocess.Popen([
        'ros2', 'run', 'slavearm_pkg', 'manipulator_driver', '--ros-args',
        '-r', '__ns:=/left_arm', '-p', 'stream_only:=true', '-p', 'debug_mode:=false',
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rx = node.create_publisher(CanFrameManipulator, '/hal/can_rx', 200)
    cmd_pub = node.create_publisher(ArmCommand, '/left_arm/hal/manipulator/stream_cmd', 1)
    observed, samples = [], []
    enabled = {1, 3, 5, 7, 9}
    node.create_subscription(CanFrameManipulator, '/hal/can_tx', observed.append, 200)
    node.create_subscription(JointSample, '/left_arm/hal/manipulator/samples', samples.append,
                             rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT))
    def feedback():
        for can_id in enabled:
            packet = CanFrameManipulator()
            packet.can_id, packet.dlc = can_id, 8
            packet.data = list(struct.pack('<hhi', can_id, can_id*10, 0))
            rx.publish(packet)
    timer = node.create_timer(.02, feedback)
    def wait(predicate, timeout=5.):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            if process.poll() is not None:
                log.seek(0); pytest.fail(log.read())
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        log.flush(); log.seek(0); pytest.fail('Timed out:\n'+log.read())
    def service(kind, suffix, request):
        client = node.create_client(kind, '/left_arm/manipulator_driver/'+suffix)
        wait(client.service_is_ready)
        future = client.call_async(request)
        wait(future.done)
        result = future.result()
        node.destroy_client(client)
        return result
    def transition(value):
        request = ChangeState.Request(); request.transition.id = value
        return service(ChangeState, 'change_state', request).success
    def state():
        return service(GetState, 'get_state', GetState.Request()).current_state.label
    wait(lambda: process.poll() is None)
    assert transition(Transition.TRANSITION_CONFIGURE)
    until = time.monotonic()+.15
    wait(lambda: time.monotonic() >= until)
    assert transition(Transition.TRANSITION_ACTIVATE)
    wait(lambda: bool(samples))
    try:
        yield node, cmd_pub, observed, samples, enabled, wait, state
    finally:
        node.destroy_timer(timer)
        node.destroy_node()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait()
        log.close()
        rclpy.shutdown()


def test_origin_ttl_nonfinite_and_stream_units(driver):
    node, pub, frames, samples, enabled, wait, state = driver
    assert samples[-1].raw_current[0] == 1
    assert samples[-1].raw_speed[0] == 10
    command = ArmCommand()
    fill_stamp(command.stamp, time.time())
    command.sequence, command.validity_ms, command.positions = 1, 100, [.2]*5
    start = len(frames)
    pub.publish(command)
    wait(lambda: any(f.dlc == 5 and f.data[0] == 0x44 and any(f.data[1:5]) for f in frames[start:]))
    # Same origin replay does not renew the target after 100 ms.
    end = time.monotonic()+.2
    while time.monotonic() < end:
        pub.publish(command)
        rclpy.spin_once(node, timeout_sec=.01)
    recent = len(frames)
    end = time.monotonic()+.06
    wait(lambda: time.monotonic() >= end)
    controls = [f for f in frames[recent:] if f.dlc == 5 and f.data[0] == 0x44]
    assert controls and all(not any(f.data[1:5]) for f in controls)
    assert any(f.frame_type == 'flush' for f in frames)
    command.sequence = 2
    fill_stamp(command.stamp, time.time())
    command.positions = [float('nan')]*5
    pub.publish(command)
    end = time.monotonic()+.05
    wait(lambda: time.monotonic() >= end)
    assert state() == 'active'


def test_one_joint_stale_deactivates_even_when_others_reply(driver):
    node, pub, frames, samples, enabled, wait, state = driver
    enabled.remove(1)
    wait(lambda: state() == 'inactive')
    # The state service response and CAN topic are delivered independently.
    wait(lambda: any(f.frame_type == 'flush' and f.can_id == 1 for f in frames))


def test_stream_position_queries_reach_50_hz(driver):
    node, pub, frames, samples, enabled, wait, state = driver
    # Measure one motor's actual requests over time. The old double timer gate
    # produced about 31 Hz, despite the configured 50 Hz publishing rate.
    start = len(frames)
    started = time.monotonic()
    wait(lambda: time.monotonic()-started >= 2.0, timeout=3.0)
    elapsed = time.monotonic()-started
    queries = [frame for frame in frames[start:]
               if frame.can_id == 1 and frame.dlc == 1 and frame.data[0] == 0x08]
    assert 45.0 <= len(queries)/elapsed <= 55.0
