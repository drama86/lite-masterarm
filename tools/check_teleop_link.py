#!/usr/bin/env python3
"""Hardware-free DDS echo/RTT check on dedicated topics; no arm interfaces."""
import argparse
import json
import math
import os
import time
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--role', choices=('probe', 'echo'), required=True)
    parser.add_argument('--duration', type=float, default=20.)
    parser.add_argument('--discovery-timeout', type=float, default=120.)
    args = parser.parse_args()
    if any(not math.isfinite(x) or x <= 0 for x in
           (args.duration, args.discovery_timeout)):
        parser.error('duration and discovery-timeout must be positive finite seconds')
    os.environ.setdefault('ROS_DOMAIN_ID', '154')
    os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '0')

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('teleop_link_'+args.role)
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    prefix = '/teleop_link_test/'
    token = uuid.uuid4().hex
    pending, latencies = {}, []
    started, sequence, sent = None, 0, 0
    result = 130

    if args.role == 'echo':
        pub = node.create_publisher(String, prefix+'echo', qos)
        node.create_subscription(String, prefix+'probe', pub.publish, qos)
    else:
        pub = node.create_publisher(String, prefix+'probe', qos)

        def receive(msg):
            nonlocal started
            if msg.data == token+':0' and started is None:
                started = time.monotonic()
                print('Peer echo received; measuring at 50 Hz.', flush=True)
            origin = pending.pop(msg.data, None)
            if origin is not None:
                latencies.append((time.monotonic()-origin)*1000.)

        node.create_subscription(String, prefix+'echo', receive, qos)

        def send():
            nonlocal sequence, sent
            now = time.monotonic()
            if started is None:
                pub.publish(String(data=token+':0'))
            elif now-started < args.duration:
                sequence += 1
                payload = token+':'+str(sequence)
                pending[payload] = now
                sent += 1
                pub.publish(String(data=payload))

        node.create_timer(.02, send)

    print(f'Role={args.role}, domain={os.environ["ROS_DOMAIN_ID"]}; '
          'test topics only, no CAN or motor commands.', flush=True)
    deadline = time.monotonic()+args.discovery_timeout
    progress_at = time.monotonic()+10.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if args.role == 'echo':
                continue
            if started is None:
                if now >= deadline:
                    print('FAIL: no echo received before discovery timeout.', flush=True)
                    result = 1
                    break
                if now >= progress_at:
                    print('Waiting for notebook echo on /teleop_link_test/echo...', flush=True)
                    progress_at = now+10.
            elif now-started >= args.duration+.5:
                ordered = sorted(latencies)
                loss = 100.*(sent-len(ordered))/max(1, sent)
                p99 = ordered[max(0, math.ceil(.99*len(ordered))-1)] if ordered else None
                passed = bool(ordered) and loss <= 1. and p99 <= 20.
                print(json.dumps({
                    'result': 'PASS' if passed else 'FAIL',
                    'sent': sent, 'echoed': len(ordered), 'round_trip_loss_pct': loss,
                    'rtt_mean_ms': sum(ordered)/len(ordered) if ordered else None,
                    'rtt_p99_ms': p99, 'rtt_max_ms': max(ordered) if ordered else None,
                    'duration_s': args.duration,
                    'scope': 'DDS transport only; clock offset and hardware untested',
                }, ensure_ascii=False), flush=True)
                result = 0 if passed else 1
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
