#!/usr/bin/env python3
"""PC-only DDS session client; local hardware remains in the GUI CAN scheduler."""
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
import uuid

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool
from teleop_interfaces.msg import JointSample, TeleopCommand, TeleopFeedback, TeleopStatus, MasterTorque
from teleop_interfaces.srv import ManageTeleop
from teleop_core.control import Coupling, MAPPING_VERSION, mapped_delta, vector
from teleop_core.ros_support import stream_qos, transport_age, fill_stamp, stamp_seconds
from teleop_core.session import DISCONNECTED, READY, FOLLOWING, FORCE_FEEDBACK, FAULT


class AsyncLog:
    def __init__(self):
        root = Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state')))/'masterarm/teleop'
        root.mkdir(parents=True, exist_ok=True)
        self.path = root/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]+'.jsonl')
        self.queue = queue.Queue(maxsize=4096)
        self.dropped = 0
        self.running = True
        self.thread = threading.Thread(target=self._run, name='teleop-log', daemon=True)
        self.thread.start()

    def put(self, record):
        try:
            self.queue.put_nowait(record)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        with self.path.open('a', encoding='utf-8') as stream:
            while self.running or not self.queue.empty():
                try:
                    record = self.queue.get(timeout=.1)
                except queue.Empty:
                    continue
                stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+'\n')

    def close(self):
        self.running = False
        self.thread.join(timeout=2.)


class TeleopClient(Node):
    def __init__(self):
        super().__init__('master_teleop')
        for key, value in {'owner_id': 'notebook2', 'stiffness': [0.]*5,
                           'damping': [0.]*5, 'feedback_torque_limit': [0.]*5,
                           'feedback_slew': [1.]*5, 'feedback_profile_verified': False,
                           'mock_hardware': False}.items():
            self.declare_parameter(key, value)
        self.coupling = Coupling(self.get_parameter('stiffness').value, self.get_parameter('damping').value,
                                 self.get_parameter('feedback_torque_limit').value,
                                 self.get_parameter('feedback_slew').value)
        self.owner = self.get_parameter('owner_id').value
        self.lock = threading.RLock()
        self.operations = threading.Lock()
        self.master = [0.]*6
        self.master_time = [-math.inf]*6
        self.master_velocity = [0.]*6
        self.master_fault = False
        self.actual = [0.]*6
        self.slave_time = [-math.inf]*6
        self.state, self.reason, self.sid = DISCONNECTED, 'waiting for hardware and AD10', ''
        self.master_ref, self.slave_ref = [0.]*6, [0.]*6
        self.sequence, self.fb_sequence = 0, 0
        self.last_tick, self.fade_until = time.monotonic(), 0.
        self.claimed, self._local_claimed = False, False
        self.remote_status = None
        self._output_sid = ''
        self._responses = {}
        self._claim_wall = 0.
        self._session_wall = 0.
        self.sent = {}
        self._status_cycles = 0
        self.last_rtt_ms = None
        self.log = AsyncLog()
        self.log.put({'event': 'start', 'mock': self.get_parameter('mock_hardware').value,
                      'mapping_version': MAPPING_VERSION, 'stiffness': list(self.coupling.k),
                      'damping': list(self.coupling.b), 'feedback_limits': list(self.coupling.limits)})
        from rcl_interfaces.msg import SetParametersResult
        self.add_on_set_parameters_callback(lambda parameters: SetParametersResult(
            successful=False, reason='restart required to change feedback profile'))
        self.command_pub = self.create_publisher(TeleopCommand, '/teleop/left_arm/command', stream_qos())
        self.torque_pub = self.create_publisher(MasterTorque, '/master/hardware/feedback_torque', stream_qos())
        self.status_pub = self.create_publisher(TeleopStatus, '/master/teleop/status', 1)
        self.create_subscription(JointSample, '/master/hardware/samples', self.master_sample, stream_qos())
        self.create_subscription(TeleopFeedback, '/teleop/left_arm/feedback', self.feedback, stream_qos())
        self.create_subscription(TeleopStatus, '/teleop/left_arm/status', self.status, 1)
        group = ReentrantCallbackGroup()
        self.remote = self.create_client(ManageTeleop, '/teleop/left_arm/session', callback_group=group)
        self.hardware = self.create_client(SetBool, '/master/hardware/claim', callback_group=group)
        self.create_service(ManageTeleop, '/master/teleop/control', self.manage, callback_group=group)
        self.create_timer(.02, self.tick)

    def _fresh(self, times):
        now = time.monotonic()
        return all(0 <= now-t <= .1 for t in times[:5])

    def master_sample(self, msg):
        try:
            if list(msg.names) != [f'joint{i}' for i in range(1, 7)]:
                raise ValueError('master joint names/order mismatch')
            q, ages = vector(msg.positions), vector(msg.sample_age_ms)
            age, now = transport_age(msg.stamp), time.monotonic()
            if len(msg.valid) != 6 or len(msg.faults) != 6:
                raise ValueError('invalid master sample dimensions')
            with self.lock:
                for i in range(6):
                    sampled = now-age-ages[i]*.001 if msg.valid[i] and ages[i] >= 0 else -math.inf
                    if sampled > self.master_time[i] and math.isfinite(self.master_time[i]):
                        dt = sampled-self.master_time[i]
                        if dt > 1e-5:
                            self.master_velocity[i] = (q[i]-self.master[i])/dt
                    self.master[i], self.master_time[i] = q[i], sampled
                self.master_fault = any(msg.faults[:5])
                if self.claimed and not msg.control_claimed and stamp_seconds(msg.stamp) >= self._claim_wall:
                    self.trip('local hardware ownership lost: '+msg.control_reason)
        except ValueError:
            self.master_fault = True

    def feedback(self, msg):
        try:
            q, ages = vector(msg.positions), vector(msg.sample_age_ms)
            age, now = transport_age(msg.stamp), time.monotonic()
            if len(msg.valid) != 6 or msg.mapping_version != MAPPING_VERSION:
                raise ValueError('invalid feedback validity/mapping')
            with self.lock:
                if stamp_seconds(msg.stamp) < self._session_wall:
                    return
                if self.sid and not self.sid.startswith('aligning-') and msg.session_id != self.sid:
                    self.trip('AD10 session changed')
                    return
                if self.sid and not self.sid.startswith('aligning-') and msg.sequence <= self.fb_sequence:
                    return
                self.fb_sequence = msg.sequence
                self.actual = list(q)
                self.slave_time = [now-age-ages[i]*.001 if msg.valid[i] and ages[i] >= 0
                                   else -math.inf for i in range(6)]
                sent_at = self.sent.pop(msg.accepted_command_sequence, None)
                if sent_at is not None:
                    self.last_rtt_ms = (now-sent_at)*1000
                if msg.fault and self.claimed:
                    self.trip('AD10: '+msg.reason)
        except ValueError as exc:
            if self.claimed:
                self.trip(str(exc))

    def status(self, msg):
        try:
            transport_age(msg.stamp)
        except ValueError:
            return
        if stamp_seconds(msg.stamp) < self._session_wall:
            return
        with self.lock:
            self.remote_status = msg
            if self.claimed and not self.sid.startswith('aligning-') and (msg.state == FAULT or msg.session_id != self.sid):
                self.trip('AD10: '+msg.reason)

    @staticmethod
    def call(client, request):
        if not client.service_is_ready():
            raise ValueError('required service unavailable')
        event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: event.set())
        if not event.wait(1.):
            client.remove_pending_request(future)
            raise ValueError('service timeout; outcome unknown')
        return future.result()

    def manage(self, req, res):
        if not self.operations.acquire(blocking=False):
            res.success, res.message = False, 'another operation is pending'
            return res
        try:
            cache_key = (req.owner_id, req.request_id)
            if req.request_id and cache_key in self._responses:
                operation, saved = self._responses[cache_key]
                if operation != req.operation:
                    raise ValueError('request id reused for another operation')
                for name, value in saved.items():
                    setattr(res, name, value)
                return res
            operation = req.operation
            def reject(message):
                res.success, res.message, res.state = False, message, self.state
                return res
            with self.lock:
                if operation == ManageTeleop.Request.FOLLOW and (not self.claimed or self.state != READY):
                    return reject('align and claim hardware before following')
                if operation == ManageTeleop.Request.FORCE and (not self.claimed or self.state != FOLLOWING):
                    return reject('enable position following before force feedback')
                if operation == ManageTeleop.Request.CREATE and self._local_claimed:
                    return reject('wait for previous hardware release')
                if operation == ManageTeleop.Request.CREATE:
                    if self.claimed or self.state == FAULT:
                        return reject('stop/reset existing operation first')
                    if not self._fresh(self.master_time) or self.master_fault or not self._fresh(self.slave_time):
                        return reject('fresh complete master and slave positions required')
                    master_reference = list(self.master)
                else:
                    master_reference = list(self.master_ref)
                if operation == ManageTeleop.Request.FORCE:
                    if not self.get_parameter('feedback_profile_verified').value:
                        return reject('feedback profile is not verified')
                    if not any(self.coupling.k) or not all(v > 0 for v in self.coupling.limits):
                        return reject('configure nonzero stiffness and feedback torque limits')
                if operation in (ManageTeleop.Request.STOP, ManageTeleop.Request.RESET):
                    self.trip('operator stopped', fault=False)
            if operation == ManageTeleop.Request.CREATE:
                claim = SetBool.Request(); claim.data = True
                self._claim_wall = time.time()
                response = self.call(self.hardware, claim)
                if not response.success:
                    raise ValueError(response.message)
                with self.lock:
                    self._local_claimed = True
                    self._session_wall = time.time()
                    # Keep hardware support leased during the remote handshake.
                    self.claimed = True
                    self.sid = 'aligning-'+uuid.uuid4().hex
            remote_req = ManageTeleop.Request()
            remote_req.operation, remote_req.owner_id = operation, self.owner
            remote_req.request_id = req.request_id or uuid.uuid4().hex
            remote_req.session_id = '' if operation == ManageTeleop.Request.CREATE else self.sid
            remote_req.mapping_version = MAPPING_VERSION
            remote_req.master_reference = master_reference
            response = self.call(self.remote, remote_req)
            if not response.success:
                raise ValueError(response.message)
            with self.lock:
                if operation == ManageTeleop.Request.CREATE:
                    if not self.claimed or self.master_fault or not self._fresh(self.master_time):
                        raise ValueError('local hardware lost during alignment')
                    self.sid = self._output_sid = response.session_id
                    self.master_ref, self.slave_ref = master_reference, list(response.slave_reference)
                    self.fb_sequence = 0
                    self.sent.clear()
                    self.last_rtt_ms = None
                    self.state, self.reason, self.claimed = READY, 'aligned; follow disabled', True
                elif operation in (ManageTeleop.Request.FOLLOW, ManageTeleop.Request.FORCE):
                    if not self.claimed or self.state == FAULT or not self._fresh(self.master_time) or not self._fresh(self.slave_time):
                        raise ValueError('control ownership or positions expired during service request')
                    self.state, self.reason = response.state, response.message
                else:
                    self.state = READY
                    self.sid = ''
            for name in ('success', 'message', 'session_id', 'state', 'slave_reference', 'lower_limits', 'upper_limits'):
                setattr(res, name, getattr(response, name))
            if req.request_id:
                self._responses[cache_key] = (operation, {name: getattr(res, name) for name in
                    ('success', 'message', 'session_id', 'state', 'slave_reference', 'lower_limits', 'upper_limits')})
                if len(self._responses) > 256:
                    del self._responses[next(iter(self._responses))]
            self.log.put({'event': 'operation' , 'operation': operation, 'state': self.state,
                          'session': self.sid, 'wall': time.time()})
        except Exception as exc:
            with self.lock:
                self.trip(str(exc))
            res.success, res.message, res.state = False, str(exc), self.state
        finally:
            self.operations.release()
        return res

    def trip(self, reason, fault=True):
        # Preserve token for reset; stop streaming commands immediately.
        with self.lock:
            if self.claimed:
                self.fade_until = time.monotonic()+.1
            self.claimed = False
            self.state, self.reason = (FAULT if fault else READY), reason

    def tick(self):
        now, wall = time.monotonic(), time.time()
        with self.lock:
            dt, self.last_tick = now-self.last_tick, now
            healthy = self._fresh(self.master_time) and self._fresh(self.slave_time) and not self.master_fault
            if self.claimed and not healthy:
                self.trip('master or slave measurements expired')
            if not self.claimed and not self.sid and self.state in (DISCONNECTED, READY):
                self.state = READY if healthy else DISCONNECTED
                if healthy and self.reason.startswith('waiting'):
                    self.reason = 'ready to align'
            target = mapped_delta(self.master, self.master_ref, self.slave_ref)
            enabled = self.claimed and healthy and self.state == FORCE_FEEDBACK
            tau = self.coupling.step(target, self.actual, self.master_velocity, dt, enabled)
            self.sequence += 1
            if self.claimed and self.state in (FOLLOWING, FORCE_FEEDBACK):
                cmd = TeleopCommand()
                fill_stamp(cmd.stamp, wall)
                cmd.session_id, cmd.sequence = self.sid, self.sequence
                cmd.mapping_version, cmd.validity_ms = MAPPING_VERSION, 100
                cmd.positions, cmd.valid = list(target), [True]*5+[False]
                self.command_pub.publish(cmd)
                self.sent[cmd.sequence] = now
                self.sent = {seq: t for seq, t in self.sent.items() if now-t < 1.}
            torque = MasterTorque()
            fill_stamp(torque.stamp, wall)
            torque.session_id, torque.sequence = self._output_sid, self.sequence
            torque.torque = list(tau)
            torque.active = self.claimed or now < self.fade_until
            if not self.sid.startswith('aligning-'):
                self.torque_pub.publish(torque)
            status = TeleopStatus()
            status.stamp = torque.stamp
            status.state, status.session_id, status.owner_id = self.state, self.sid, self.owner
            status.feedback_enabled, status.reason = enabled, self.reason
            status.limited = self.coupling.limited or bool(self.remote_status and self.remote_status.limited)
            status.feedback_age_ms = [min(1e9, max(0., now-t)*1000) for t in self.slave_time[:5]]
            status.control_period_ms = dt*1000
            status.round_trip_ms = self.last_rtt_ms if self.last_rtt_ms is not None else -1.
            self._status_cycles += 1
            if self._status_cycles % 5 == 0:
                self.status_pub.publish(status)
            if self._local_claimed and not torque.active:
                self._local_claimed = False
                request = SetBool.Request(); request.data = False
                if self.hardware.service_is_ready():
                    self.hardware.call_async(request)
            ages = [max(0., now-t)*1000 for t in self.slave_time[:5]]
            self.log.put({'wall': wall, 'period_ms': dt*1000, 'state': self.state,
                          'session': self.sid, 'master': list(self.master), 'slave': self.actual,
                          'target': list(target), 'error': [a-b for a, b in zip(target, self.actual)],
                          'torque': list(tau), 'age_ms': [min(a, 1e9) for a in ages],
                          'rtt_ms': self.last_rtt_ms, 'limited': status.limited, 'log_dropped': self.log.dropped})

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopClient()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        # Both AD10 origin TTL and the hardware local lease expire independently.
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
