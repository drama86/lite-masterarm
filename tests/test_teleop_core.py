#!/usr/bin/env python3
"""Hardware-free invariants for mapping, coupling, sessions and CAN scheduling."""
import math
from concurrent.futures import Future
from pathlib import Path
import sys
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'ros2_ws/src/teleop_interfaces/python'),
                str(ROOT/'ros2_ws/src/masterarm_pkg/src')]
from teleop_core.control import (Coordinates, Coupling, mapped_delta, simulation_map,
                                  MAPPING_VERSION, MODEL_LOWER, MODEL_UPPER, source_age)
from teleop_core.session import SlaveSession, CREATE, FOLLOW, FORCE, STOP, RESET, READY, FAULT
from master_hardware import PositionDecoder, ScheduledCANController, mit_frame


class MappingTests(unittest.TestCase):
    def test_permutation_and_feedback_direction(self):
        q = mapped_delta([1, 2, 3, 4, 5, 6], [0]*6, [0]*6)
        self.assertEqual(q, (2, 1, -3, 4, 5, 6))
        coupling = Coupling([1]*5, [0]*5, [100]*5, [1000]*5)
        tau = coupling.step(q, [0]*6, [0]*6, .1, True)
        self.assertEqual(tau, (-1, -2, -3, -4, -5))

    def test_reference_alignment_has_no_jump(self):
        qm, qs = [1, 2, 3, 4, 5, 6], [-.2, 0, -.2, .2, 0, 0]
        self.assertEqual(mapped_delta(qm, qm, qs), tuple(qs))

    def test_historical_simulation_absolute_and_relative(self):
        result = simulation_map([.1, -.2, .3, .4, .5, .6], [0, 0, 0, 0, .2, .2],
                                [0, 0, 0, 0, .1, .1], MODEL_LOWER, MODEL_UPPER)
        for a, b in zip(result, [-.2, .1, -.3, .4, .4, .5]):
            self.assertAlmostEqual(a, b)

    def test_coordinates_preserve_power(self):
        c = Coordinates((2., -3.), (.1, .2))
        self.assertEqual(c.driver(c.model([1, 2])), (1, 2))
        raw_velocity, model_torque = (2, 4), (3, 5)
        raw_torque = c.driver_torque(model_torque)
        self.assertEqual(sum(v*t for v, t in zip(raw_velocity, raw_torque)),
                         sum(v*s*t for v, s, t in zip(raw_velocity, c.scale, model_torque)))

    def test_intersection_does_not_expand_hardware_limits(self):
        c = Coordinates((-1.,), (0.,))
        self.assertEqual(c.intersect_limits([0], [1], [-3], [3]), ((-1.,), (0.,)))
        with self.assertRaises(ValueError):
            c.intersect_limits([0], [1], [1], [2])

    def test_nonfinite_rejected(self):
        for bad in (math.nan, math.inf):
            with self.assertRaises(ValueError):
                mapped_delta([bad]*6, [0]*6, [0]*6)
        with self.assertRaises(ValueError):
            Coordinates((0.,), (0.,))

    def test_feedback_limit_and_deadline_fade(self):
        c = Coupling([10]*5, [0]*5, [.2]*5, [1]*5)
        for _ in range(20):
            out = c.step([1]*6, [0]*6, [0]*6, .02, True)
        self.assertTrue(all(abs(x) <= .2 for x in out))
        for _ in range(5):
            out = c.step([0]*6, [0]*6, [0]*6, .02, False)
        self.assertTrue(all(abs(x) < 1e-12 for x in out))

    def test_clock_and_source_expiry(self):
        for stamp in (1., 2.1, math.nan):
            with self.assertRaises(ValueError):
                source_age(stamp, 2.)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.s = SlaveSession([-2]*6, [2]*6, [1]*6, calibrated=True)
        self.s.feedback([0]*6, [0]*6, [True]*5+[False], 1.)
        self.r = self.op(CREATE)
        self.assertTrue(self.r.success)

    def op(self, operation, owner='pc', rid=None, now=1., sid=None):
        return self.s.manage(operation, owner, rid or str(operation),
                             self.s.session_id if sid is None else sid,
                             MAPPING_VERSION, [0]*6, now)

    def accept(self, sequence=1, stamp=10., now=1., positions=None, **changes):
        args = dict(sid=self.s.session_id, sequence=sequence, stamp=stamp, validity_ms=100,
                    version=MAPPING_VERSION, positions=positions or [1]*6,
                    valid=[True]*5+[False], now=now, wall=10.)
        args.update(changes)
        self.s.accept(**args)

    def test_explicit_enable_and_ownership(self):
        with self.assertRaises(ValueError):
            self.accept()
        self.assertFalse(self.op(FOLLOW, owner='other').success)
        self.assertTrue(self.op(FOLLOW).success)
        self.accept()
        self.assertTrue(self.op(FORCE).success)

    def test_request_replay_is_idempotent(self):
        result = self.s.manage(CREATE, 'pc', '0', '', MAPPING_VERSION, [0]*6, 1.)
        self.assertEqual(result, self.r)
        self.assertFalse(self.s.manage(STOP, 'pc', '0', '', MAPPING_VERSION, [0]*6, 1.).success)

    def test_duplicate_reordered_wrong_session_and_invalid(self):
        self.op(FOLLOW)
        self.accept()
        for change in ({}, {'sequence': 0}, {'sid': 'old'}, {'stamp': 9.8},
                       {'valid': [False]*6}, {'positions': [math.nan]*6}):
            with self.assertRaises(ValueError):
                self.accept(**change)

    def test_rate_limit(self):
        self.op(FOLLOW); self.accept()
        output = self.s.tick(1.02, 10.02)
        self.assertTrue(all(0 <= x <= .020001 for x in output[:5]))
        self.assertTrue(self.s.limited)

    def test_frozen_origin_expires_even_if_republished(self):
        self.op(FOLLOW); self.accept()
        self.s.tick(1.02, 10.02)
        self.s.tick(1.12, 10.12)
        self.assertEqual(self.s.state, FAULT)
        self.assertEqual(self.s.output, [0]*6)

    def test_one_stale_joint_faults_complete_arm(self):
        self.op(FOLLOW); self.accept()
        self.s.feedback([0]*6, [.2, 0, 0, 0, 0, 0], [True]*6, 1.02)
        self.s.tick(1.02, 10.02)
        self.assertEqual(self.s.state, FAULT)

    def test_stop_by_other_operator_and_realign(self):
        self.op(FOLLOW); self.accept()
        self.assertTrue(self.op(STOP, owner='operator').success)
        self.assertEqual(self.s.state, READY)
        self.assertEqual(self.s.session_id, '')
        with self.assertRaises(ValueError):
            self.accept()
        new = self.op(CREATE, rid='new')
        self.assertTrue(new.success)
        self.assertNotEqual(new.session_id, self.r.session_id)

    def test_uncalibrated_cannot_create(self):
        self.s.session_id = ''
        self.s.calibrated = False
        self.assertFalse(self.op(CREATE, rid='new').success)


class DecoderTests(unittest.TestCase):
    def test_temperature_never_renews_position(self):
        d = PositionDecoder()
        import struct
        d.update({'id': 0x7ff, 'data': [1, 0, 0x33, 0x50]+list(struct.pack('<f', .2))}, 1.)
        d.update({'id': 0x7ff, 'data': [1, 0, 0x33, 0x3d]+list(struct.pack('<f', 40.))}, 2.)
        self.assertEqual(d.times[0], 1.)
        self.assertAlmostEqual(d.raw[0], .2)

    def test_motor_packet_validation(self):
        self.assertEqual(len(mit_frame(0, 0, 0, .02, .1)), 8)
        with self.assertRaises(ValueError):
            mit_frame(0, 0, 0, .02, math.nan)


class FakeBackend:
    backend_name = 'test'
    device_opened = True
    channels_init = [True, False]
    last_error = ''

    def __init__(self):
        self.writes = []
        self.freeze = False

    def receive_frames(self, ch, **kwargs):
        if self.freeze:
            return []
        import struct
        frames = [{'id': 0x7ff, 'data': [i, 0, 0x33, 0x50]+list(struct.pack('<f', 0.)), 'channel': ch+1}
                  for i in range(1, 5)]
        frames.append({'id': 5, 'data': [0xA4, 0, 0, 0, 0, 0, 0, 0], 'channel': ch+1})
        return frames

    def send_frame(self, ch, can_id, data, **kwargs):
        self.writes.append((threading.get_ident(), time.monotonic(), can_id, data))
        return True

    def close_device(self):
        self.device_opened = False


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.backend = FakeBackend()
        self.hw = ScheduledCANController(self.backend)
        class Gravity:
            def compute(self, q):
                return [0]*6
        self.hw.gravity = Gravity()
        self.hw.configure(dict(scale=[1]*6, offset=[0]*6, lower=[-3]*6, upper=[3]*6,
                               channels=[0]*6, calibrated=True, total_limit=[1]*5,
                               total_slew=[5]*5, gravity_gain=[0]*6, kd=[.02]*5), '')
        time.sleep(.04)

    def tearDown(self):
        self.hw.shutdown()

    def test_gui_idle_does_not_stop_control_and_single_writer(self):
        self.assertTrue(self.hw.claim()[0])
        for i in range(10):
            self.hw.set_torque('session', i+1, time.time(), [.1]*5, True)
            time.sleep(.02)  # No GUI callback or timer is running.
        self.assertGreaterEqual(len([x for x in self.backend.writes if x[2] == 1]), 7)
        self.assertEqual(len(set(x[0] for x in self.backend.writes)), 1)
        self.assertFalse(self.hw.send_frame(0, 1, [0]*8))

    def test_local_gravity_keeps_one_writer_without_gui_or_network_torque(self):
        class Gravity:
            def compute(self, q):
                return [0., 2., 2., 2., 0., 0.]
        self.hw.gravity = Gravity()
        config = dict(self.hw.config, gravity_gain=[0., 1., 1., 1., 0., 0.], scale=[1., 1., -1., 1., 1., 1.])
        self.hw.configure(config, '')
        self.assertTrue(self.hw.start_local_gravity()[0])
        self.hw.set_torque('unrelated-session', 1, time.time(), [.9]*5, True)
        self.hw.set_torque('', 0, time.time(), [0.]*5, False)
        time.sleep(.3)  # No Qt event loop and no network torque lease.
        self.assertTrue(self.hw.gravity_active)
        self.assertFalse(self.hw.owned)
        self.assertFalse(self.hw.claim()[0])
        self.assertFalse(self.hw.send_frame(0, 0x102, [0]*8))
        for mid, expected in ((2, 1.), (3, -1.), (4, 1.)):
            frames = [data for _, _, can_id, data in self.backend.writes if can_id == mid]
            self.assertGreaterEqual(len(frames), 10)
            self.assertEqual(((frames[-1][3] & 15) << 8) | frames[-1][4], 0)
            torque = (((frames[-1][6] & 15) << 8) | frames[-1][7])/4095.*36.-18.
            self.assertAlmostEqual(torque, expected, delta=.01)
        self.assertEqual(len({record[0] for record in self.backend.writes}), 1)

    def test_local_gravity_feedback_loss_disables_without_waiting_for_gui(self):
        self.assertTrue(self.hw.start_local_gravity()[0])
        self.backend.freeze = True
        time.sleep(.16)
        self.assertFalse(self.hw.gravity_active)
        self.assertIn('measurement timeout', self.hw.reason)
        self.assertTrue(any(data == [255]*7+[0xfd] for _, _, _, data in self.backend.writes))
        self.assertTrue(any(data == [0xcf] for _, _, _, data in self.backend.writes))
        self.backend.freeze = False
        time.sleep(.06)
        self.assertFalse(self.hw.gravity_active)  # Fresh feedback does not restart output.

    def test_local_gravity_rejects_missing_calibration_and_stale_feedback(self):
        self.hw.configure(dict(self.hw.config, calibrated=False), '')
        self.assertFalse(self.hw.start_local_gravity()[0])
        self.hw.configure(dict(self.hw.config, calibrated=True), '')
        self.backend.freeze = True
        time.sleep(.15)
        self.assertFalse(self.hw.start_local_gravity()[0])

    def test_local_gravity_nonfinite_model_and_transmit_failure_disable(self):
        class BadGravity:
            def compute(self, q):
                return [0., math.nan, 0., 0., 0., 0.]
        self.hw.gravity = BadGravity()
        self.assertTrue(self.hw.start_local_gravity()[0])
        time.sleep(.06)
        self.assertFalse(self.hw.gravity_active)
        self.assertIn('nonfinite', self.hw.reason)
        self.hw.gravity.compute = lambda q: [0.]*6
        send = self.backend.send_frame
        self.backend.send_frame = lambda ch, can_id, data, **kw: (
            False if can_id == 2 and data != [255]*7+[0xfd] else send(ch, can_id, data, **kw))
        self.assertTrue(self.hw.start_local_gravity()[0])
        time.sleep(.06)
        self.assertFalse(self.hw.gravity_active)
        self.assertEqual(self.hw.reason, 'CAN transmit failed')

    def test_frozen_measurement_disables_locally(self):
        self.assertTrue(self.hw.claim()[0])
        self.backend.freeze = True
        time.sleep(.15)
        self.assertFalse(self.hw.owned)
        self.assertTrue(any(data == [0xCF] for _, _, _, data in self.backend.writes))

    def test_multiturn_feedback_uses_model_equivalent_branch(self):
        with self.hw._lock:
            self.hw.decoder.raw[4] = 95.5
            q, _, _ = self.hw.snapshot()
            self.assertAlmostEqual(q[4], math.remainder(95.5, 2*math.pi))

    def test_output_lease_expiry_even_with_fresh_can_feedback(self):
        self.assertTrue(self.hw.claim()[0])
        self.hw.set_torque('session', 1, time.time(), [.1]*5, True)
        time.sleep(.15)
        self.assertFalse(self.hw.owned)
        self.assertIn('lease expired', self.hw.reason)

    def test_preclaim_stop_packet_cannot_cancel_a_new_claim(self):
        old_stamp = time.time()-.01
        self.assertTrue(self.hw.claim()[0])
        self.hw.set_torque('', 0, old_stamp, [0]*5, False)
        self.assertTrue(self.hw.owned)

    def test_close_flushes_and_disables_from_worker(self):
        self.assertTrue(self.hw.claim()[0])
        self.hw.close_device()
        self.assertFalse(self.hw.owned)
        self.assertEqual(len(set(x[0] for x in self.backend.writes)), 1)

    def test_timed_out_queued_command_is_cancelled(self):
        entered, unblock = threading.Event(), threading.Event()
        calls = []

        def block():
            entered.set()
            unblock.wait(2.)

        self.backend.block = block
        self.backend.delayed_command = lambda: calls.append('sent')
        self.backend.barrier = lambda: True
        blocker = Future()
        self.hw._tasks.put(('block', (), {}, blocker))
        try:
            self.assertTrue(entered.wait(1.))
            self.hw._CALL_TIMEOUT = .03
            with self.assertRaisesRegex(RuntimeError, 'delayed_command.*请求已取消'):
                self.hw._call('delayed_command')
        finally:
            self.hw._CALL_TIMEOUT = 2.
            unblock.set()
        self.assertTrue(self.hw._call('barrier'))
        self.assertEqual(calls, [])

    def test_running_command_timeout_has_visible_detail(self):
        unblock = threading.Event()
        self.backend.block = lambda: unblock.wait(2.)
        try:
            self.hw._CALL_TIMEOUT = .05
            with self.assertRaisesRegex(RuntimeError, '设备操作仍可能在后台结束'):
                self.hw._call('block')
        finally:
            self.hw._CALL_TIMEOUT = 2.
            unblock.set()


if __name__ == '__main__':
    unittest.main()
