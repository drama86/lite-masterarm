"""Single-owner session, freshness and arbitration; clocks injected for tests."""
from collections import OrderedDict
from dataclasses import dataclass
import math
import uuid
from .control import MAPPING_VERSION, vector, clamp, source_age

DISCONNECTED, READY, FOLLOWING, FORCE_FEEDBACK, FAULT = range(5)
CREATE, FOLLOW, FORCE, STOP, RESET = range(5)


@dataclass(frozen=True)
class Result:
    success: bool
    message: str
    session_id: str
    state: int
    reference: tuple
    lower: tuple
    upper: tuple


class SlaveSession:
    def __init__(self, lower, upper, velocity, calibrated=False, timeout=.1):
        self.lower, self.upper = vector(lower), vector(upper)
        self.velocity = vector(velocity)
        if any(lo >= hi for lo, hi in zip(self.lower, self.upper)):
            raise ValueError('invalid limits')
        if any(v <= 0 for v in self.velocity) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('velocity and timeout must be positive')
        self.calibrated, self.timeout = calibrated, timeout
        self.state, self.reason = DISCONNECTED, 'waiting for measured positions'
        self.session_id = self.owner = ''
        self.position = [0.]*6
        self.sample_time = [-math.inf]*6
        self.reference = tuple(self.position)
        self.output = list(self.position)
        self.last_sequence = 0
        self.origin_stamp = None
        self.last_receive = -math.inf
        self.last_tick = None
        self.limited = False
        self.requests = OrderedDict()
        self.hold = True

    def healthy(self, now):
        return all(0 <= now-t <= self.timeout for t in self.sample_time[:5])

    def feedback(self, positions, ages_s, valid, now, fault=''):
        q, ages = vector(positions), vector(ages_s)
        if len(valid) != 6:
            raise ValueError('expected six validity flags')
        for i in range(6):
            self.position[i] = q[i]
            self.sample_time[i] = now-ages[i] if valid[i] and ages[i] >= 0 else -math.inf
        if fault and self.state != DISCONNECTED:
            self.trip(fault)
        elif self.state == DISCONNECTED and self.healthy(now):
            self.state, self.reason = READY, 'measured positions ready'

    def trip(self, reason):
        self.state, self.reason, self.hold = FAULT, reason, True
        self.output = list(self.position)
        self.origin_stamp = None

    def manage(self, operation, owner, request_id, sid, mapping_version, master_reference, now):
        signature = (operation, owner, sid, mapping_version, tuple(master_reference))
        key = (owner, request_id)
        if key in self.requests:
            old_signature, result = self.requests[key]
            if old_signature == signature:
                return result
            return self._result(False, 'request id reused with different arguments')
        try:
            vector(master_reference)
            if not owner or not request_id:
                raise ValueError('owner and request id required')
            if operation != STOP and mapping_version != MAPPING_VERSION:
                raise ValueError('mapping version mismatch')
            if operation == STOP:
                # Any operator may stop; only the owner can start or reset.
                self.state = READY if self.healthy(now) else DISCONNECTED
                self.reason, self.hold = 'stopped; align again before following', True
                self.output = list(self.position)
                self.session_id = self.owner = ''
                self.origin_stamp = None
            elif operation == CREATE:
                if self.state in (FOLLOWING, FORCE_FEEDBACK) or self.session_id:
                    raise ValueError('control already owned; stop or reset first')
                if self.state == FAULT or not self.healthy(now):
                    raise ValueError('fresh complete feedback required')
                if not self.calibrated:
                    raise ValueError('hardware mapping is not calibrated')
                if any(not lo <= x <= hi for x, lo, hi in
                       zip(self.position[:5], self.lower[:5], self.upper[:5])):
                    raise ValueError('measured reference outside calibrated limits')
                self.session_id, self.owner = str(uuid.uuid4()), owner
                self.reference = tuple(self.position)
                self.output = list(self.position)
                self.last_sequence, self.origin_stamp = 0, None
                self.state, self.reason = READY, 'aligned; follow remains disabled'
            else:
                if not self.session_id or sid != self.session_id or owner != self.owner:
                    raise ValueError('session/owner mismatch')
                if operation == RESET:
                    if not self.healthy(now):
                        raise ValueError('feedback still invalid')
                    self.session_id = self.owner = ''
                    self.state, self.reason, self.hold = READY, 'reset; alignment required', True
                    self.origin_stamp = None
                elif operation == FOLLOW:
                    if self.state != READY or not self.healthy(now):
                        raise ValueError('alignment and fresh feedback required')
                    self.state, self.reason = FOLLOWING, 'following'
                    self.last_receive = now
                    self.origin_stamp = None
                    self.hold = False
                elif operation == FORCE:
                    if self.state != FOLLOWING or not self.healthy(now):
                        raise ValueError('following and fresh feedback required')
                    self.state, self.reason = FORCE_FEEDBACK, 'force feedback enabled'
                else:
                    raise ValueError('unknown operation')
            result = self._result(True, self.reason)
        except (ValueError, TypeError) as exc:
            result = self._result(False, str(exc))
        self.requests[key] = (signature, result)
        while len(self.requests) > 256:
            self.requests.popitem(last=False)
        return result

    def _result(self, success, reason):
        return Result(success, reason, self.session_id, self.state,
                      self.reference, self.lower, self.upper)

    def accept(self, sid, sequence, stamp, validity_ms, version, positions, valid, now, wall):
        if self.state not in (FOLLOWING, FORCE_FEEDBACK):
            raise ValueError('following disabled')
        if sid != self.session_id or version != MAPPING_VERSION:
            raise ValueError('session or mapping mismatch')
        if sequence <= self.last_sequence:
            raise ValueError('duplicate or reordered sequence')
        if len(valid) != 6 or not all(valid[:5]):
            raise ValueError('all five joint targets required')
        q = vector(positions)
        if not 0 < validity_ms <= int(self.timeout*1000):
            raise ValueError('invalid validity period')
        age = source_age(stamp, wall, validity_ms/1000.)
        if not self.healthy(now):
            raise ValueError('feedback stale')
        self.target = q
        self.origin_stamp = stamp
        self.last_receive = now-age
        self.last_sequence = sequence
        self.hold = False

    def tick(self, now, wall):
        dt = .02 if self.last_tick is None else clamp(now-self.last_tick, 0., .1)
        self.last_tick = now
        if self.state in (FOLLOWING, FORCE_FEEDBACK):
            if not self.healthy(now):
                self.trip('joint position feedback timeout')
            elif now-self.last_receive > self.timeout:
                self.trip('command timeout')
            elif self.origin_stamp is not None:
                try:
                    source_age(self.origin_stamp, wall, self.timeout)
                except ValueError:
                    self.trip('origin command expired')
                else:
                    self.limited = False
                    for i in range(5):
                        bounded = clamp(self.target[i], self.lower[i], self.upper[i])
                        next_q = self.output[i] + clamp(bounded-self.output[i],
                                                      -self.velocity[i]*dt, self.velocity[i]*dt)
                        self.limited |= abs(next_q-self.target[i]) > 1e-9
                        self.output[i] = next_q
        if self.state == READY and not self.healthy(now):
            if self.session_id:
                self.trip('aligned feedback expired')
            else:
                self.state, self.reason = DISCONNECTED, 'waiting for measured positions'
        return tuple(self.output)
