"""Shared panel protocol and monotonic operator lease, independent of Qt/ROS."""
import json
import math
import time
from .control import source_age

API_VERSION = 1
STATUS_TOPIC = '/teleop/agent/status'
CONTROL_SERVICE = '/teleop/agent/control'
HEARTBEAT_TOPIC = '/teleop/agent/heartbeat'
LEASE_SECONDS = .5
ACTIVE_STATES = {'FULL_STARTING', 'FULL_INACTIVE', 'FULL_ACTIVE', 'STOPPING'}
STATE_TEXT = {'IDLE': '待机', 'STOPPING': '正在停止，等待确认',
              'STOPPED': '已停止跟随', 'FAULT': '故障，输出已请求停止',
              'FULL_STARTING': '整臂准备中', 'FULL_INACTIVE': '整臂已配置，未激活',
              'FULL_ACTIVE': '整臂已激活'}


def decode_object(value):
    result = json.loads(value or '{}', parse_constant=lambda value: (_ for _ in ()).throw(ValueError('nonfinite JSON')))
    if not isinstance(result, dict):
        raise ValueError('JSON object required')
    return result


class OperatorLease:
    def __init__(self, owner, server, now):
        self.owner, self.server, self.last = owner, server, now
        self.sequence = -1

    def receive(self, payload, now):
        message = decode_object(payload)
        sequence = message.get('sequence')
        stamp = message.get('wall_stamp')
        if (message.get('client_id') != self.owner or message.get('server_id') != self.server or
                type(sequence) is not int or sequence <= self.sequence or type(stamp) not in (int, float)):
            return False
        try:
            age = source_age(stamp, time.time(), LEASE_SECONDS)
        except (ValueError, OverflowError):
            return False
        self.sequence, self.last = sequence, now-age
        return True

    def expired(self, now):
        return not math.isfinite(now) or now-self.last > LEASE_SECONDS or now < self.last
