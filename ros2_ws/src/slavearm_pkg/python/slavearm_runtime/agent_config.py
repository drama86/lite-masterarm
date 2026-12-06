"""Validated user configuration; never mutate installed package files."""
import math
import os
from pathlib import Path
import time
import uuid
import yaml
from teleop_core.control import Coordinates, MODEL_LOWER, MODEL_UPPER
from .entry_config import load_full


def full_values(config):
    full = load_full(config)
    with open(full['left_params']) as stream:
        driver = yaml.safe_load(stream)['/left_arm/manipulator_driver']['ros__parameters']
    with open(full['config']) as stream:
        adapter = yaml.safe_load(stream)['ad10_teleop']['ros__parameters']
    return dict(ids=driver['motor_can_ids'], names=driver['joint_names'],
                scale=adapter['scale'], offset=adapter['offset'], max_velocity=adapter['max_velocity'],
                lower=driver['joint.position_limit_min'], upper=driver['joint.position_limit_max'],
                hardware_calibrated=bool(adapter['hardware_calibrated']))


def save_full(config, destination, values):
    keys = {'scale', 'offset', 'max_velocity', 'lower', 'upper', 'hardware_calibrated'}
    if set(values) != keys or type(values['hardware_calibrated']) is not bool:
        raise ValueError('整臂配置字段不完整')
    for key in keys-{'hardware_calibrated'}:
        data = values[key]
        if (not isinstance(data, list) or len(data) != 5 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in data)):
            raise ValueError(key+' 必须包含五个有限数值')
    if any(abs(v) < .001 or abs(v) > 10 for v in values['scale']):
        raise ValueError('坐标比例绝对值应在 0.001..10 之间')
    if any(not 0 < v <= 10 for v in values['max_velocity']):
        raise ValueError('整臂最高速度应在 0..10 rad/s 之间')
    if any(not -100 <= lo < hi <= 100 for lo, hi in zip(values['lower'], values['upper'])):
        raise ValueError('位置上下界无效；单位为 rad')
    Coordinates(tuple(values['scale']), tuple(values['offset'])).intersect_limits(
        values['lower'], values['upper'], MODEL_LOWER[:5], MODEL_UPPER[:5])
    full = load_full(config)
    with open(full['left_params']) as stream:
        driver_doc = yaml.safe_load(stream)
    with open(full['config']) as stream:
        adapter_doc = yaml.safe_load(stream)
    driver = driver_doc['/left_arm/manipulator_driver']['ros__parameters']
    adapter = adapter_doc['ad10_teleop']['ros__parameters']
    driver['joint.position_limit_min'], driver['joint.position_limit_max'] = values['lower'], values['upper']
    for key in ('scale', 'offset', 'max_velocity', 'hardware_calibrated'):
        adapter[key] = values[key]
    # Write a new immutable revision, then atomically switch the entry file.
    # A failed save cannot leave mixed old/new limits and mappings.
    destination = Path(destination)
    revision = destination.parent/('revision-'+time.strftime('%Y%m%d_%H%M%S')+'-'+uuid.uuid4().hex[:8])
    revision.mkdir(parents=True)
    for name, document in (('left_arm.yaml', driver_doc), ('teleop_ad10.yaml', adapter_doc)):
        (revision/name).write_text(yaml.safe_dump(document, sort_keys=False), encoding='utf-8')
    entry = {'full_arm': {'can_interface': full['can_interface'],
                          'left_params': str(revision/'left_arm.yaml'),
                          'config': str(revision/'teleop_ad10.yaml')}}
    temporary = revision/'entry.yaml'
    temporary.write_text(yaml.safe_dump(entry, sort_keys=False), encoding='utf-8')
    load_full(temporary)
    os.replace(temporary, destination)
    return str(destination)
