"""Resolve and validate the Jetson full-arm deployment configuration."""
from pathlib import Path
import yaml


def load_full(path):
    path = Path(path).expanduser().resolve()
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError('teleop configuration must be a mapping')
    settings = data.get('full_arm')
    if not isinstance(settings, dict):
        raise ValueError('missing full_arm configuration')
    if set(settings) != {'can_interface', 'left_params', 'config'}:
        raise ValueError('full_arm requires can_interface, left_params and config')
    settings = dict(settings)
    for key in ('left_params', 'config'):
        target = Path(settings[key]).expanduser()
        settings[key] = str((path.parent/target).resolve())
        if not Path(settings[key]).is_file():
            raise ValueError(f'missing full-arm file: {settings[key]}')
    with open(settings['left_params'], encoding='utf-8') as stream:
        driver = yaml.safe_load(stream)
    with open(settings['config'], encoding='utf-8') as stream:
        teleop = yaml.safe_load(stream)
    try:
        params = driver['/left_arm/manipulator_driver']['ros__parameters']
        ids, names = params['motor_can_ids'], params['joint_names']
        coordinates = teleop['ad10_teleop']['ros__parameters']
        if not (len(ids) == len(names) == 5 and len(set(ids)) == len(set(names)) == 5
                and len(coordinates['scale']) == len(coordinates['offset']) == 5):
            raise ValueError('full_arm requires five distinct motors/joints and five coordinate mappings')
    except (KeyError, TypeError) as exc:
        raise ValueError('invalid full-arm ROS parameter structure') from exc
    return settings
