"""Shared admission for the scoped Rooms H1.1 Gazebo runs."""

import json
from pathlib import Path


REPO = Path(__file__).resolve().parents[2]
VERSION = 'exp03-rooms-h11-v1'
LAUNCHER = 'tools/exp03/rooms_launch.py'


def case_config(env):
    ready_path = Path(env['EXP02_READY']).resolve()
    ready_path.relative_to(REPO / 'local-runs')
    ready = json.loads(ready_path.read_text())
    directory = (REPO / ready['case_relative_phase']).resolve()
    directory.relative_to(REPO / 'local-runs')
    network = ready['network']
    if (network['mode'] != 'A' or network['direct_reference'] is not True
            or network['ros_delay']['condition'] != 'A0'
            or env.get('ROS_DOMAIN_ID') != '92' or env.get('NET01_TIME_CONTROL') != '1'
            or env.get('NET01_DIRECT_REFERENCE') != '1'
            or env.get('NET01_SESSION_ID') != str(network['session_id'])
            or ready['coordination_variant']['localization_launcher'] != LAUNCHER
            or not all(ready.get(key) is True for key in ('execution_authorized',
                'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise ValueError('Rooms H1.1 requires its released ROS-direct Gazebo case')
    order_path = (REPO / ready['exp02']['workorder']).resolve()
    order_path.relative_to(REPO / 'local-runs')
    order = json.loads(order_path.read_text())
    config = ready.get('exp03_rooms')
    if (config != order.get('rooms') or not isinstance(config, dict)
            or config.get('version') != VERSION or config.get('mode') not in ('calibration', 'exploration')
            or (config['mode'] == 'exploration') != (order['mode'] == 'exploration')):
        raise ValueError('Rooms H1.1 mode differs from the sealed workorder')
    return directory, network['session_id'], config
