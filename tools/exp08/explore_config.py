"""Shared EXP-08 identity, kinematic screen and bounded search contract."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
VERSION = 'dynamic-route-lease-v1'
PERMIT_TOPIC = '/exp08/route_permits'
LAUNCHER = 'tools/exp08/explore_launch.py'
HQ = 'tools/exp08/hq.py'
# The observed H1.1 envelope, including the original .25 m Nav2 radius.
# This is a provisional simulation bound, not a physical safety certification.
BODY = .31
STOP_TRAVEL = .12
ENVELOPE = BODY + STOP_TRAVEL
PARK_CLEARANCE = BODY + ENVELOPE
MAX_SAMPLE_AGE = .12
MAX_PLAN_AGE = 2.
GOAL_TOLERANCE = .25
MAX_WAIT = 35.  # sim seconds, also bounded by the original task/G140 gates
BUDGET = dict(horizon=8, c1_expansions=100, c2_high=100, c2_low=1000, wall_s=.02)


def private_topic(robot, source):
    return f'/{robot}/exp08/{source}_cmd_vel'


def case_config(env):
    ready_path = Path(env['EXP02_READY']).resolve()
    ready_path.relative_to(ROOT / 'local-runs')
    ready = json.loads(ready_path.read_text())
    directory = (ROOT / ready['case_relative_phase']).resolve()
    directory.relative_to(ROOT / 'local-runs')
    network = ready['network']
    setup = ready['coordination_variant']
    config = ready['exp05_maps']
    order = json.loads((ROOT / ready['exp02']['workorder']).read_text())
    if (ready['exp08']['id'] != 'waffle-coordination-v1'
            or ready['exp08'] != order['exp08']
            or ready['exp08']['coordination_revision'] != VERSION
            or ready['exp08']['solver_budget'] != BUDGET
            or ready['exp02']['phase'] != 'tb_compare'
            or network['mode'] != 'A' or not network['direct_reference']
            or network['ros_delay']['condition'] != 'A0'
            or env['ROS_DOMAIN_ID'] != '92' or env['NET01_TIME_CONTROL'] != '1'
            or env['NET01_DIRECT_REFERENCE'] != '1'
            or env['NET01_SESSION_ID'] != str(network['session_id'])
            or setup['localization_launcher'] != LAUNCHER or setup['hq_bootstrap'] != HQ
            or Path(env['BASE01_RUN_DIR']).resolve() != directory
            or config != order['exp05_maps'] or order['mode'] != 'exploration'
            or config['coordination_variant'] not in ('C1', 'C2')
            or config['frontier_variant'] != 'F1' or config['assignment_variant'] not in ('A1', 'A2')
            or not all(ready[key] is True for key in ('execution_authorized',
                        'authorized_gz01_execution','authorized_net01_execution'))):
        raise ValueError('EXP-08 requires its own released ROS-direct F1 exploration order')
    return directory, network['session_id'], config['coordination_variant']
