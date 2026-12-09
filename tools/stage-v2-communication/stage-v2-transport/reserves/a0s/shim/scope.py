"""Resolve the one explicitly released smoke case in the host or its rootfs."""

import json
import os
from pathlib import Path

TASK = Path(__file__).resolve().parents[3]
REPO = TASK.parents[1]


def scope():
    identity = os.environ['STAGE_V2_TRANSPORT_ARM']
    plan = json.loads((TASK / 'reserves/a0s/PLAN.json').read_text())
    slot, = (slot for slot in plan['slots'] if slot['id'] == identity)
    ready = json.loads((REPO / slot['ready_relative_repo']).read_text())
    network = ready['network']
    if (ready['status'] != 'RELEASED_STAGE_V2_TRANSPORT'
            or not all(ready[key] is True for key in ('execution_authorized', 'authorized_gz01_execution',
                                                     'authorized_net01_execution'))
            or ready['physical_case_id'] != identity or ready['case_relative_phase'] != slot['case_relative_repo']
            or ready['protocol_relative_phase'] != str((TASK / 'reserves/a0s/PLAN.json').relative_to(REPO))
            or ready['scene_relative_phase'] != slot['scene_relative_repo'] or ready['sim_budget'] != 120
            or ready['map'] != 'Rooms6101-Wide-v1' or ready['selection_condition'] != 'plain'
            or ready['fixed_seeds']['physics_seed'] != slot['physics_seed']
            or network['native_rng_seed'] != slot['native_rng_seed'] or network['native_rng_run'] != slot['native_rng_run']
            or network['session_id'] != slot['session_id'] or network['comparison_condition'] != slot['physical_path']
            or network.get('ros_delay') != slot['expected_ros_delay']):
        raise RuntimeError('Runtime shim requires the exact released smoke case.')
    return slot, ready


def runtime_scope():
    slot, ready = scope()
    case = '/mnt/' + slot['case_relative_repo']
    network = ready['network']
    if (os.environ.get('BASE01_RUN_DIR') != case
            or os.environ.get('NET01_SESSION_ID') != str(network['session_id'])
            or os.environ.get('NET01_DIRECT_REFERENCE') != str(int(network['direct_reference']))
            or os.environ.get('NET01_MODE') != network['mode']):
        raise RuntimeError('Unexpected smoke case or transport environment at original entrypoint.')
    return slot, ready, case
