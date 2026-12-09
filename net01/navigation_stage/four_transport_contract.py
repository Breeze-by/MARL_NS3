"""Validate the stage-v2 runtime environment exported by the four-arm runner."""

import shared_navigation_map
from execution_profile import WALL_TRANSPORT_PROFILE_ID


def validate_environment(env, *, headquarters):
    direct = env.get('NET01_DIRECT_REFERENCE')
    topology = (env.get('NET01_MODE'), direct, env.get('NET01_ROS_DELAY_WALL_MS'))
    if env.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID or topology not in (
            ('A', '1', '0'),    # A0
            ('A', '0', '0'),    # D0
            ('A', '0', '500'),  # D500
            ('B', '0', None)):  # B
        raise ValueError('Stage-v2 requires the admitted A0, D0, D500 or B transport environment')

    domain = '91' if headquarters and direct == '0' else '92'
    if env.get('ROS_DOMAIN_ID') != domain:
        raise ValueError(f'Stage-v2 requires ROS_DOMAIN_ID={domain} for this entrypoint and transport')

    if (shared_navigation_map.selected(env) != shared_navigation_map.ACTIVE_ROUTE_VERSION
            or env.get(shared_navigation_map.SEED_ROUTE_ENV) != shared_navigation_map.SEED_ROUTE_VERSION):
        raise ValueError('Stage-v2 requires the original V4 active-route and approved seed-route revisions')
