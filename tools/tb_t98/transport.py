"""Transport and per-robot domains shared by v3 planning, launch and audit."""
from net01.execution_profile import WALL_TRANSPORT_PROFILE_ID


TRANSPORT = 'gateway-isolated-v2'
ROBOT_DOMAINS = {'tb1': 93, 'tb2': 94, 'tb3': 95}
DELAY = dict(condition='D0', one_way_wall_ms=0)
LAUNCHER = 'tools/tb_t98/isolated_launch.py'


def validate_transport(ready):
    net = ready['network']
    if (ready['tb_t98'].get('transport') != TRANSPORT
            or ready['tb_t98'].get('robot_domains') != ROBOT_DOMAINS
            or net.get('execution_profile') != WALL_TRANSPORT_PROFILE_ID
            or (net.get('domain_C'), net.get('domain_R')) != (91, 92)
            or net.get('mode') != 'A' or net.get('direct_reference') is not False
            or net.get('comparison_condition') != 'A1' or net.get('ros_delay') != DELAY
            or type(net['ros_delay']['one_way_wall_ms']) is not int
            or net.get('physical_delay') is not None or net.get('no_fallback') is not True
            or net.get('raw_destination') is not True or net.get('capture_central_map') is not True):
        raise ValueError('Expected the v3 D0 gateway, C91, simulation 92 and robot domains 93–95')


def check_hq_inputs(node):
    """Run after construction, before the first HQ spin or decision."""
    from rclpy.action import ActionClient

    robots = ('tb1', 'tb2', 'tb3')
    commands = {f'/{robot}/cmd_vel' for robot in robots}
    for sub in tuple(node.subscriptions_kept):
        if sub.topic_name in commands:
            if not node.destroy_subscription(sub):
                raise RuntimeError('Failed to remove the unused HQ velocity subscription')
            node.subscriptions_kept.remove(sub)

    expected = {'/merge_map', '/peer_keepout_state'}
    expected.update(f'/{robot}/{topic}' for robot in robots for topic in (
        'tf', 'tf_static', 'odom', 'map', 'local_costmap/costmap', 'plan', 'shared_navigation/link_map'))
    topics = {sub.topic_name for sub in node.subscriptions} - {'/clock', '/parameter_events'}
    actions = sorted(client._action_name for client in node.waitables if isinstance(client, ActionClient))
    domain = node.context.get_domain_id()
    if (domain != 91 or topics != expected
            or actions != [f'/{robot}/navigate_to_pose' for robot in robots]):
        raise RuntimeError(f'Unexpected C91 HQ inputs: {domain}, {topics}, {actions}')
    node.record(dict(kind='gateway_hq_inputs', sim=node.now(), domain=domain,
                     topics=sorted(topics), actions=actions))
