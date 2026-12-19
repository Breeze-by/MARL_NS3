"""Bridge only the local SLAM and delivered maps for one Waffle."""
import argparse
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_t98.transport import ROBOT_DOMAINS, TRANSPORT


def main():
    import rclpy
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'net01'))
    import shared_navigation_map as shared

    parser = argparse.ArgumentParser()
    parser.add_argument('--robot', choices=ROBOT_DOMAINS, required=True)
    args, ros_args = parser.parse_known_args()
    robot = args.robot
    config = json.loads(Path(os.environ['EXP02_READY']).read_text())
    if (config['robot']['name'] != robot
            or config['tb_t98'] != dict(transport=TRANSPORT, domain=ROBOT_DOMAINS[robot])
            or str(config['network']['session_id']) != os.environ['NET01_SESSION_ID']):
        raise ValueError('Relay robot, domain or session differs from its calibration')

    rclpy.init(args=ros_args)
    node = rclpy.create_node('shared_navigation_relay', namespace='/'+robot)
    try:
        if node.context.get_domain_id() != ROBOT_DOMAINS[robot]:
            raise ValueError('Wrong robot relay domain')
        path = Path(os.environ['BASE01_RUN_DIR'])/f'shared-navigation-relay-{robot}.jsonl'
        with path.open('x', buffering=1) as trace:
            with patch.object(shared, 'ROBOTS', (robot,)):
                shared.install_robot_relay(node, trace)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
