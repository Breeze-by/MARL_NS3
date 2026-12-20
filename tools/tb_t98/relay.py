"""Bridge one robot's maps and broadcast its sealed static calibration."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_t98.transport import ROBOT_DOMAINS, TRANSPORT
from tools.tb_t98.motion import motion_period_ns
from tools.tb_t98.cadence import STATIC_TF


def broadcast_calibration(node, pose):
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster

    broadcaster = StaticTransformBroadcaster(node)
    if broadcaster.pub_tf.topic_name != f"/{pose['name']}/tf_static":
        raise RuntimeError('Static calibration must be confined to the robot TF namespace')
    # The original static_transform_publisher sends once before the first
    # simulation clock callback, with a zero stamp and no roll, pitch or z.
    tf = TransformStamped()
    tf.header.frame_id = 'merge_map'
    tf.child_frame_id = 'map'
    tf.transform.translation.x = float(pose['x'])
    tf.transform.translation.y = float(pose['y'])
    tf.transform.rotation.z = math.sin(pose['yaw']/2.)
    tf.transform.rotation.w = math.cos(pose['yaw']/2.)
    broadcaster.sendTransform(tf)
    return broadcaster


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
            or config['tb_t98']['transport'] != TRANSPORT
            or config['tb_t98']['domain'] != ROBOT_DOMAINS[robot]
            or str(config['network']['session_id']) != os.environ['NET01_SESSION_ID']):
        raise ValueError('Relay robot, domain or session differs from its calibration')

    rclpy.init(args=ros_args)
    node = rclpy.create_node('shared_navigation_relay', namespace='/'+robot)
    try:
        if node.context.get_domain_id() != ROBOT_DOMAINS[robot]:
            raise ValueError('Wrong robot relay domain')
        if config['tb_t98'].get('static_tf') == STATIC_TF:
            node.calibration = broadcast_calibration(node,config['robot'])
        path = Path(os.environ['BASE01_RUN_DIR'])/f'shared-navigation-relay-{robot}.jsonl'
        with path.open('x', buffering=1) as trace:
            with patch.object(shared, 'ROBOTS', (robot,)):
                if motion_period_ns(config['tb_t98']):
                    from tools.tb_t98.map_identity import install_relay
                    install_relay(shared,node,trace,robot)
                else:
                    shared.install_robot_relay(node, trace)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
