"""Run the project's local mapping and navigation against one simulated ROSOrin."""
import json
import os
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from configure import adapt, FLEET_PADDING
from fusion import localization


def setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    coordinated = LaunchConfiguration('coordinated').perform(context)=='true'
    ns = '/' + robot
    out = Path(tempfile.mkdtemp(prefix='rosorin-nav-'))
    project = Path(get_package_share_directory('multi_robot'))
    contracts = Path('/mnt/net01/config')
    nav_path = out / f'peer_nav2_{robot}.yaml'
    slam_path = out / f'slam_{robot}.yaml'

    # Standalone mode has no peers or shared map. Use local SLAM directly.
    source = Path(get_package_share_directory('slam_toolbox')) / 'config/mapper_params_online_multi_async.yaml'
    slam = yaml.safe_load(source.read_text().replace('$(var namespace)', ns))
    slam[ns + '/slam_toolbox']['ros__parameters'].update(
        do_loop_closing=LaunchConfiguration('loop_closing').perform(context)=='true',
        loop_match_minimum_response_fine=0.75,
        map_update_interval=0.5)
    if coordinated:
        slam[ns+'/slam_toolbox']['ros__parameters'].update(
            minimum_travel_distance=.20,minimum_travel_heading=.20,minimum_time_interval=.25)
        if os.getenv('ROSORIN_FLEET_STOP')=='1':
            slam[ns+'/slam_toolbox']['ros__parameters']['scan_topic']='scan_corrected'
    slam_path.write_text(yaml.safe_dump(slam, sort_keys=False))

    nav = yaml.safe_load((project / 'params' / f'nav2_params_{robot}_0.yaml').read_text())
    for name in ('controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                 'bt_navigator', 'waypoint_follower', 'velocity_smoother'):
        nav.setdefault(name, {}).setdefault('ros__parameters', {})['use_sim_time'] = True
    global_params = nav['global_costmap']['global_costmap']['ros__parameters']
    global_params['rolling_window'] = False
    global_params['static_layer']['footprint_clearing_enabled'] = True
    if coordinated:
        # Keep route clearance outside the local lidar trip radius. Increase
        # the cost of wall-hugging paths and shorten map-clear recovery.
        for layer in ('global_costmap','local_costmap'):
            p=nav[layer][layer]['ros__parameters']
            p['footprint_padding']=FLEET_PADDING
            p['inflation_layer'].update(inflation_radius=.68,cost_scaling_factor=3.0)
        global_params['update_frequency']=3.0
        if os.getenv('ROSORIN_LOCAL20')=='1' or os.getenv('ROSORIN_JOINT')=='1':
            # A controller recovery waits for a current local map after clear.
            local=nav['local_costmap']['local_costmap']['ros__parameters']
            local['update_frequency']=40.0 if os.getenv('ROSORIN_JOINT')=='1' else 20.0
            print(f'{ns} local_costmap update_frequency={local["update_frequency"]}',flush=True)
        # Match the 20 Hz controller when rotating or backing up. A 10 Hz
        # recovery publisher leaves only 50 ms before the velocity watchdog.
        nav['behavior_server']['ros__parameters']['cycle_frequency']=20.0
    nav['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
        contracts / 'NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml')
    planner = nav['planner_server']['ros__parameters']['GridBased']
    smac = json.loads((contracts / 'NAVIGATION_SMAC2D_FLOOR_V4.json').read_text())
    planner.pop('use_astar')
    for key in ('plugin', 'use_final_approach_orientation', 'downsample_costmap',
                'downsampling_factor', 'smoother'):
        planner[key] = smac[key]
    if LaunchConfiguration('planner').perform(context) == 'navfn':
        planner.clear()
        planner.update(plugin='nav2_navfn_planner/NavfnPlanner', use_astar=True,
                       tolerance=0.0, allow_unknown=True, use_final_approach_orientation=False)
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    critic = json.loads((contracts / 'NAVIGATION_DWB_FOOTPRINT_PREVENTION_V1.json').read_text())
    follow['critics'][follow['critics'].index(critic['original_critic'])] = critic['selected_critic']
    follow.pop('BaseObstacle.scale')
    follow['ObstacleFootprint.scale'] = critic['selected_configured_scale']
    nav_path.write_text(yaml.safe_dump(nav, sort_keys=False))
    arrival = LaunchConfiguration('arrival').perform(context)
    extra = []
    if arrival in ('anchor', 'approach'):
        if LaunchConfiguration('planner').perform(context) != 'smac':
            raise ValueError('anchor applies to Smac2D only')
        packages = ['anchor'] if arrival == 'anchor' else ['anchor', 'approach']
        plugins = [str(Path(__file__).parent/'control'/name/'install') for name in packages]
        extra.append(SetEnvironmentVariable('AMENT_PREFIX_PATH', ':'.join([*plugins, os.environ['AMENT_PREFIX_PATH']])))
    adapt(out, [robot], arrival)

    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    if coordinated:
        from fleet_shutdown import handlers
        extra.extend(handlers())
        if 'ROSORIN_CONTROL_CPUS' in os.environ:
            from launch.actions import SetLaunchConfiguration
            cpu=os.environ['ROSORIN_CONTROL_CPUS'].split(',')[int(robot[-1])-1]
            extra.extend([SetLaunchConfiguration('launch-prefix-filter','^controller_server$'),
                          SetLaunchConfiguration('launch-prefix','taskset -c '+cpu)])
            print(f'{ns} controller_cpu={cpu}',flush=True)
    fusion = localization(ns, tf) if LaunchConfiguration('use_ekf').perform(context)=='true' else []
    description=Path('/media/rosorin.urdf').read_text()
    if 'ROSORIN_LIDAR_YAW' in os.environ:
        from xml.etree import ElementTree as ET
        tree=ET.fromstring(description)
        origin=tree.find("joint[@name='lidar']/origin")
        yaw=float(os.environ['ROSORIN_LIDAR_YAW'])
        origin.set('rpy',f'0 0 {yaw}')
        description=ET.tostring(tree,encoding='unicode')
        print(f'{ns} fitted lidar yaw={yaw}',flush=True)
    return [
        *extra,
        *fusion,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=ns, remappings=tf, parameters=[{'use_sim_time': True,
             'robot_description': description}]),
        Node(package='slam_toolbox', executable='multirobot_slam_toolbox_node',
             name='slam_toolbox', namespace=ns, output='screen',
             remappings=tf + [('/map', 'map'), ('/map_metadata', 'map_metadata')],
             parameters=[str(slam_path), {'use_sim_time': True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            project / 'launch/nav2_bringup/bringup_launch.py')),
            launch_arguments=dict(slam='True', namespace=ns, use_namespace='True',
                                  map='', map_server='False', params_file=str(nav_path),
                                  autostart=LaunchConfiguration('autostart'), use_sim_time='True').items())
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('coordinated',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('autostart',default_value='True'),
        DeclareLaunchArgument('arrival', default_value='anchor', choices=['baseline','settle','longer','anchor','approach']),
        DeclareLaunchArgument('planner', default_value='smac', choices=['smac','navfn']),
        DeclareLaunchArgument('loop_closing', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('use_ekf', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('robot', default_value='tb1', choices=['tb1', 'tb2', 'tb3']),
        OpaqueFunction(function=setup)])
