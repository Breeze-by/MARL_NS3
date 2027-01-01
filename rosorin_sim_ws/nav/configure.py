"""Apply ROSOrin chassis and MS200 limits to the generated research stack."""
from pathlib import Path

import yaml


# Projected extents of the complete vendor base_link_mec.stl, rounded outwards.
FLEET_PADDING = .115
FOOTPRINT = '[[0.142,0.106],[0.142,-0.107],[-0.134,-0.107],[-0.134,0.106]]'


def adapt(case, robots=('tb1', 'tb2', 'tb3'), arrival='anchor'):
    for robot in robots:
        nav_path = Path(case) / f'peer_nav2_{robot}.yaml'
        slam_path = Path(case) / f'slam_{robot}.yaml'
        nav = yaml.safe_load(nav_path.read_text())
        slam = yaml.safe_load(slam_path.read_text())

        # ROSOrin's cmd_vel callback clips at 0.2 m/s and 0.5 rad/s.
        # Keep the research DWB + Smac2D stack and disable lateral commands.
        controller = nav['controller_server']['ros__parameters']
        follow = controller['FollowPath']
        controller['goal_checker']['xy_goal_tolerance'] = follow['xy_goal_tolerance'] = 0.10
        follow.update(max_vel_x=0.2, max_speed_xy=0.2, max_vel_theta=0.5,
                      min_vel_y=0.0, max_vel_y=0.0, vy_samples=1)
        # Around a wall end, moving along the bend can increase DWB's
        # Manhattan distance to a far-side goal. Score progress toward the
        # next 0.8 m of the plan, beyond the 0.2 m/s * 1.7 s rollout.
        follow.update(shorten_transformed_plan=True, forward_prune_distance=0.8)
        # Align with the first local path segment before translating. With
        # sideways drive disabled, a forward arc can trap a corner of the
        # padded footprint against a wall during a large heading change.
        follow.update(primary_controller=follow['plugin'],
                      plugin='nav2_rotation_shim_controller::RotationShimController',
                      angular_dist_threshold=0.35, angular_disengage_threshold=0.35,
                      forward_sampling_distance=0.4,
                      rotate_to_heading_angular_vel=follow['max_vel_theta'],
                      max_angular_accel=follow['acc_lim_theta'],
                      simulate_ahead_time=follow['sim_time'], closed_loop=True,
                      rotate_to_goal_heading=False)
        if arrival != 'baseline':
            # Do not report success on merely entering the 10 cm circle. Keep
            # measuring position through deceleration and the final turn.
            controller['goal_checker'].update(plugin='nav2_controller::StoppedGoalChecker',
                stateful=False, trans_stopped_velocity=.015, rot_stopped_velocity=.10)
            follow.update(trans_stopped_velocity=.01, sim_time=1.2 if arrival=='longer' else .8,
                          decel_lim_x=-1., debug_trajectory_details=False,
                          publish_evaluation=False, publish_trajectories=False)
        if arrival in ('anchor', 'approach'):
            nav['planner_server']['ros__parameters']['GridBased'].update(
                plugin='rosorin::AnchoredSmac2D', tolerance=0.)
        if arrival == 'approach':
            follow['RotateToGoal.class'] = 'rosorin::ApproachCritic'
        smoother = nav['velocity_smoother']['ros__parameters']
        smoother.update(max_velocity=[0.2, 0.0, 0.5], min_velocity=[-0.2, 0.0, -0.5])
        nav['behavior_server']['ros__parameters']['max_rotational_vel'] = 0.5
        for layer in ('local_costmap', 'global_costmap'):
            params = nav[layer][layer]['ros__parameters']
            if params['robot_base_frame'] != 'base_link':
                raise ValueError(f'{robot} {layer} footprint requires the base_link CAD origin')
            params.pop('robot_radius', None)
            params['footprint'] = FOOTPRINT
        slam[f'/{robot}/slam_toolbox']['ros__parameters'].update(
            min_laser_range=0.03, max_laser_range=12.0)
        nav_path.write_text(yaml.safe_dump(nav, sort_keys=False))
        slam_path.write_text(yaml.safe_dump(slam, sort_keys=False))
