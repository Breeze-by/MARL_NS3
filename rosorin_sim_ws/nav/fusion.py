import os
from pathlib import Path
import yaml
from launch_ros.actions import Node


def localization(ns, tf):
    """Use the stock Humble executables and ROSOrin two-dimensional EKF."""
    folder = Path(__file__).parent
    lib = folder / 'localization/lib'
    env = {'AMENT_PREFIX_PATH': f"{lib.parent}:{os.environ['AMENT_PREFIX_PATH']}",
           'LD_LIBRARY_PATH': f"{lib}:{os.environ['LD_LIBRARY_PATH']}"}
    bias = os.getenv('ROSORIN_FIXED_GYRO')!='1'
    print(f'{ns} complementary filter do_bias_estimation={bias}',flush=True)
    raw = (folder / 'vendor_ekf.yaml').read_text().replace('namespace/', '')
    # Plain 1e-9 scalars are strings under PyYAML's YAML 1.1 resolver.
    ekf = yaml.safe_load(raw.replace('1e-9', '1.0e-9'))['/**']['ros__parameters']
    # The vendor SLAM launch does not start rf2o_laser_odometry.
    ekf = {k:v for k,v in ekf.items() if not k.startswith('odom1')}
    ekf['use_sim_time'] = True
    return [
        Node(executable=str(folder/'raw_imu.py'), namespace=ns, output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(executable=str(lib/'imu_complementary_filter/complementary_filter_node'),
             name='imu_filter', namespace=ns, output='screen', additional_env=env,
             parameters=[dict(use_sim_time=True, use_mag=False, do_bias_estimation=bias,
                              do_adaptive_gain=True, publish_tf=False, orientation_stddev=0.1)],
             remappings=tf+[('imu/data_raw', 'imu_corrected'), ('imu/data', 'imu')]),
        Node(executable=str(lib/'robot_localization/ekf_node'), name='ekf_filter_node',
             namespace=ns, output='screen', additional_env=env, parameters=[ekf],
             remappings=tf+[('odometry/filtered', 'odom')])
    ]
