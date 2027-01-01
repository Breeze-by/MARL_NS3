"""Second, output-only filter chain consuming the original IMU and wheel topics."""
from pathlib import Path
import os
import yaml
from launch_ros.actions import Node

def no_bias():
    base=Path('/media/nav')
    lib=base/'localization/lib'
    env={'AMENT_PREFIX_PATH':f"{lib.parent}:{os.environ['AMENT_PREFIX_PATH']}",
         'LD_LIBRARY_PATH':f"{lib}:{os.environ['LD_LIBRARY_PATH']}"}
    tf=[('/tf','tf'),('/tf_static','tf_static')]
    raw=(base/'vendor_ekf.yaml').read_text().replace('namespace/','').replace('1e-9','1.0e-9')
    cfg=yaml.safe_load(raw)['/**']['ros__parameters']
    cfg={k:v for k,v in cfg.items() if not k.startswith('odom1')}
    cfg.update(imu0='imu_off',use_sim_time=True,publish_tf=False)
    return [
        Node(executable=str(lib/'imu_complementary_filter/complementary_filter_node'),
             name='imu_filter_off',namespace='/tb1',additional_env=env,output='screen',
             parameters=[dict(use_sim_time=True,use_mag=False,do_bias_estimation=False,
                     do_adaptive_gain=True,publish_tf=False,orientation_stddev=.1)],
             remappings=tf+[('imu/data_raw','imu_corrected'),('imu/data','imu_off')]),
        Node(executable=str(lib/'robot_localization/ekf_node'),name='ekf_off',namespace='/tb1',
             additional_env=env,parameters=[cfg],output='screen',
             remappings=tf+[('odometry/filtered','odom_off')])]
