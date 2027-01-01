"""Task-private ROSOrin Gazebo variations, never a source of navigation data.

Rebuild the motor overlay inside rosorin_sim_ws with
./ros.sh bash study/deploy05/perturb_build/build.sh
All magnitudes below are sensitivity test assumptions, not real robot calibration.
"""
import json
import math
from pathlib import Path
import random
from xml.etree import ElementTree as ET

DRIVE = '/media/study/deploy05/perturb_build/build/libperturbed_drive.so'
PROFILES = {
    'mild': dict(body_ratio=1.03, mu=.9, mu2=.006, weak_side_gain=.99,
                 lag_ms=10, wheel_quantum_mps=.001, lidar_yaw_deg=.5,
                 gyro_z_std_rad_s=.0004, gyro_z_bias_mean_rad_s=.00010),
    'rough': dict(body_ratio=1.10, mu=.35, mu2=.01, weak_side_gain=.96,
                  lag_ms=30, wheel_quantum_mps=.004, lidar_yaw_deg=2.,
                  gyro_z_std_rad_s=.0012, gyro_z_bias_mean_rad_s=.00080),
}


# Paired removal of the mounting error; the angle-only control leaves all
# drive physics and IMU noise exactly as in the nominal fixture.
PROFILES['traction']=dict(PROFILES['rough'],lidar_yaw_deg=0.)


def perturb_car(car, profile, seed):
    if profile=='angle':
        rng=random.Random(f"{seed}/{car.get('name')}")
        rng.choice(('left','right'))
        yaw=rng.choice((-1,1))*PROFILES['rough']['lidar_yaw_deg']
        lidar=car.find(".//sensor[@name='ms200']/pose")
        pose=lidar.text.split()
        pose[5]=str(float(pose[5])+math.radians(yaw))
        lidar.text=' '.join(pose)
        return dict(lidar_yaw_offset_deg=yaw)
    p = PROFILES[profile]
    # Identical seed/car pairs get the same directions at both severities.
    rng = random.Random(f"{seed}/{car.get('name')}")
    weak = rng.choice(('left','right'))
    yaw = rng.choice((-1,1))*p['lidar_yaw_deg']
    inertial = car.find("link[@name='base_link']/inertial")
    mass = inertial.find('mass')
    original_mass = float(mass.text)
    for value in [mass,*inertial.find('inertia')]:
        value.text = str(float(value.text)*p['body_ratio'])
    wheels = car.findall("link/collision/surface/friction/ode")
    if len(wheels)!=4:
        raise ValueError('Expected ROSOrin four-wheel contact model')
    for wheel in wheels:
        for key in ('mu','mu2'):
            wheel.find(key).text = str(p[key])
    driver = car.find("plugin[@name='rosorin_drive']")
    if driver.get('filename') != '/media/drive/parking-build/build/librosorin_drive.so':
        raise ValueError('Expected the unmodified campaign parking driver')
    driver.set('filename',DRIVE)
    gains = {side:p['weak_side_gain'] if side==weak else 1. for side in ('left','right')}
    for key,value in dict(left_gain=gains['left'], right_gain=gains['right'],
                          lag_steps=p['lag_ms'], setpoint_quantum=p['wheel_quantum_mps']).items():
        ET.SubElement(driver,key).text = str(value)
    # Change the simulated installation, leaving the nominal URDF/TF fixed.
    lidar = car.find(".//sensor[@name='ms200']/pose")
    pose = lidar.text.split()
    pose[5] = str(float(pose[5])+math.radians(yaw))
    lidar.text = ' '.join(pose)
    noise = car.find(".//sensor[@name='imu']/imu/angular_velocity/z/noise")
    noise.find('stddev').text = str(p['gyro_z_std_rad_s'])
    noise.find('bias_mean').text = str(p['gyro_z_bias_mean_rad_s'])
    return dict(body_kg_before=original_mass,body_kg_after=float(mass.text),
                mass_kg=sum(float(m.text) for m in car.findall('link/inertial/mass')),
                gains=gains,lidar_yaw_offset_deg=yaw)


def apply(out: Path,args):
    path = out/'scene.world'
    tree = ET.parse(path)
    world = tree.find('world')
    if float(world.findtext('physics/max_step_size')) != .001:
        raise ValueError('This actuator lag requires 1 ms physics steps')
    record = dict(profile=args.profile,map=args.map,seed=args.seed,model='ROSOrin_Mecanum',
                  assumptions='simulation sensitivity only')
    if args.profile in ('dynamic','crossing','combo'):
        from study.deploy05.dynamic_fixture import install
        record['obstacle'] = install(world,out,args)
    if args.profile=='angle':
        record['cars']={n:perturb_car(world.find(f"model[@name='{n}']"),'angle',args.seed)
                        for n in ('tb1','tb2','tb3')}
    elif args.profile not in ('dynamic','crossing'):
        severity='mild' if args.profile=='combo' else args.profile
        record.update(severity=severity,parameters=PROFILES[severity],driver=DRIVE,
                      stop='zero, watchdog and latch bypass and clear pending motion',
                      odometry='measured joint velocity integration, unchanged',
                      cars={})
        for name in ('tb1','tb2','tb3'):
            car = world.find(f"model[@name='{name}']")
            record['cars'][name] = perturb_car(car,severity,args.seed)
    with (out/'perturb.json').open('x') as f:
        json.dump(record,f,indent=2)
        f.write('\n')
    tree.write(path,encoding='unicode')
    return record
