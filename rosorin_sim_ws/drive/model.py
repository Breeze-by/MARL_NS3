"""ROSOrin Mecanum in Gazebo Classic. Distances are in metres, angles in radians."""
from math import pi
from pathlib import Path
from xml.etree import ElementTree as ET


# Controller parameters (ROSOrin odom_publisher_node.py), not visual wheel centres.
WHEELBASE, TRACK, R = .17706, .17165, .040
ARM = (WHEELBASE + TRACK) / 2
# Geometry fitted to the real description package's base_link_mec.stl, drive/split_cad.py.
# The base footprint is centred between axles. Level the 0.39 mm CAD height difference.
LX, LY = .171564/2, .174177/2
BASE = (-.00519, .000028, .023096)
WHEELS = ('front_left', 'rear_left', 'front_right', 'rear_right')
WIDTH = .037564
MASS = 2.66  # Hiwonder ROSOrin standard mecanum, 277 x 212 x 166 mm
POINTS = 450  # MS200 4500 Hz at 10 rev/s
RANGE_MIN, RANGE_MAX = .03, 12.0  # MS200 A0 table 2-1, 90% reflectivity
HERE = Path(__file__).resolve().parent
URDF = HERE.parent / 'src/rosorin_description/urdf'
# Bounding boxes of the separate parts in base_link coordinates, not a solid
# block between the wheels. The elevated lidar is a cylinder.
PARTS = {
    'base_collision': (.004945,.000075,.024025,.27329,.12259,.04805),
    'tail': (-.12412,.000075,.025025,.01966,.12431,.04205),
    'upper': (-.03922,.000075,.078745,.17404,.12821,.06161),
    'camera_mount': (.05346,.000075,.06101,.06524,.11985,.02578),
    'camera': (.05817,.00008,.09137,.02068,.07656,.0218),
    'microphone': (-.068965,-.00292,.12097,.11011,.09016,.02284),
    'front_motors': (.090972,0,.01977,.03690,.13574,.04554),
    'rear_motors': (-.080592,0,.01977,.03690,.13574,.04554),
}


def xyz(v):
    return ' '.join(str(x) for x in v)


def wheel(name, meshes, ns, cad):
    x = LX if name.startswith('front') else -LX
    y = LY if name.endswith('left') else -LY
    # The vendor CAD uses the inside wheel face as its origin. Our split
    # meshes use the mid-plane. The inertial axes at the COM are parallel.
    cx, cy, cz = map(float, cad.find('origin').get('xyz').split())
    cy -= .019040 if y > 0 else -.019040
    tensor = ''.join(f'<{k}>{v}</{k}>' for k,v in cad.find('inertia').items())
    return f"""
    <link name="{name}_link">
      <pose>{x} {y} {R} 0 0 0</pose>
      <inertial><pose>{cx} {cy} {cz} 0 0 0</pose>
        <mass>{cad.find('mass').get('value')}</mass><inertia>{tensor}</inertia></inertial>
      <visual name="{name}_visual"><geometry><mesh><uri>file://{meshes}/{name}.stl</uri></mesh></geometry></visual>
      <collision name="{name}_collision">
        <pose>0 0 0 {pi/2} 0 0</pose>
        <geometry><cylinder><radius>{R}</radius><length>{WIDTH}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>0.005</mu2><fdir1>1 0 0</fdir1>
          <slip1>1e-05</slip1><slip2>1e-05</slip2></ode></friction></surface>
      </collision>
      <!-- Ground contact is normal here. Keep diagnostic wheel contacts out of
           the chassis bumper topic and the robot's navigation inputs. -->
      <sensor name="{name}_contacts" type="contact">
        <always_on>true</always_on><update_rate>10</update_rate>
        <contact><collision>{name}_collision</collision></contact>
        <plugin name="{name}_contacts" filename="libgazebo_ros_bumper.so">
          <ros>{ns}<remapping>bumper_states:=wheel_contacts/{name}</remapping></ros>
          <frame_name>{name}_link</frame_name>
        </plugin>
      </sensor>
    </link>
    <joint name="{name}_joint" type="revolute"><parent>base_link</parent><child>{name}_link</child>
      <axis><xyz>0 1 0</xyz></axis>
    </joint>"""


def pose(urdf, joint):
    origin = urdf.find(f"joint[@name='{joint}']/origin")
    return origin.get('xyz')+' '+origin.get('rpy')


def noise(params):
    # Map the vendor's legacy IMU fields to the Gazebo Classic per-axis schema.
    fields = ''.join(f'<{v.tag}>{v.text}</{v.tag}>' for v in params)
    return ''.join(f'<{a}><noise type="gaussian">{fields}</noise></{a}>' for a in 'xyz')


def model(name='tb1', assets='/media/drive', pose='0 0 0 0 0 0', dynamic_ns=False, use_ekf=False):
    vendor = ET.parse(HERE/'vendor.urdf')
    return build(vendor, name, assets, pose, dynamic_ns, use_ekf)


def build(vendor, name, assets, initial, dynamic_ns, use_ekf):
    ns = '' if dynamic_ns else f'<namespace>/{name}</namespace>'
    meshes = assets + '/meshes'
    lib = assets + '/build'
    inertial = vendor.find("link[@name='base_link']/inertial")
    imu = ET.parse(URDF/'rosorin.gazebo.xacro').find(".//plugin[@name='imu_plugin']/imu/noise")
    cad = ET.parse(URDF/'rosorin_old.xacro')
    wheels = [cad.find(f"link[@name='{key}_wheel_link']/inertial")
              for key in ('left_front','left_back','right_front','right_back')]
    body_mass = MASS - sum(float(w.find('mass').get('value')) for w in wheels)
    # Use the CAD centre and normalized inertia including its cross terms as
    # an estimate, scaled to the specified vehicle mass minus separate wheels.
    factor = body_mass/float(inertial.find('mass').get('value'))
    tensor = ''.join(f'<{k}>{float(v)*factor}</{k}>' for k,v in inertial.find('inertia').items())
    boxes = ''.join(f'<collision name="{key}"><pose>{xyz(val[:3])} 0 0 0</pose>'
                    f'<geometry><box><size>{xyz(val[3:])}</size></box></geometry></collision>'
                    for key,val in PARTS.items())
    contacts = ''.join(f'<collision>{key}</collision>' for key in (*PARTS, 'lidar_shell'))
    imu_topic = 'imu/data_raw' if use_ekf else 'imu'
    return f"""
  <model name="{name}">
    <pose>{initial}</pose>
    <link name="base_link">
      <pose>{xyz(BASE)} 0 0 0</pose>
      <inertial><pose>{inertial.find('origin').get('xyz')} 0 0 0</pose>
        <mass>{body_mass}</mass><inertia>{tensor}</inertia></inertial>
      <visual name="base_visual"><geometry><mesh><uri>file://{meshes}/chassis.stl</uri></mesh></geometry></visual>
      {boxes}
      <collision name="lidar_shell"><pose>0.011476 0.00007415 0.12605 0 0 0</pose>
        <geometry><cylinder><radius>0.01885</radius><length>0.03301</length></cylinder></geometry>
      </collision>
      <sensor name="baseline_contacts" type="contact">
        <always_on>true</always_on><update_rate>10</update_rate>
        <contact>{contacts}</contact>
        <plugin name="baseline_contacts" filename="libgazebo_ros_bumper.so">
          <ros>{ns}<remapping>bumper_states:=contacts</remapping></ros><frame_name>base_link</frame_name>
        </plugin>
      </sensor>
      <sensor name="imu" type="imu">
        <pose>{pose(vendor,'imu_joint')}</pose><always_on>true</always_on><update_rate>50</update_rate>
        <imu><angular_velocity>{noise(imu.find('rate'))}</angular_velocity>
          <linear_acceleration>{noise(imu.find('accel'))}</linear_acceleration></imu>
        <plugin name="rosorin_imu" filename="libgazebo_ros_imu_sensor.so">
          <ros>{ns}<remapping>~/out:={imu_topic}</remapping></ros><frame_name>imu_link</frame_name>
        </plugin>
      </sensor>
      <sensor name="ms200" type="ray">
        <pose>{pose(vendor,'lidar')}</pose><always_on>false</always_on><update_rate>100</update_rate>
        <ray><scan><horizontal><samples>{POINTS}</samples><resolution>1</resolution>
          <min_angle>0</min_angle><max_angle>{2*pi-2*pi/POINTS}</max_angle>
        </horizontal></scan><range><min>{RANGE_MIN}</min><max>{RANGE_MAX}</max><resolution>0.001</resolution></range></ray>
        <plugin name="rosorin_ms200" filename="{lib}/librosorin_ms200.so"><ros>{ns}</ros></plugin>
      </sensor>
    </link>
    {''.join(wheel(w, meshes, ns, part) for w,part in zip(WHEELS, wheels))}
    <plugin name="rosorin_drive" filename="{lib}/librosorin_drive.so">
      <ros>{ns}</ros><radius>{R}</radius><arm>{ARM}</arm>
      <command_topic>cmd_vel</command_topic>
      <odometry_topic>{'odom_raw' if use_ekf else 'odom'}</odometry_topic>
      <publish_odom_tf>{str(not use_ekf).lower()}</publish_odom_tf>
    </plugin>
    <plugin name="rosorin_joints" filename="libgazebo_ros_joint_state_publisher.so">
      <ros>{ns}<remapping>~/out:=joint_states</remapping></ros><update_rate>50</update_rate>
      {''.join('<joint_name>'+n+'_joint</joint_name>' for n in WHEELS)}
    </plugin>
  </model>"""
