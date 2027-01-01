"""Aligned Aurora 930 RGB-D, using the module's specified working range and frame rate."""
from math import radians


def sensors(ns, pose):
    # ROSOrin manual p. 82 and Aurora 930 datasheet: both streams 640x400,
    # 74° horizontal FOV, 12 Hz, 15–300 cm. The launcher's 150–4000 mm
    # filter is wider than the rated range. Mode index 2 is device dependent.
    # One Classic depth sensor also produces the registered RGB image.
    return f"""
    <sensor name="aurora930" type="depth">
      <pose>{pose}</pose>
      <always_on>true</always_on><update_rate>12</update_rate>
      <visualize>false</visualize>
      <camera>
        <horizontal_fov>{radians(74)}</horizontal_fov>
        <image><width>640</width><height>400</height><format>R8G8B8</format></image>
        <depth_camera/>
        <clip><near>0.15</near><far>3.0</far></clip>
      </camera>
      <plugin name="rosorin_rgbd" filename="libgazebo_ros_camera.so">
        <ros>{ns}
          <qos>
            <topic name="aurora930/image_raw"><publisher><reliability>reliable</reliability></publisher></topic>
            <topic name="aurora930/depth/image_raw"><publisher><reliability>reliable</reliability></publisher></topic>
          </qos>
          <remapping>aurora930/image_raw:=depth_cam/rgb0/image_raw</remapping>
          <remapping>aurora930/camera_info:=depth_cam/rgb0/camera_info</remapping>
          <remapping>aurora930/depth/image_raw:=depth_cam/depth0/image_raw</remapping>
          <remapping>aurora930/depth/camera_info:=depth_cam/depth0/camera_info</remapping>
          <remapping>aurora930/points:=depth_cam/depth0/points</remapping>
        </ros>
        <camera_name>aurora930</camera_name><frame_name>camera_optical_frame</frame_name>
        <min_depth>0.15</min_depth><max_depth>3.0</max_depth>
      </plugin>
    </sensor>"""
