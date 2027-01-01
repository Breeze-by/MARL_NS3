#!/usr/bin/python3
"""Pass only simulated accelerometer and gyro readings to the vendor filter."""
import math
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    # Let the current C message conversion finish before shutting down ROS.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    closing=False
    def stop(*_):
        nonlocal closing
        closing=True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    node = rclpy.create_node('rosorin_raw_imu')
    corrected = node.create_publisher(Imu, 'imu_corrected', 10)

    # spawn_entity starts the car 1 cm above the floor. A complementary
    # filter initialized from a free-fall sample gets an arbitrary gravity
    # direction. Qualify only the initial 100 ms, never gate driving data.
    settled = 0

    def publish(msg):
        nonlocal settled
        if settled < 5:
            a = msg.linear_acceleration
            norm = math.hypot(a.x, a.y, a.z)
            if abs(norm - 9.81) > 0.98:
                if settled != -1:
                    node.get_logger().info(f'Waiting for gravity before IMU initialization: {norm:.3f} m/s²')
                settled = -1
                return
            settled = max(settled,0) + 1
            if settled < 5:
                return
            node.get_logger().info(f'Gravity established at {msg.header.stamp}: {norm:.3f} m/s²')
        # A Gazebo IMU can include its absolute attitude. Never use it.
        sample = Imu(header=msg.header, angular_velocity=msg.angular_velocity,
                     linear_acceleration=msg.linear_acceleration)
        sample.orientation_covariance[0] = -1.0
        for i in (0, 4, 8):
            sample.angular_velocity_covariance[i] = 0.01
            sample.linear_acceleration_covariance[i] = 0.004 if i == 8 else 0.0004
        corrected.publish(sample)

    node.create_subscription(Imu, 'imu/data_raw', publish, qos_profile_sensor_data)
    try:
        while not closing:
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
