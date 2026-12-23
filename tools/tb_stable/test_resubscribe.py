"""Recreate one secured OccupancyGrid subscription while its writer stays alive."""
import os
from pathlib import Path
import subprocess
import time
import unittest
from unittest.mock import patch

from tools.tb_t98 import test_gateway
from . import native


# Humble's rclcpp exposes the reader-side matched count. With rmw_fastrtps_cpp
# this comes from SubListener::on_subscription_matched, not a graph lookup.
READER = r"""
#include <chrono>
#include <iostream>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv) {
  using Grid = nav_msgs::msg::OccupancyGrid;
  using namespace std::chrono;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mask_reader");
  int last = 0;
  for (int generation = 1; generation <= 2; ++generation) {
    if (generation == 2 && std::cin.get() != 'R') return 1;
    int fresh = 0;
    auto sub = node->create_subscription<Grid>("/tb1/peer_keepout_mask",
        rclcpp::QoS(1).reliable().transient_local(), [&](const Grid &grid) {
          if (grid.header.stamp.sec > last && grid.data.size() == 4) {
            last = grid.header.stamp.sec;
            ++fresh;
          }
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto deadline = steady_clock::now() + seconds(5);
    while (fresh < 3 || sub->get_publisher_count() != 1) {
      if (steady_clock::now() >= deadline) return 2;
      executor.spin_once(milliseconds(100));
    }
    std::cout << "reader " << generation << " matched " << sub->get_publisher_count()
              << " received " << fresh << " last sequence " << last << std::endl;
    executor.remove_node(node);
  }
  node.reset();
  rclcpp::shutdown();
}
"""


class Resubscribe(unittest.TestCase):
    def test_recreated_reader(self):
        run = subprocess.run

        def mounted(cmd,**kwargs):
            pos = cmd.index('--chdir')
            cmd[pos:pos] = ['--ro-bind',native.ROOT/native.DDS,native.MOUNTS[native.DDS]]
            return run(cmd,**kwargs)

        with patch.object(subprocess,'run',mounted):
            test_gateway.GatewayTests.isolated('from tools.tb_stable.test_resubscribe import Resubscribe; '
                                               'Resubscribe().exercise()')

    def exercise(self):
        import rclpy
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from tools.tb_t98 import secure_dds

        Path('/tmp/reader.cpp').write_text(READER)
        Path('/tmp/CMakeLists.txt').write_text("""
cmake_minimum_required(VERSION 3.16)
project(mask_reader)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
add_executable(reader reader.cpp)
ament_target_dependencies(reader rclcpp nav_msgs)
""")
        subprocess.run(['cmake','-S','/tmp','-B','/tmp/build'],check=True)
        subprocess.run(['cmake','--build','/tmp/build'],check=True)
        secure_dds.create(secure_dds.ROOT)
        os.environ.update(secure_dds.security_env(secure_dds.ROOT,93))
        rclpy.init()
        node = rclpy.create_node('mask_writer')
        pub = node.create_publisher(OccupancyGrid,'/tb1/peer_keepout_mask',
                                    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        grid = OccupancyGrid()
        grid.header.frame_id = 'odom'
        grid.info.width = grid.info.height = 2
        grid.info.resolution = .05
        grid.data = [0,0,0,100]
        native.mapping(Path('/proc/self/maps').read_text().splitlines(),native.DDS)
        counts = [pub.get_subscription_count()]
        reader = subprocess.Popen(['/tmp/build/reader'],stdin=subprocess.PIPE)
        try:
            deadline = time.monotonic()+13
            while reader.poll() is None:
                self.assertLess(time.monotonic(),deadline)
                count = pub.get_subscription_count()
                if counts[-1]!=count:
                    counts.append(count)
                    if counts==[0,1]:
                        native.mapping(Path(f'/proc/{reader.pid}/maps').read_text().splitlines(),native.DDS)
                    if counts==[0,1,0]:
                        reader.stdin.write(b'R')
                        reader.stdin.flush()
                grid.header.stamp.sec += 1
                pub.publish(grid)
                time.sleep(.1)
            self.assertEqual(reader.returncode,0)
            self.assertEqual(counts[:4],[0,1,0,1])
            print('writer matched counts',counts)
        finally:
            reader.stdin.close()
            reader.wait(timeout=6)
            node.destroy_node()
            rclpy.shutdown()
