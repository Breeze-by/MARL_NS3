// Gazebo Classic model of the MS200 scan stream, not a serial-device driver.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/PhysicsIface.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>
#include <limits>
#include <random>

namespace gazebo {
class MS200 : public SensorPlugin {
  using Scan = sensor_msgs::msg::LaserScan;
  sensors::RaySensorPtr sensor;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<Scan>::SharedPtr scan, raw;
  Scan frame;
  std::vector<double> ranges;
  std::normal_distribution<double> gaussian;
  std::mt19937 rng;
  unsigned sector = 0;
  static constexpr unsigned sectors = 10;
  common::Time first;
  event::ConnectionPtr update;

  void Load(sensors::SensorPtr parent, sdf::ElementPtr sdf) override {
    sensor = std::dynamic_pointer_cast<sensors::RaySensor>(parent);
    node = gazebo_ros::Node::Get(sdf);
    // Repeatable independent streams for the three robots.
    const auto id = node->get_namespace();
    std::string ns(id);
    std::seed_seq seed(ns.begin(),ns.end());
    rng.seed(seed);
    scan = node->create_publisher<Scan>("scan", 10);
    raw = node->create_publisher<Scan>("scan_raw", 10);
    frame.header.frame_id = "lidar_frame";
    frame.angle_min = sensor->AngleMin().Radian();
    frame.angle_max = sensor->AngleMax().Radian();
    frame.ranges.resize(sensor->RangeCount());
    frame.angle_increment = (frame.angle_max-frame.angle_min)/(frame.ranges.size()-1);
    frame.range_min = sensor->RangeMin();
    frame.range_max = sensor->RangeMax();
    frame.scan_time = sectors / sensor->UpdateRate();
    frame.time_increment = frame.scan_time / frame.ranges.size();
    // The asynchronous sensor thread can miss a 10 ms boundary during a
    // burst of stepped physics. Drive real ray casts from the physics clock
    // instead. No carry-forward or repeated measurements to fill a gap.
    sensor->SetActive(false);
    const auto world = physics::get_world(sensor->WorldName());
    const auto interval = std::llround(1e9/sensor->UpdateRate());
    update = event::Events::ConnectWorldUpdateEnd([this,world,interval] {
      const auto now = world->SimTime();
      if (now.nsec % interval != 0) return;
      sensor->Update(true);
      sample();
    });
  }

  void sample() {
    // Sample successive angular sectors over a revolution. Adjacent 45 beams
    // share one physics snapshot. Re-start after a missed sensor update.
    const auto now=sensor->LastMeasurementTime();
    if (sector && std::abs((now-first).Double()-sector/sensor->UpdateRate())>0.005)
      sector=0;
    if (!sector) first=now;
    sensor->Ranges(ranges);
    // MS200 turns clockwise from forward. Keep ROS bins counterclockwise,
    // as in the vendor scan consumer. time_increment is nominal, not deskew.
    for (size_t j=sector*ranges.size()/sectors; j<(sector+1)*ranges.size()/sectors; ++j) {
      const auto i=(ranges.size()-j)%ranges.size();
      const double d=ranges[i];
      if (!std::isfinite(d) || d<=frame.range_min || d>=frame.range_max) {
        frame.ranges[i]=std::numeric_limits<float>::infinity();
      } else {
        // Typical precision bands on the MS200 data sheet. No calibrated bias
        // or surface reflectivity is implied. Quantize in millimetres.
        const double measured=std::round(1000*d+gaussian(rng)*(d<2 ? 4 : 15))/1000;
        frame.ranges[i]=measured>=frame.range_min && measured<=frame.range_max ?
            measured : std::numeric_limits<float>::infinity();
      }
    }
    if (++sector!=sectors) return;
    sector=0;
    frame.header.stamp.sec=first.sec;
    frame.header.stamp.nanosec=first.nsec;
    // The vendor scan filter is disabled. Expose the same ROS-oriented scan
    // locally as scan_raw and via the project's scan topic.
    if (raw->get_subscription_count()) raw->publish(frame);
    scan->publish(frame);
  }
};
GZ_REGISTER_SENSOR_PLUGIN(MS200)
}
