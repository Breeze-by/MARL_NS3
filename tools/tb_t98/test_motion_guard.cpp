// Compile standalone with c++ -std=c++17. No ROS or Gazebo process required.
#include "motion_guard.hpp"
#include <cassert>
#include <cmath>

using namespace base01_plugins;

int main()
{
  MotionGuard drive;
  // A preflight stop does not inhibit subsequent autonomous motion.
  assert(drive.receive(1, 0, 0));
  assert(drive.receive(1000000000, 0.26, -1.0));
  drive.consume(1200000000);
  assert(drive.x == 0.26 && drive.yaw == -1.0);
  drive.consume(1200000001);
  assert(drive.x == 0 && drive.yaw == 0);
  assert(drive.receive(1300000000, -0.05, 0));
  drive.consume(1301000000);
  assert(drive.x == -0.05);

  // A genuine stop dominates any queued or late nonzero command, including
  // the two twists that followed zero in tbv3val19/x1f1a2.
  drive.stop(true);
  drive.consume(1302000000);
  assert(drive.stopped && drive.x == 0 && drive.yaw == 0);
  assert(drive.receive(1303000000, 0, 0));
  assert(!drive.receive(1304000000, 0.01368421052631579, -1.0));
  drive.stop(false);
  assert(!drive.receive(1305000000, 0, -0.36));
  drive.consume(1306000000);
  assert(drive.stopped && drive.received_ns == 1303000000 && drive.x == 0 && drive.yaw == 0);

  // tbiso20d/b1f1a2 G36.380, measured per-wheel speeds during BackUp.
  const double dt = .001;
  assert(std::abs(encoderSpeed(-.04999859252932129 * dt, -.04992179650286889 * dt, dt)
      + .04996019451609509) < 1e-12);
  assert(encoderSpeed(.02, -.02, 1) == 0);
  assert(encoderSpeed(.1, .2, 1) > 0);
}
