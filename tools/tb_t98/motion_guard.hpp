#pragma once
#include <cstdint>

namespace base01_plugins
{
// Only the final stop/fault channel latches. Ordinary Twist(0) remains usable
// during preflight and between actions. The caller holds the drive mutex.
struct MotionGuard
{
  static constexpr int64_t timeout_ns = 200000000;
  bool stopped{false};
  int64_t received_ns{0};
  double x{0.0}, yaw{0.0};

  void stop(bool requested)
  {
    stopped |= requested;
  }

  bool receive(int64_t now_ns, double linear, double angular)
  {
    if (stopped && (linear != 0.0 || angular != 0.0)) {
      return false;
    }
    received_ns = now_ns;
    x = linear;
    yaw = angular;
    return true;
  }

  void consume(int64_t now_ns)
  {
    if (stopped || now_ns < received_ns || now_ns - received_ns > timeout_ns) {
      x = yaw = 0.0;
    }
  }
};

inline double encoderSpeed(double sl, double sr, double dt)
{
  return dt > 0.0 ? (sl + sr) / (2 * dt) : 0.0;
}
}  // namespace base01_plugins
