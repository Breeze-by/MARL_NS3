// Wall pacing only. Gazebo continues to own physics, simulation time and sensors.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/UpdateInfo.hh>

namespace gazebo
{
class ROSOrinPace : public WorldPlugin
{
  using Clock = std::chrono::steady_clock;
  using Ns = std::chrono::nanoseconds;
  Clock::time_point base, previous, block;
  int64_t hz, index = 0, last_sim = -1;
  int64_t max_work = 0, max_gap = 0, max_late = 0;
  int over = 0, resets = 0, steps = 0;
  std::ofstream trace;
  event::ConnectionPtr event;

  void Load(physics::WorldPtr, sdf::ElementPtr sdf) override
  {
    hz = sdf->Get<int>("step_hz");
    trace.exceptions(std::ios::failbit | std::ios::badbit);
    trace.open(sdf->Get<std::string>("trace"));
    trace << "sim_ns,steady_ns,steps,rtf,work_overruns,max_work_ns,max_gap_ns,"
             "max_wake_late_ns,phase_resets\n";
    event = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo & info) { tick(info.simTime); });
  }

  void tick(const common::Time & sim)
  {
    const int64_t g = int64_t(sim.sec)*1'000'000'000 + sim.nsec;
    const auto ready = Clock::now();
    if (last_sim == -1) {
      base = previous = block = ready;
      last_sim = g;
      return;
    }
    // One real update for every 1 ms physics step. Calculate the absolute
    // deadline from the phase origin even for 750 Hz (non-integral period).
    if (g-last_sim != 1'000'000) {
      throw std::runtime_error("ROSOrin pacing requires consecutive 1 ms physics steps");
    }
    last_sim = g;
    const auto deadline = base + Ns(++index * 1'000'000'000 / hz);
    const auto work = std::chrono::duration_cast<Ns>(ready-previous).count();
    max_work = std::max(max_work, work);
    over += work*hz > 1'000'000'000;
    if (ready < deadline) {
      std::this_thread::sleep_until(deadline);
    }
    const auto now = Clock::now();
    const int64_t late = std::chrono::duration_cast<Ns>(now-deadline).count();
    max_late = std::max(max_late, late);
    max_gap = std::max(max_gap, std::chrono::duration_cast<Ns>(now-previous).count());
    previous = now;
    // If the next deadline has already passed, discard that accumulated
    // lag. Never issue a burst of updates to recover a missed interval.
    if (late*hz >= 1'000'000'000) {
      base = now;
      index = 0;
      ++resets;
    }
    ++steps;
    if (g%10'000'000 == 0) {
      const auto duration = std::chrono::duration_cast<Ns>(now-block).count();
      trace << g << ',' << std::chrono::duration_cast<Ns>(now.time_since_epoch()).count()
            << ',' << steps << ',' << 1e6*steps/duration << ',' << over << ',' << max_work
            << ',' << max_gap << ',' << max_late << ',' << resets << '\n';
      trace.flush();
      block = now;
      steps = over = resets = 0;
      max_work = max_gap = max_late = 0;
    }
  }
};
GZ_REGISTER_WORLD_PLUGIN(ROSOrinPace)
}
