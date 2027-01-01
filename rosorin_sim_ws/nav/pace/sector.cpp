// MS200 runs its ray cast at the end of each tenth 1 ms physics step.
// Schedule wall time for that known workload, never alter simulation time.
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
class SectorPace : public WorldPlugin
{
  using Clock = std::chrono::steady_clock;
  using Ns = std::chrono::nanoseconds;
  static constexpr int64_t ms = 1'000'000;
  Clock::time_point base, previous, block;
  int64_t last_sim = -1, origin = 0;
  int64_t max_work = 0, max_gap = 0, max_late = 0;
  int over = 0, resets = 0, steps = 0;
  bool fleet = false;
  bool bounded_lag = false;
  std::ofstream trace, raw;
  event::ConnectionPtr connection;

  void Load(physics::WorldPtr, sdf::ElementPtr sdf) override
  {
    if (sdf->Get<int>("step_hz") != 1000) {
      throw std::runtime_error("Sector pacing is only defined for 1x");
    }
    fleet = sdf->Get<bool>("fleet",false).first;
    bounded_lag = sdf->Get<bool>("bounded_lag",false).first;
    trace.exceptions(std::ios::failbit | std::ios::badbit);
    raw.exceptions(std::ios::failbit | std::ios::badbit);
    trace.open(sdf->Get<std::string>("trace"));
    raw.open(sdf->Get<std::string>("steps"));
    trace << "sim_ns,steady_ns,steps,rtf,work_overruns,max_work_ns,max_gap_ns,"
             "max_wake_late_ns,phase_resets\n";
    raw << "sim_ns,steady_ns,slot_ns,work_ns,gap_ns,late_ns,reset\n";
    connection = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo & info) { tick(info.simTime); });
  }

  // Budget from the start of the run, in ns. The 10 ms simulation clock
  // boundaries stay on 10 ms real-time boundaries absent a missed slot.
  int64_t schedule(int64_t g) const
  {
    const auto phase = g % (10*ms);
    // Three 45-ray sensors per tick. Reserve time for the common 10 ms
    // boundary (1.2 ms), ray work (2 ms) and the eight other steps (850 us).
    if (fleet && phase!=0) {
      return g-phase+2*ms+(phase-ms)*17/20;
    }
    return phase == 0 ? g : g - phase + 3*ms + (phase-ms)*7/9;
  }

  void tick(const common::Time & sim)
  {
    const int64_t g = int64_t(sim.sec)*1'000'000'000 + sim.nsec;
    const auto ready = Clock::now();
    if (last_sim == -1) {
      base = previous = block = ready;
      origin = schedule(g);
      last_sim = g;
      return;
    }
    if (g-last_sim != ms) {
      throw std::runtime_error("Sector pacing requires consecutive 1 ms physics steps");
    }
    const int64_t slot = schedule(g)-schedule(last_sim);
    last_sim = g;
    const auto deadline = base + Ns(schedule(g)-origin);
    const auto work = std::chrono::duration_cast<Ns>(ready-previous).count();
    if (ready < deadline) {
      std::this_thread::sleep_until(deadline);
    }
    const auto now = Clock::now();
    const auto stamp = std::chrono::duration_cast<Ns>(now.time_since_epoch()).count();
    const auto late = std::chrono::duration_cast<Ns>(now-deadline).count();
    const auto gap = std::chrono::duration_cast<Ns>(now-previous).count();
    previous = now;
    // Allow a busy sector to borrow up to 3 ms from the following slots.
    // The /clock period is 10 ms. Never erase a whole clock interval,
    // skip a physics step or carry a long host pause into the next block.
    const bool reset = late >= (bounded_lag ? 3*ms : schedule(g+ms)-schedule(g));
    if (reset) {
      base = now;
      origin = schedule(g);
    }
    raw << g << ',' << stamp << ',' << slot << ',' << work << ',' << gap
        << ',' << late << ',' << reset << '\n';
    max_work = std::max(max_work, work);
    max_late = std::max(max_late, late);
    max_gap = std::max(max_gap, gap);
    over += work > slot;
    resets += reset;
    ++steps;
    if (g%(10*ms) == 0) {
      const auto duration = std::chrono::duration_cast<Ns>(now-block).count();
      trace << g << ',' << stamp << ',' << steps << ',' << 1e6*steps/duration << ','
            << over << ',' << max_work << ',' << max_gap << ',' << max_late << ',' << resets << '\n';
      trace.flush();
      block = now;
      steps = over = resets = 0;
      max_work = max_gap = max_late = 0;
    }
  }
};
GZ_REGISTER_WORLD_PLUGIN(SectorPace)
}
