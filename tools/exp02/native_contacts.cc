// Gazebo Classic transport collector. Uses the same Contacts protobuf JSON
// encoding as the EXP-02 calibration. The native transport stays read-only.
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include <gazebo/gazebo_client.hh>
#include <gazebo/msgs/contacts.pb.h>
#include <gazebo/transport/transport.hh>
#include <google/protobuf/util/json_util.h>

namespace {
constexpr int64_t kSecondNs = 1000000000;
volatile std::sig_atomic_t stopSignal = 0;

void Stop(int signal) { stopSignal = signal; }

int64_t MonotonicNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool GroundPlane(const std::string &name) {
  // Exact scoped names for the historical and generated support planes.
  // `my_floor` is the wall model and must remain in the collision evidence.
  return name == "ground_plane::ground::ground" || name == "ground_plane::link::ground";
}

class Recorder {
 public:
  explicit Recorder(const char *path)
      : output_(path, std::ios::app), stamps_(std::string(path) + ".stamps", std::ios::app) {}

  void Receive(const boost::shared_ptr<const gazebo::msgs::Contacts> &message) {
    const auto received = MonotonicNs();
    const auto &time = message->time();
    const int64_t sim = int64_t{time.sec()} * kSecondNs + time.nsec();
    std::lock_guard<std::mutex> lock(mutex_);

    if (++packets_ == 1) {
      firstSim_ = sim;
      lastCoverageSim_ = sim;
    } else if (sim > lastSim_) {
      maxSimGap_ = std::max(maxSimGap_, sim - lastSim_);
    } else {
      ++nonincreasing_;
    }
    lastSim_ = sim;

    // Keep all source stamps, including packets omitted from the contact JSONL.
    // The stream buffers these small writes until close, without a per-tick flush.
    if (stamps_ << sim << '\n') ++stampLines_;

    gazebo::msgs::Contacts kept;
    for (const auto &contact : message->contact()) {
      if (GroundPlane(contact.collision1()) || GroundPlane(contact.collision2())) {
        ++floorPairs_;
      } else {
        *kept.add_contact() = contact;
      }
    }

    if (message->contact_size() == 0) {
      ++emptyPackets_;
    } else if (kept.contact_size() == 0) {
      ++floorOnlyPackets_;
    } else {
      ++retainedPackets_;
      retainedPairs_ += kept.contact_size();
      *kept.mutable_time() = time;
      std::string payload;
      if (google::protobuf::util::MessageToJsonString(kept, &payload).ok()) {
        output_ << "{\"kind\":\"native_contacts\",\"stream\":\"gazebo_physics_contacts\""
                << ",\"arrival_monotonic_ns\":" << received << ",\"source_sim_ns\":" << sim
                << ",\"packet_seq\":" << packets_ << ",\"gazebo\":" << payload << "}\n";
      } else {
        ++serializationErrors_;
      }
    }

    if (packets_ == 1) {
      Coverage("native_ready", received);
    } else if (sim - lastCoverageSim_ >= kSecondNs || sim < lastCoverageSim_) {
      Coverage("native_coverage", received);
      lastCoverageSim_ = sim;
    }
    // Flush collision witnesses immediately. Floor-only streams flush once
    // per simulated second via their coverage record.
    if (kept.contact_size() != 0) output_.flush();
  }

  uint64_t Packets() {
    std::lock_guard<std::mutex> lock(mutex_);
    return packets_;
  }

  bool Good() {
    std::lock_guard<std::mutex> lock(mutex_);
    return output_.good() && stamps_.good();
  }

  void Finish(const char *reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    stamps_.flush();
    Coverage("native_end", MonotonicNs(), reason);
  }

 private:
  void Coverage(const char *kind, int64_t received, const char *reason = nullptr) {
    output_ << "{\"kind\":\"" << kind << "\",\"arrival_monotonic_ns\":" << received
            << ",\"packets\":" << packets_ << ",\"empty_packets\":" << emptyPackets_
            << ",\"floor_only_packets\":" << floorOnlyPackets_ << ",\"retained_packets\":" << retainedPackets_
            << ",\"floor_pairs\":" << floorPairs_ << ",\"retained_pairs\":" << retainedPairs_
            << ",\"first_sim_ns\":" << (packets_ ? std::to_string(firstSim_) : "null")
            << ",\"last_sim_ns\":" << (packets_ ? std::to_string(lastSim_) : "null")
            << ",\"max_sim_gap_ns\":" << maxSimGap_
            << ",\"nonincreasing_sim_packets\":" << nonincreasing_
            << ",\"serialization_errors\":" << serializationErrors_;
    if (reason) {
      output_ << ",\"reason\":\"" << reason << '"'
              << ",\"stamp_trace_lines\":" << stampLines_
              << ",\"stamp_trace_complete\":" << (stamps_.good() && stampLines_ == packets_ ? "true" : "false");
    }
    output_ << '}' << std::endl;
  }

  std::ofstream output_;
  std::ofstream stamps_;
  std::mutex mutex_;
  uint64_t packets_ = 0;
  uint64_t stampLines_ = 0;
  uint64_t emptyPackets_ = 0;
  uint64_t floorOnlyPackets_ = 0;
  uint64_t retainedPackets_ = 0;
  uint64_t floorPairs_ = 0;
  uint64_t retainedPairs_ = 0;
  uint64_t nonincreasing_ = 0;
  uint64_t serializationErrors_ = 0;
  int64_t firstSim_ = 0;
  int64_t lastSim_ = 0;
  int64_t lastCoverageSim_ = 0;
  int64_t maxSimGap_ = 0;
};
}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  const auto deadline = std::stoll(argv[3]);
  Recorder recorder(argv[2]);
  if (!recorder.Good()) return 1;
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
  char *clientArgs[] = {argv[0], nullptr};
  if (!gazebo::client::setup(1, clientArgs)) {
    recorder.Finish("transport_setup_failed");
    return 1;
  }
  gazebo::transport::NodePtr node(new gazebo::transport::Node());
  node->Init(argv[1]);
  auto subscription = node->Subscribe("~/physics/contacts", &Recorder::Receive, &recorder);
  while (!stopSignal && recorder.Good() && (recorder.Packets() || MonotonicNs() < deadline)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  subscription.reset();
  node.reset();
  const char *reason = !recorder.Good() ? "write_error" :
      stopSignal == SIGINT ? "SIGINT" : stopSignal == SIGTERM ? "SIGTERM" : "packet_timeout";
  recorder.Finish(reason);
  gazebo::client::shutdown();
  if (!recorder.Good()) {
    std::cerr << "Cannot write the EXP-02 native contact log or stamp trace\n";
    return 1;
  }
  return stopSignal || recorder.Packets() ? 0 : 1;
}
