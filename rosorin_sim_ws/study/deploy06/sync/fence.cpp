// Barrier between consecutive /clock publications, never a clock source.
// The only input is the last completed native radio horizon, in simulated ns.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <cerrno>

namespace gazebo {
class RadioFence : public WorldPlugin {
  using Clock = std::chrono::steady_clock;
  static constexpr int64_t tick=10000000;
  int fd=-1;
  int64_t completed=0;
  bool closed=false;
  std::string fault;
  std::ofstream trace;
  event::ConnectionPtr hook;

  static int64_t wall() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now().time_since_epoch()).count();
  }

  void consume() {
    int64_t ack;
    while (!closed) {
      const auto n=read(fd,&ack,sizeof(ack));
      if (n<0 && errno==EINTR) continue;
      if (n<0 && errno==EAGAIN) break;
      if (n!=sizeof(ack) || ack<0 || ack%tick || (ack && ack<=completed)) {
        throw std::runtime_error("Malformed radio completion");
      }
      if (!ack) closed=true;
      else completed=ack;
    }
  }

  void step(const common::UpdateInfo & info) {
    const int64_t g=int64_t(info.simTime.sec)*1000000000 + info.simTime.nsec;
    // A 1 ms world with a 100 Hz ROS clock: allow the radio to work
    // concurrently through phase 9, then fence before the next /clock.
    if (closed || g<tick || g%tick!=9000000) return;
    const int64_t required=g-g%tick;
    consume();
    // Do not block discovery of /clock before the first worker handshake.
    if (!completed && !closed) return;
    const auto initial=completed;
    const auto before=wall();
    const bool waiting=!closed && completed<required;
    while (!closed && completed<required) {
      const int64_t remaining=before+3000000000LL-wall();
      if (remaining<=0) {
        trace<<g<<','<<required<<','<<initial<<','<<completed<<','<<before<<','<<wall()
             <<",timeout"<<std::endl;
        // End the handshake and wake the supervisor on the next clock so
        // its normal stop and radio-drain path can run. This run fails.
        std::ofstream(fault)<<"radio progress timeout at "<<g<<std::endl;
        closed=true;
        return;
      }
      pollfd watch{fd,POLLIN,0};
      if (poll(&watch,1,int((remaining+999999)/1000000))<0 && errno!=EINTR)
        throw std::runtime_error("Cannot poll native radio fence");
      consume();
    }
    const auto after=wall();
    trace<<g<<','<<required<<','<<initial<<','<<completed<<','<<before<<','<<after
         <<','<<(closed?"closed":waiting?"wait":"ready")<<'\n';
    if (closed || required%1000000000==0) trace.flush();
  }

 public:
  void Load(physics::WorldPtr, sdf::ElementPtr sdf) override {
    const auto out=sdf->Get<std::string>("directory");
    fault=out+"/sync-failed.txt";
    fd=open((out+"/sync.pipe").c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);
    if (fd<0) throw std::runtime_error("Cannot open native radio fence");
    trace.exceptions(std::ios::failbit|std::ios::badbit);
    trace.open(out+"/sync-physics.csv");
    trace<<"world_ns,required_ns,initial_ns,completed_ns,before_host_ns,after_host_ns,state"<<std::endl;
    hook=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo & i){ step(i); });
  }
  ~RadioFence() override {
    hook.reset();
    if (fd>=0) close(fd);
  }
};
GZ_REGISTER_WORLD_PLUGIN(RadioFence)
}
