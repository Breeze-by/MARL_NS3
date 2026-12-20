// Gazebo Classic 11.10.2. No world update callback or simulation clock input.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo_config.h>
#include <gazebo/msgs/server_control.pb.h>
#include <gazebo/physics/World.hh>
#include <gazebo/transport/Node.hh>
#include <gazebo/transport/Publisher.hh>

#include <cerrno>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/eventfd.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

static_assert(GAZEBO_MAJOR_VERSION == 11 && GAZEBO_MINOR_VERSION == 10 &&
              GAZEBO_PATCH_VERSION == 2, "Review the ServerControl stop path before changing Gazebo");

namespace gazebo {
class WaffleServerStop final : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    session_ = sdf->Get<unsigned int>("session_id");
    if (!session_) throw std::runtime_error("Missing Waffle stop session");
    node_.reset(new transport::Node());
    node_->Init(world->Name());
    control_ = node_->Advertise<msgs::ServerControl>("/gazebo/server/control");

    const auto path = "/tmp/waffle-stop-" + std::to_string(session_) + ".fifo";
    if (mkfifo(path.c_str(), 0600) != 0)
      throw std::runtime_error("Cannot create exclusive Waffle stop FIFO");
    path_ = path;
    // Hold a writer as well, so a launch writer disconnect cannot produce
    // EOF or repeated wakeups. The second descriptor cancels a blocked read.
    fifo_ = open(path_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    cancel_ = eventfd(0, EFD_CLOEXEC);
    if (fifo_ < 0 || cancel_ < 0)
      throw std::runtime_error("Cannot open Waffle stop descriptors");
    worker_ = std::thread(&WaffleServerStop::Wait, this);
    std::cerr << "Waffle server stop ready session=" << session_ << " pid=" << getpid() << std::endl;
  }

  ~WaffleServerStop() override {
    if (worker_.joinable()) {
      while (eventfd_write(cancel_, 1) < 0 && errno == EINTR) {}
      worker_.join();
    }
    if (cancel_ >= 0) close(cancel_);
    if (fifo_ >= 0) close(fifo_);
    if (!path_.empty()) unlink(path_.c_str());
    control_.reset();
    if (node_) node_->Fini();
  }

 private:
  void Wait() {
    pollfd descriptors[] = {{fifo_, POLLIN, 0}, {cancel_, POLLIN, 0}};
    for (;;) {
      if (poll(descriptors, 2, -1) < 0) {
        if (errno == EINTR) continue;
        std::cerr << "Waffle server stop wait failed" << std::endl;
        return;
      }
      if (descriptors[1].revents) return;
      char command;
      if (read(fifo_, &command, 1) == 1 && command == 'S') break;
    }

    // The ROS executor listens for this event. Dispatch in a normal thread
    // before requesting Server::Stop in Gazebo's main control-message loop.
    event::Events::sigInt();
    msgs::ServerControl request;
    request.set_stop(true);
    control_->Publish(request, true);
    std::cerr << "Waffle server stop published session=" << session_ << " pid=" << getpid() << std::endl;
  }

  unsigned int session_ = 0;
  std::string path_;
  int fifo_ = -1;
  int cancel_ = -1;
  std::thread worker_;
  transport::NodePtr node_;
  transport::PublisherPtr control_;
};
GZ_REGISTER_WORLD_PLUGIN(WaffleServerStop)
}  // namespace gazebo
