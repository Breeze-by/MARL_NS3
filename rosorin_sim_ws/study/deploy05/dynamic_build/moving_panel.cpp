// Kinematic test panel. The path depends on simulation time alone. The
// read-only scan capture is for offline analysis and never changes the path.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace gazebo {
class MovingPanel : public ModelPlugin {
  using Scan=sensor_msgs::msg::LaserScan;
  gazebo_ros::Node::SharedPtr node;
  std::vector<rclcpp::Subscription<Scan>::SharedPtr> readers;
  std::ofstream trace;
  event::ConnectionPtr event;
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    const auto start=model->WorldPose();
    const auto dx=sdf->Get<double>("dx");
    const auto dy=sdf->Get<double>("dy");
    const auto period=sdf->Get<double>("period_s");
    const auto begin=sdf->Get<double>("begin_s");
    const auto directory=sdf->Get<std::string>("directory");
    trace.exceptions(std::ios::failbit|std::ios::badbit);
    trace.open(directory+"/panel.csv");
    trace << std::setprecision(10) << "sim_ns,x,y\n";
    event=event::Events::ConnectWorldUpdateBegin([this,model,start,dx,dy,period,begin](const common::UpdateInfo &info){
      const auto now=info.simTime;
      const double phase=std::max(0.,now.Double()-begin)/period;
      const double fraction=(1.-std::cos(2*M_PI*phase))*.5;
      auto pose=start;
      pose.Pos().X()+=dx*fraction;
      pose.Pos().Y()+=dy*fraction;
      model->SetWorldPose(pose,true,false);
      if (now.nsec%10000000==0){
        const auto p=model->WorldPose().Pos();
        trace<<int64_t(now.sec)*1000000000+now.nsec<<','<<p.X()<<','<<p.Y()<<'\n';
      }
    });
    node=gazebo_ros::Node::Get(sdf);
    for(int i=1;i<=3;++i){
      const auto id="tb"+std::to_string(i);
      auto file=std::make_shared<std::ofstream>();
      file->exceptions(std::ios::failbit|std::ios::badbit);
      file->open(directory+"/panel-"+id+".csv");
      readers.push_back(node->create_subscription<Scan>("/"+id+"/scan",rclcpp::SensorDataQoS(),
        [file](Scan::ConstSharedPtr msg){
          const auto &t=msg->header.stamp;
          *file<<int64_t(t.sec)*1000000000+t.nanosec;
          for(float d:msg->ranges)*file<<','<<(std::isfinite(d)?int(std::lround(d*1000)):-1);
          *file<<'\n';
        }));
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(MovingPanel)
}
