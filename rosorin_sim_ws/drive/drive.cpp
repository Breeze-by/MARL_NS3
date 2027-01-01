#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/SurfaceParams.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <std_msgs/msg/bool.hpp>
#include "motion_guard.hpp"

namespace gazebo {
class Mecanum : public ModelPlugin {
  using Twist = geometry_msgs::msg::Twist;
  using Odom = nav_msgs::msg::Odometry;
  using TF = tf2_msgs::msg::TFMessage;
  using Diagnostic = std_msgs::msg::Float64MultiArray;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  rclcpp::Publisher<TF>::SharedPtr tf;
  rclcpp::Publisher<Diagnostic>::SharedPtr diag;
  rclcpp::Subscription<Twist>::SharedPtr sub;
  physics::JointPtr wheels[4];
  physics::FrictionPyramidPtr friction[4];
  // Order follows controller/mecanum.py: FL, RL, FR, RR. All axes point +Y.
  const int lateral[4] = {-1,1,1,-1};
  double radius, arm, wheel_accel, x=0, y=0, yaw=0;
  // Vendor odom_raw is published every 20 ms. Schedule this against physics
  // time (including under stepped simulation), not host wall-clock sleep.
  static constexpr int64_t period_ns=20'000'000;
  int64_t last_ns=0, next_ns=0;
  double motor[4]{};
  using Stop = std_msgs::msg::Bool;
  struct Commands {
    std::mutex mutex;
    base01_plugins::MotionGuard motion;
    uint64_t seq=0;
    double y=0;
  };
  std::shared_ptr<Commands> commands=std::make_shared<Commands>();
  rclcpp::Subscription<Stop>::SharedPtr stop;
  event::ConnectionPtr update;

  static int64_t stamp(common::Time now) {
    return int64_t(now.sec)*1'000'000'000+now.nsec;
  }

  void Reset() override {
    x=y=yaw=0;
    last_ns=-1;  // A model-only reset does not rewind the simulation clock.
    std::lock_guard<std::mutex> lock(commands->mutex);
    // Reset motion, never release a latched stop.
    commands->motion.x=commands->motion.yaw=commands->y=0;
    for (auto &speed:motor) speed=0;
    for (auto &wheel:wheels) wheel->SetParam("vel",0,0.0);
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node = gazebo_ros::Node::Get(sdf);
    radius = sdf->Get<double>("radius");
    arm = sdf->Get<double>("arm");
    // Simulation actuator assumptions, not the upstream Nav2 smoother limits.
    wheel_accel=sdf->Get<double>("max_wheel_acceleration",1.0).first;
    const double torque=sdf->Get<double>("max_wheel_torque",0.35).first;
    const auto input=sdf->Get<std::string>("command_topic","cmd_vel").first;
    const auto output=sdf->Get<std::string>("odometry_topic","odom").first;
    last_ns=stamp(model->GetWorld()->SimTime());
    next_ns=last_ns+period_ns;
    int i=0;
    for (std::string name: {"front_left","rear_left","front_right","rear_right"}) {
      wheels[i] = model->GetJoint(name+"_joint");
      wheels[i]->SetParam("fmax",0,torque);
      friction[i] = wheels[i]->GetChild()->GetCollision(name+"_collision")->GetSurface()->FrictionPyramid();
      ++i;
    }
    odom = node->create_publisher<Odom>(output,10);
    if (sdf->Get<bool>("publish_odom_tf",true).first)
      tf = node->create_publisher<TF>("tf",100);
    diag = node->create_publisher<Diagnostic>("drive_diagnostics",10);
    const auto state=commands;
    // Select exactly one input. The controller/cmd_vel entry bypasses only
    // app_cmd_vel_callback's component limits, never the shared motion guard.
    sub = node->create_subscription<Twist>(input,1,
        [state,clock=node->get_clock(),app=input!="controller/cmd_vel"](Twist::ConstSharedPtr msg) {
      double vx=msg->linear.x, vy=msg->linear.y, wz=msg->angular.z;
      if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) vx=vy=wz=0;
      if (app) {
        vx=std::clamp(vx,-0.2,0.2);
        vy=std::clamp(vy,-0.2,0.2);
        wz=std::clamp(wz,-0.5,0.5);
      }
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->motion.stopped && vy!=0) return;
      if (state->motion.receive(clock->now().nanoseconds(),vx,wz)) {
        state->y=vy;
        ++state->seq;
      }
    });
    stop = node->create_subscription<Stop>("motion_stop",rclcpp::QoS(1).reliable(),[state](Stop::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->motion.stop(msg->data);
    });
    update = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &info){
      Step(info.simTime);
    });
  }

  void Step(common::Time now) {
    const int64_t ns=stamp(now);
    if (last_ns<0 || ns<last_ns) {
      last_ns=ns;
      next_ns=ns+period_ns;
      return;
    }
    const double t=now.Double(), dt=(ns-last_ns)*1e-9;
    last_ns=ns;
    if (dt<=0) return;
    Twist cmd;
    double consumed;
    bool stopped;
    uint64_t seq;
    {
      std::lock_guard<std::mutex> lock(commands->mutex);
      auto &g=commands->motion;
      g.consume(ns);
      if (g.stopped || ns<g.received_ns || ns-g.received_ns>g.timeout_ns) commands->y=0;
      cmd.linear.x=g.x;
      cmd.linear.y=commands->y;
      cmd.angular.z=g.yaw;
      stopped=g.stopped;
      seq=commands->seq;
      consumed=g.received_ns*1e-9;
    }
    double v[4], target[4];
    for (int i=0; i<4; ++i) {
      // Counter-rotate fdir1 with the wheel to keep the driven contact
      // direction at +/-45 degrees in chassis coordinates (ODE pyramid).
      const double angle = wheels[i]->Position(0);
      friction[i]->direction1.Set(M_SQRT1_2*cos(angle), M_SQRT1_2*sin(angle), -lateral[i]*M_SQRT1_2);
      v[i]=wheels[i]->GetVelocity(0)*radius;
      // Body origin is the axle rectangle center. Right motors in mecanum.py
      // have inverted installation signs, while all SDF joints rotate about +Y.
      target[i]=cmd.linear.x + lateral[i]*cmd.linear.y + (i<2?-arm:arm)*cmd.angular.z;
      // Ramp the command, not the contact-disturbed encoder reading. Otherwise
      // roller slip feeds back into the next setpoint even after a stop.
      motor[i]+=std::clamp(target[i]-motor[i], -wheel_accel*dt, wheel_accel*dt);
      wheels[i]->SetParam("vel",0,motor[i]/radius);
    }
    // Wheel odometry only; no world position or body velocity enters this estimate.
    const double vx=(v[0]+v[1]+v[2]+v[3])/4;
    const double vy=(-v[0]+v[1]+v[2]-v[3])/4;
    const double wz=(-v[0]-v[1]+v[2]+v[3])/(4*arm);
    const double mid=yaw+0.5*wz*dt;
    x+=(vx*cos(mid)-vy*sin(mid))*dt;
    y+=(vx*sin(mid)+vy*cos(mid))*dt;
    yaw+=wz*dt;
    if (ns<next_ns) return;
    next_ns+=period_ns;
    Odom msg;
    msg.header.stamp.sec=now.sec;
    msg.header.stamp.nanosec=now.nsec;
    msg.header.frame_id="odom";
    msg.child_frame_id="base_footprint";
    auto &pose=msg.pose.pose;
    pose.position.x=x;
    pose.position.y=y;
    pose.orientation.z=sin(yaw/2);
    pose.orientation.w=cos(yaw/2);
    msg.twist.twist.linear.x=vx;
    msg.twist.twist.linear.y=vy;
    msg.twist.twist.angular.z=wz;
    // odom_publisher_node.py assigns the same diagonal to pose and twist.
    // Its 0.94 scale is for integrated commands, not encoder measurements.
    const bool still=vx==0 && vy==0 && wz==0;
    auto &cov=msg.twist.covariance;
    cov[0]=still ? 1e-9 : 1e-3;
    cov[7]=1e-3;
    cov[14]=cov[21]=cov[28]=1e6;
    cov[35]=still ? 1e-9 : 1e3;
    msg.pose.covariance=cov;
    odom->publish(msg);
    if (tf) {
      TF transforms;
      auto &tr=transforms.transforms.emplace_back();
      tr.header=msg.header;
      tr.child_frame_id=msg.child_frame_id;
      tr.transform.translation.x=x;
      tr.transform.translation.y=y;
      tr.transform.rotation=pose.orientation;
      tf->publish(transforms);
    }
    // First 14 fields retain the existing left/right diagnostics as side means.
    Diagnostic d;
    d.data={t,double(seq),consumed,cmd.linear.x,cmd.angular.z,
      (v[0]+v[1])/2,(v[2]+v[3])/2,(target[0]+target[1])/2,(target[2]+target[3])/2,
      (motor[0]+motor[1])/2,(motor[2]+motor[3])/2,
      (wheels[0]->GetParam("vel",0)+wheels[1]->GetParam("vel",0))*radius/2,
      (wheels[2]->GetParam("vel",0)+wheels[3]->GetParam("vel",0))*radius/2,1.0,double(stopped)};
    diag->publish(d);
  }
};
GZ_REGISTER_MODEL_PLUGIN(Mecanum)
}
