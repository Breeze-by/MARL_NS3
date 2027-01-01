// Simulator wiring only. No maps, TF, business topics or world poses cross here.
#include <rclcpp/rclcpp.hpp>
#include <csignal>
#include <iostream>
#include <map>
#include <thread>

volatile std::sig_atomic_t closing=0;
void stop(int){closing=1;}

struct Domain {
  rclcpp::Context::SharedPtr context=std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subs;
  std::map<std::string, uint64_t> counts;
  std::thread worker;
  Domain(int id) {
    rclcpp::InitOptions opt;
    opt.set_domain_id(id);
    context->init(0,nullptr,opt);
    rclcpp::NodeOptions options;
    options.context(context).start_parameter_services(false).enable_rosout(false);
    node=std::make_shared<rclcpp::Node>("sim_cables_"+std::to_string(id),options);
  }
  void link(Domain &dest, std::string name, std::string type, bool best=false) {
    auto qos=rclcpp::QoS(10);
    if (best) qos.best_effort();
    auto pub=dest.node->create_generic_publisher(name,type,rclcpp::QoS(10));
    subs.push_back(node->create_generic_subscription(name,type,qos,
        [this,pub,name](std::shared_ptr<rclcpp::SerializedMessage> m){
           pub->publish(*m);
           ++counts[name];
        }));
  }
  void run() {
    worker=std::thread([this]{
      rclcpp::ExecutorOptions opt;
      opt.context=context;
      rclcpp::executors::SingleThreadedExecutor exec(opt);
      exec.add_node(node);
      while(!closing) exec.spin_once(std::chrono::milliseconds(20));
      exec.remove_node(node);
    });
  }
};
int main(int argc,char **argv){
  std::signal(SIGINT,stop);
  std::signal(SIGTERM,stop);
  int i=std::stoi(argv[1]), base=std::stoi(argv[2]);
  Domain sim(base), local(base+1+i);
  sim.link(local,"/clock","rosgraph_msgs/msg/Clock",true);
  if(i){
    const std::string p="/tb"+std::to_string(i)+"/";
    sim.link(local,p+"contacts","gazebo_msgs/msg/ContactsState",true);
    sim.link(local,p+"imu/data_raw","sensor_msgs/msg/Imu",true);
    sim.link(local,p+"joint_states","sensor_msgs/msg/JointState",true);
    sim.link(local,p+"odom_raw","nav_msgs/msg/Odometry");
    sim.link(local,p+"drive_diagnostics","std_msgs/msg/Float64MultiArray");
    sim.link(local,p+"scan","sensor_msgs/msg/LaserScan");
    local.link(sim,p+"guarded_cmd_vel","geometry_msgs/msg/Twist");
    local.link(sim,p+"motion_stop","std_msgs/msg/Bool");
  }
  sim.run(); local.run();
  sim.worker.join(); local.worker.join();
  std::cout << base << " " << base+1+i << std::endl;
  for(auto d:{&sim,&local}){
    for(auto &x:d->counts) std::cout << x.first << " " << x.second << std::endl;
    d->subs.clear();
  }
  for(auto d:{&sim,&local}){d->node.reset();d->context->shutdown("closed");}
}
