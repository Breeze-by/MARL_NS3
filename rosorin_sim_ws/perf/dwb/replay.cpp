#include <dwb_core/dwb_local_planner.hpp>
#include <fstream>
#include <cmath>
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  {
    auto node=std::make_shared<nav2_util::LifecycleNode>("controller_server");
    auto grid=std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
    grid->configure();
    auto c=grid->getCostmap();
    dwb_core::DWBLocalPlanner dwb;
    dwb.configure(node,"FollowPath",grid->getTfBuffer(),grid);
    dwb.activate();
    std::ifstream in(argv[1]);
    int t,w,h,n;
    double x,y,res;
    while(in>>t>>w>>h>>res>>x>>y){
      c->resizeMap(w,h,res,x,y);
      for (int i=0;i<w*h;i++){int z;in>>z;c->getCharMap()[i]=z;}
      nav_2d_msgs::msg::Pose2DStamped p;
      p.header.frame_id="odom";
      nav_2d_msgs::msg::Twist2D v;
      in>>p.pose.x>>p.pose.y>>p.pose.theta>>v.x>>v.theta>>n;
      nav_msgs::msg::Path path;
      path.header=p.header;
      path.poses.resize(n);
      for(auto &a:path.poses){
        a.header=p.header;
        double yaw;
        in>>a.pose.position.x>>a.pose.position.y>>yaw;
        a.pose.orientation.z=sin(yaw/2);
        a.pose.orientation.w=cos(yaw/2);
      }
      dwb.setPlan(path);
      auto r=std::make_shared<dwb_msgs::msg::LocalPlanEvaluation>();
      auto best=dwb.computeVelocityCommands(p,v,r);
      std::cout<<t<<" vx="<<best.velocity.x<<" yaw="<<best.velocity.theta;
      for(auto &s:r->twists.at(r->best_index).scores) std::cout<<" "<<s.name<<"="<<s.raw_score*s.scale;
      std::cout<<std::endl;
    }
    dwb.deactivate();
    dwb.cleanup();
    grid->cleanup();
  }
  rclcpp::shutdown();
}
