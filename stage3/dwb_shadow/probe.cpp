// Isolated snapshot evaluator. No cmd_vel publisher or actuator connection.
#include <nav2_core/exceptions.hpp>
#include <dwb_core/dwb_local_planner.hpp>
#include <iostream>
#include <chrono>
#include <cmath>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dwb_probe");
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("probe_map");
  map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  map->configure();
  map->getLayeredCostmap()->resizeMap(80,80,0.1,-4.,-4.);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  dwb_core::DWBLocalPlanner planner;
  planner.configure(node, "FollowPath", tf, map);
  planner.activate();
  std::string id;
  while (std::cin >> id) {
    int w,h,n;
    double step, ox, oy;
    geometry_msgs::msg::PoseStamped robot;
    robot.header.frame_id = map->getGlobalFrameID();
    robot.pose.orientation.w = 1.;
    if (!(std::cin >> w >> h >> step >> ox >> oy >> robot.pose.position.x
          >> robot.pose.position.y >> n) || w!=80 || h!=80 || step!=0.1 ||
        !(step>0) || n<2 || n>10000) return 2;
    geometry_msgs::msg::Twist velocity;
    if (id.rfind("live_",0)==0) {
      double yaw;
      if (!(std::cin >> yaw >> velocity.linear.x >> velocity.linear.y)
          || !std::isfinite(yaw) || !std::isfinite(velocity.linear.x)
          || !std::isfinite(velocity.linear.y)) return 2;
      robot.pose.orientation.w = std::cos(yaw/2.);
      robot.pose.orientation.z = std::sin(yaw/2.);
    }
    nav_msgs::msg::Path path;
    path.header = robot.header;
    path.poses.resize(n,robot);
    for (auto &p : path.poses)
      if (!(std::cin >> p.pose.position.x >> p.pose.position.y)) return 2;
    if (ox!=-4. || oy!=-4.) return 2;
    auto cells = map->getCostmap()->getCharMap();
    for (int i=0; i<w*h; ++i) {
      int c;
      if (!(std::cin >> c) || c<0 || c>255) return 2;
      cells[i] = c;
    }
    planner.setPlan(path);
    auto start = std::chrono::steady_clock::now();
    try {
      auto v = planner.computeVelocityCommands(robot,velocity,nullptr).twist;
      double ms = std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-start).count();
      std::cout << "RESULT " << id << " OK " << v.linear.x << " " << v.linear.y
                << " " << v.angular.z << " " << ms << std::endl;
    } catch (const nav2_core::PlannerException &e) {
      std::cout << "RESULT " << id << " REJECT " << e.what() << std::endl;
    }
  }
  planner.deactivate();
  planner.cleanup();
  map->cleanup();
  rclcpp::shutdown();
}
