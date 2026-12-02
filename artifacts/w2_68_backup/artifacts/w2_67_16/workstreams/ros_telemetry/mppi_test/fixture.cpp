// Isolated message test: run the installed MPPI plugin with a stationary test
// pose and a free in-memory costmap. The computed twist has no publisher.
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  rclcpp::init(argc, argv);
  if (!rclcpp::ok()) {
    return 1;
  }
  {
    // Keep the plugin library mapped until its lifecycle node and callbacks are gone.
    pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
    const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
    const auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    const auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("c6_mppi_test_costmap");
    costmap->on_configure(rclcpp_lifecycle::State{});
    *costmap->getCostmap() = nav2_costmap_2d::Costmap2D(100, 100, 0.05, -2.5, -2.5, 0);
    const auto controller = loader.createSharedInstance("nav2_mppi_controller::MPPIController");
    controller->configure(node, "FollowPath", buffer, costmap);
    controller->activate();

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = costmap->getGlobalFrameID();
    pose.pose.orientation.w = 1.0;
    nav_msgs::msg::Path plan;
    plan.header.frame_id = pose.header.frame_id;
    for (int i = 0; i < 24; ++i) {
      auto point = pose;
      point.pose.position.x = i * 0.06;
      plan.poses.push_back(point);
    }
    controller->setPlan(plan);
    for (int i = 0; i < 120 && rclcpp::ok(); ++i) {
      pose.header.stamp = node->now();
      (void)controller->computeVelocityCommands(pose, geometry_msgs::msg::Twist{}, nullptr);
      std::this_thread::sleep_for(50ms);
    }
    controller->deactivate();
    controller->cleanup();
    costmap->on_cleanup(rclcpp_lifecycle::State{});
    std::cout << "Completed isolated MPPI computations. Twist was discarded." << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
