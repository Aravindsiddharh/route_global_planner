#ifndef MY_GLOBAL_PLANNER__MY_GLOBAL_PLANNER_HPP_
#define MY_GLOBAL_PLANNER__MY_GLOBAL_PLANNER_HPP_

#pragma once

#include <memory>
#include <string>
#include <vector>
#include <tuple>

#include "nav2_core/global_planner.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace my_global_planner
{

// Simple struct to store graph nodes
struct GraphNode
{
  std::string id;
  double x;
  double y;
};

class MyGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  MyGlobalPlanner();
  ~MyGlobalPlanner() override;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

protected:
  // Node and plugin context
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  // Example pub/sub interfaces
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr route_graph_sub_;

  // Clock
  rclcpp::Clock::SharedPtr clock_;

  // Keep last generated path
  nav_msgs::msg::Path last_path_;

  // Route graph data
  std::vector<GraphNode> nodes_;


  // Route graph data
  std::unordered_map<std::string, std::pair<double,double>> nodes_;  // node_id -> (x,y)
  std::vector<std::pair<std::string,std::string>> edges_;             // (start_id, end_id)

  
  // --- Extra helper methods ---
  void routeGraphCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
  std::tuple<int, double, double> getClosestNode(double x, double y);
  std::tuple<double, double, double> projectPointToEdge(
    double px, double py,
    double x1, double y1,
    double x2, double y2);
  nav_msgs::msg::Path tryPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal);
};

}  // namespace my_global_planner

#endif  // MY_GLOBAL_PLANNER__MY_GLOBAL_PLANNER_HPP_


