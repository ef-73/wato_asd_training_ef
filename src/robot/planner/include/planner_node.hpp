#pragma once

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode();

private:
  // Callbacks
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  // Main planning function
  void planAndPublish();

  // Helper conversions
  bool worldToGrid(const nav_msgs::msg::OccupancyGrid & map,
                   double wx, double wy,
                   int & gx, int & gy) const;

  void gridToWorld(const nav_msgs::msg::OccupancyGrid & map,
                   int gx, int gy,
                   double & wx, double & wy) const;

  // Kept for compatibility, but not used anymore
  bool isFreeCell(const nav_msgs::msg::OccupancyGrid & map,
                  int gx, int gy,
                  int8_t obstacle_threshold) const;

  bool findNearestReachableFreeCell(
      const nav_msgs::msg::OccupancyGrid & map,
      int start_x, int start_y,
      double goal_wx, double goal_wy,
      int8_t obstacle_threshold,
      int & out_x, int & out_y) const;

  // Subscriptions / publishers
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  // State
  nav_msgs::msg::OccupancyGrid current_map_;
  geometry_msgs::msg::PointStamped goal_;
  nav_msgs::msg::Odometry odom_;

  bool have_map_  = false;
  bool have_goal_ = false;
  bool have_odom_ = false;
};
