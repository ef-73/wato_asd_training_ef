#pragma once

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

class ControlNode : public rclcpp::Node
{
public:
  ControlNode();

private:
  // Callbacks
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void timerCallback();

  // Helpers
  double distance2D(double x1, double y1, double x2, double y2) const;
  double computeYaw(const geometry_msgs::msg::Quaternion &q) const;
  bool   findLookaheadPoint(geometry_msgs::msg::PoseStamped &out_point);
  bool   worldToGrid(const nav_msgs::msg::OccupancyGrid &map,
                     double wx, double wy,
                     int &gx, int &gy) const;
  bool   isSafeAhead();

  // Subscriptions / publications
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr          path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr       cmd_pub_;
  rclcpp::TimerBase::SharedPtr                                  timer_;

  // State
  nav_msgs::msg::Path     current_path_;
  nav_msgs::msg::Odometry current_odom_;
  nav_msgs::msg::OccupancyGrid global_map_;

  bool has_path_;
  bool has_odom_;
  bool has_map_;

  // Pure pursuit params
  double lookahead_distance_;
  double goal_tolerance_;
  double linear_speed_;
  double max_angular_speed_;

  // Map safety params
  double safety_radius_m_;  // how far ahead to check (m)
  int    lethal_cost_;      // cost value treated as collision
};

int main(int argc, char **argv);
