#pragma once

#include <vector>
#include <string>
#include <cmath>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"

class MapMemoryCore
{
public:
  MapMemoryCore(double resolution,
                int width,
                int height,
                const std::string & frame_id,
                double origin_x,
                double origin_y);

  void updateWithLocalCostmap(const nav_msgs::msg::OccupancyGrid & local_costmap);

  // NEW: Update odometry
  void updateOdom(const nav_msgs::msg::Odometry & odom);

  nav_msgs::msg::OccupancyGrid & getMap();

private:
  nav_msgs::msg::OccupancyGrid global_map_;

  // store robot pose from odom
  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_theta_{0.0};

  // helper to convert quaternion to yaw
  static double quatToYaw(double x, double y, double z, double w);
};
