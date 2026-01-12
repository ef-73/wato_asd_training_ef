#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>

#include <vector>
#include <cstdint>

namespace robot {

class CostmapCore {
public:
  // A local grid centered on the robot.
  // width_m/height_m define total window size in meters.
  CostmapCore(const rclcpp::Logger& logger,
              double resolution_m = 0.10,
              double width_m = 20.0,
              double height_m = 20.0,
              double inflation_radius_m = 2.00);

  nav_msgs::msg::OccupancyGrid buildCostmapFromScan(
      const sensor_msgs::msg::LaserScan& scan,
      const rclcpp::Time& stamp);

private:
  rclcpp::Logger logger_;

  // config
  double res_;                 // meters per cell
  double width_m_, height_m_;  // window size in meters
  int width_cells_, height_cells_;
  double half_w_, half_h_;
  int inflation_cells_;

  // indexing helper: 2D (gx,gy) -> 1D index
  inline int idx(int gx, int gy) const { return gy * width_cells_ + gx; }

  // Convert local (x,y) meters in scan frame -> grid cell indices
  bool worldToGrid(double x, double y, int& gx, int& gy) const;

  // Raytrace from robot cell to obstacle cell: mark cells as FREE (0)
  // Uses Bresenham line algorithm on the grid.
  void raytraceFree(int x0, int y0, int x1, int y1, std::vector<int8_t>& data);

  // Inflate obstacles: make nearby cells "costly" so planner keeps distance
  void inflate(std::vector<int8_t>& data) const;
};

}  // namespace robot
