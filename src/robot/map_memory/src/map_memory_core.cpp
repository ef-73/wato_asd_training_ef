#include "map_memory_core.hpp"
#include <cmath>

// Constants for occupancy values
static constexpr int8_t UNKNOWN  = -1;
static constexpr int8_t FREE     = 0;
static constexpr int8_t INFLATED = 50;
static constexpr int8_t OBSTACLE = 100;

// Sticky fusion rule:
// - UNKNOWN new value: keep old
// - FREE new value: only clear if old wasn't inflated/obstacle
// - INFLATED/OBSTACLE new value: upgrade/global = max(old, new)
static int8_t fuseCell(int8_t old_val, int8_t new_val)
{
  // Case 1: new is unknown → keep old
  if (new_val == UNKNOWN) {
    return old_val;
  }

  // Case 2: new is free
  if (new_val == FREE) {
    // If we previously thought this was obstacle/inflated, keep that
    if (old_val >= INFLATED) {
      return old_val;
    }
    // Otherwise, free is better than unknown or free
    return FREE;
  }

  // Case 3: new is inflated or obstacle (>= 50)
  if (new_val >= INFLATED) {
    // Take the more "dangerous" value
    if (old_val == UNKNOWN) {
      return new_val;  // upgrade from unknown
    }
    return std::max(old_val, new_val);
  }

  // Fallback (for weird values): prefer non-unknown
  if (old_val == UNKNOWN) {
    return new_val;
  }
  return old_val;
}

MapMemoryCore::MapMemoryCore(double resolution,
                             int width,
                             int height,
                             const std::string & frame_id,
                             double origin_x,
                             double origin_y)
{
  global_map_.info.resolution = resolution;
  global_map_.info.width = width;
  global_map_.info.height = height;

  global_map_.info.origin.position.x = origin_x;
  global_map_.info.origin.position.y = origin_y;
  global_map_.info.origin.position.z = 0.0;
  global_map_.info.origin.orientation.w = 1.0;

  global_map_.header.frame_id = frame_id;

  // Start everything as UNKNOWN
  global_map_.data.assign(width * height, UNKNOWN);
}

void MapMemoryCore::updateOdom(const nav_msgs::msg::Odometry & odom)
{
  odom_x_ = odom.pose.pose.position.x;
  odom_y_ = odom.pose.pose.position.y;

  const auto & q = odom.pose.pose.orientation;
  odom_theta_ = quatToYaw(q.x, q.y, q.z, q.w);
}

void MapMemoryCore::updateWithLocalCostmap(const nav_msgs::msg::OccupancyGrid & local_costmap)
{
  const auto & g_info = global_map_.info;
  double g_res      = g_info.resolution;
  double g_origin_x = g_info.origin.position.x;
  double g_origin_y = g_info.origin.position.y;
  int g_width       = static_cast<int>(g_info.width);
  int g_height      = static_cast<int>(g_info.height);

  const auto & l_info = local_costmap.info;
  double l_res      = l_info.resolution;
  double l_origin_x = l_info.origin.position.x;
  double l_origin_y = l_info.origin.position.y;
  int l_width       = static_cast<int>(l_info.width);
  int l_height      = static_cast<int>(l_info.height);

  double cos_t = std::cos(odom_theta_);
  double sin_t = std::sin(odom_theta_);

  for (int ly = 0; ly < l_height; ++ly) {
    for (int lx = 0; lx < l_width; ++lx) {
      int l_idx = ly * l_width + lx;
      int8_t l_cell = local_costmap.data[l_idx];

      // We still ignore UNKNOWN from the local costmap;
      // fuseCell will treat UNKNOWN as "keep old".
      if (l_cell == UNKNOWN) {
        continue;
      }

      // local cell center in local frame
      double local_x = l_origin_x + (lx + 0.5) * l_res;
      double local_y = l_origin_y + (ly + 0.5) * l_res;

      // transform into global world frame using odom
      double wx = odom_x_ + (local_x * cos_t - local_y * sin_t);
      double wy = odom_y_ + (local_x * sin_t + local_y * cos_t);

      // convert world to global map index
      int gx = static_cast<int>((wx - g_origin_x) / g_res);
      int gy = static_cast<int>((wy - g_origin_y) / g_res);

      if (gx < 0 || gy < 0 || gx >= g_width || gy >= g_height) {
        continue;
      }

      int g_idx = gy * g_width + gx;
      int8_t & g_cell = global_map_.data[g_idx];

      // Sticky fusion (obstacles don't get overwritten to 0)
      g_cell = fuseCell(g_cell, l_cell);
    }
  }
}

nav_msgs::msg::OccupancyGrid & MapMemoryCore::getMap()
{
  return global_map_;
}

double MapMemoryCore::quatToYaw(double x, double y, double z, double w)
{
  // yaw from quaternion
  return std::atan2(2.0 * (w * z + x * y),
                    1.0 - 2.0 * (y * y + z * z));
}
