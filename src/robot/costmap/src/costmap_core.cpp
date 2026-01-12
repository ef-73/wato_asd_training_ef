#include "costmap_core.hpp"

#include <cmath>
#include <algorithm>

namespace robot {

CostmapCore::CostmapCore(const rclcpp::Logger& logger,
                         double resolution_m,
                         double width_m,
                         double height_m,
                         double inflation_radius_m)
: logger_(logger),
  res_(resolution_m),
  width_m_(width_m),
  height_m_(height_m)
{
  // Convert meters to cells
  width_cells_  = std::max(1, static_cast<int>(std::round(width_m_  / res_)));
  height_cells_ = std::max(1, static_cast<int>(std::round(height_m_ / res_)));

  // Half extents for mapping [-half,+half]
  half_w_ = 0.5 * width_m_;
  half_h_ = 0.5 * height_m_;

  // Inflation radius in cells
  inflation_cells_ = std::max(0, static_cast<int>(std::ceil(inflation_radius_m / res_)));
}

bool CostmapCore::worldToGrid(double x, double y, int& gx, int& gy) const {
  // Grid origin is at (-half_w_, -half_h_) in local frame.
  // Shift coordinates into positive space, then divide by resolution.
  const double ox = x + half_w_;
  const double oy = y + half_h_;

  gx = static_cast<int>(std::floor(ox / res_));
  gy = static_cast<int>(std::floor(oy / res_));

  // Check bounds
  return (gx >= 0 && gx < width_cells_ && gy >= 0 && gy < height_cells_);
}

void CostmapCore::raytraceFree(int x0, int y0, int x1, int y1,
                               std::vector<int8_t> &data)
{
  // Bresenham line algorithm from (x0, y0) to (x1, y1)

  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);

  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;

  int err = dx - dy;

  int x = x0;
  int y = y0;

  while (true)
  {
    // For each point on the ray, clear a 3x3 neighborhood
    for (int yy = y - 1; yy <= y + 1; ++yy)
    {
      for (int xx = x - 1; xx <= x + 1; ++xx)
      {
        if (xx < 0 || yy < 0 || xx >= width_cells_ || yy >= height_cells_)
          continue;

        int idx = yy * width_cells_ + xx;

        // Do not overwrite obstacles (100)
        if (data[idx] != 100)
        {
          data[idx] = 0;  // mark as free
        }
      }
    }

    // Reached the end of the ray
    if (x == x1 && y == y1)
      break;

    int e2 = 2 * err;
    if (e2 > -dy)
    {
      err -= dy;
      x += sx;
    }
    if (e2 < dx)
    {
      err += dx;
      y += sy;
    }
  }
}


void CostmapCore::inflate(std::vector<int8_t>& data) const {
  if (inflation_cells_ <= 0) return;

  // Copy original so inflation doesn't "expand" repeatedly in one pass
  std::vector<int8_t> out = data;

  // --- Tunable parameters ---
  // How far from a wall you absolutely never want to drive (meters)
  const double hard_clearance_m = 0.550;      // try 0.3–0.5
  // Max inflation radius (already set via inflation_radius_m in ctor)
  const double inflation_radius_m = inflation_cells_ * res_;

  // If someone sets inflation_radius_m < hard_clearance_m, just fall back
  const double effective_hard_clearance_m =
      std::min(hard_clearance_m, inflation_radius_m);

  const int8_t HARD_COST      = 100;  // treat like a wall
  const int8_t SOFT_MAX_COST  = 80;   // high cost but not as hard as 100

  for (int y = 0; y < height_cells_; ++y) {
    for (int x = 0; x < width_cells_; ++x) {

      // Only inflate from real obstacles
      if (data[idx(x, y)] != 100) continue;

      for (int dy = -inflation_cells_; dy <= inflation_cells_; ++dy) {
        for (int dx = -inflation_cells_; dx <= inflation_cells_; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx < 0 || nx >= width_cells_ ||
              ny < 0 || ny >= height_cells_) {
            continue;
          }

          // Distance in *meters* from the obstacle cell
          const double dist_cells = std::sqrt(static_cast<double>(dx*dx + dy*dy));
          const double dist_m     = dist_cells * res_;

          // Outside inflation radius → ignore
          if (dist_m > inflation_radius_m) continue;

          const int nid = idx(nx, ny);

          // Don't overwrite real obstacles
          if (out[nid] == 100) continue;

          int8_t new_cost = 0;

          if (dist_m <= effective_hard_clearance_m) {
            // Inside the safety band → treat as full obstacle
            new_cost = HARD_COST;
          } else {
            // Between hard_clearance and full inflation radius → taper cost
            double t = (dist_m - effective_hard_clearance_m) /
                       (inflation_radius_m - effective_hard_clearance_m);
            t = std::clamp(t, 0.0, 1.0);

            // At dist = hard_clearance_m → SOFT_MAX_COST
            // At dist = inflation_radius_m → 0
            new_cost = static_cast<int8_t>((1.0 - t) * SOFT_MAX_COST);
          }

          if (new_cost > out[nid]) {
            out[nid] = new_cost;
          }
        }
      }
    }
  }

  data.swap(out);
}


nav_msgs::msg::OccupancyGrid CostmapCore::buildCostmapFromScan(
    const sensor_msgs::msg::LaserScan& scan,
    const rclcpp::Time& stamp)
{
  // ---------------- Step 1: Initialize grid ----------------
  // -1 = unknown, 0 = free, 100 = occupied
  std::vector<int8_t> data(static_cast<size_t>(width_cells_ * height_cells_), -1);

  // Robot at center of grid
  const int cx = width_cells_ / 2;
  const int cy = height_cells_ / 2;

  // Mark robot cell free
  if (cx >= 0 && cx < width_cells_ && cy >= 0 && cy < height_cells_) {
    data[idx(cx, cy)] = 0;
  }

  // ---------------- Step 2: Convert scan to grid ----------------
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const float r = scan.ranges[i];

    // Filter invalid ranges
    if (!std::isfinite(r)) continue;
    if (r < scan.range_min || r > scan.range_max) continue;

    // Beam angle for index i
    const double angle = static_cast<double>(scan.angle_min) +
                         static_cast<double>(i) * static_cast<double>(scan.angle_increment);

    // Polar -> Cartesian in scan frame
    const double x = static_cast<double>(r) * std::cos(angle);
    const double y = static_cast<double>(r) * std::sin(angle);

    int gx, gy;
    if (!worldToGrid(x, y, gx, gy)) continue;

    // ---------------- Step 3: Mark free space ----------------
    // Everything between robot and obstacle is "seen as free"
    raytraceFree(cx, cy, gx, gy, data);

    // ---------------- Step 4: Mark obstacle cell ----------------
    data[idx(gx, gy)] = 100;
  }

  // ---------------- Step 5: Inflate obstacles ----------------
  inflate(data);

  // ---------------- Step 6: Publish OccupancyGrid message ----------------
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = stamp;
  grid.header.frame_id = scan.header.frame_id;  // local frame

  grid.info.resolution = static_cast<float>(res_);
  grid.info.width = static_cast<uint32_t>(width_cells_);
  grid.info.height = static_cast<uint32_t>(height_cells_);

  // Origin is bottom-left corner of grid in the local frame
  grid.info.origin.position.x = -half_w_;
  grid.info.origin.position.y = -half_h_;
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;

  grid.data = std::move(data);
  return grid;
}

}  // namespace robot
