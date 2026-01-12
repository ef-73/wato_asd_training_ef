#include <queue>
#include <vector>
#include <cmath>

#include "planner_node.hpp"
#include "planner_core.hpp"

PlannerNode::PlannerNode()
: Node("planner_node")
{
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10,
    std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));

  goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10,
    std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10,
    std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = create_publisher<nav_msgs::msg::Path>("/path", 10);

  RCLCPP_INFO(get_logger(), "planner_node initialized");
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  current_map_ = *msg;
  have_map_ = true;

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "Received /map: frame_id=%s origin=(%.2f, %.2f) res=%.3f size=%dx%d",
    current_map_.header.frame_id.c_str(),
    current_map_.info.origin.position.x,
    current_map_.info.origin.position.y,
    current_map_.info.resolution,
    current_map_.info.width,
    current_map_.info.height);

  if (have_goal_ && have_odom_) {
    planAndPublish();
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  goal_ = *msg;
  have_goal_ = true;

  RCLCPP_INFO(get_logger(),
              "Received goal (%.2f, %.2f) in frame '%s'",
              goal_.point.x, goal_.point.y,
              goal_.header.frame_id.c_str());

  if (have_map_ && have_odom_) {
    planAndPublish();
  } else {
    RCLCPP_WARN(get_logger(), "Have goal but missing map (%d) or odom (%d)",
                have_map_, have_odom_);
  }
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  odom_ = *msg;
  have_odom_ = true;

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "Odom pose: (%.2f, %.2f) in frame '%s'",
    odom_.pose.pose.position.x,
    odom_.pose.pose.position.y,
    odom_.header.frame_id.c_str());
}

// ---- helper implementations ----

bool PlannerNode::worldToGrid(const nav_msgs::msg::OccupancyGrid & map,
                              double wx, double wy,
                              int & gx, int & gy) const
{
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  double res      = map.info.resolution;

  gx = static_cast<int>((wx - origin_x) / res);
  gy = static_cast<int>((wy - origin_y) / res);

  return (gx >= 0 && gy >= 0 &&
          gx < static_cast<int>(map.info.width) &&
          gy < static_cast<int>(map.info.height));
}

void PlannerNode::gridToWorld(const nav_msgs::msg::OccupancyGrid & map,
                              int gx, int gy,
                              double & wx, double & wy) const
{
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  double res      = map.info.resolution;

  wx = origin_x + (gx + 0.5) * res;
  wy = origin_y + (gy + 0.5) * res;
}

// These helpers are no longer used now that PlannerCore does snapping/BFS,
// but we keep them defined so the header still matches. They’re harmless.

bool PlannerNode::isFreeCell(const nav_msgs::msg::OccupancyGrid & map,
                             int gx, int gy,
                             int8_t obstacle_threshold) const
{
  int width  = static_cast<int>(map.info.width);
  int height = static_cast<int>(map.info.height);

  if (gx < 0 || gy < 0 || gx >= width || gy >= height) {
    return false;
  }

  int idx = gy * width + gx;
  int8_t val = map.data[idx];

  // Treat unknown (-1) as obstacle to be safe
  if (val < 0) {
    return false;
  }
  return val <= obstacle_threshold;
}

bool PlannerNode::findNearestReachableFreeCell(
    const nav_msgs::msg::OccupancyGrid & map,
    int start_x, int start_y,
    double goal_wx, double goal_wy,
    int8_t obstacle_threshold,
    int & out_x, int & out_y) const
{
  (void)map;
  (void)start_x;
  (void)start_y;
  (void)goal_wx;
  (void)goal_wy;
  (void)obstacle_threshold;
  (void)out_x;
  (void)out_y;

  // Deprecated: logic moved into PlannerCore::makePlan.
  // Keeping this stub to satisfy the header; not used anymore.
  return false;
}

// ---- main planning function ----

void PlannerNode::planAndPublish()
{
  if (!have_map_ || !have_goal_ || !have_odom_) {
    RCLCPP_WARN(get_logger(),
                "Cannot plan: missing map(%d) goal(%d) odom(%d)",
                have_map_, have_goal_, have_odom_);
    return;
  }

  const auto & map = current_map_;
  double sx = odom_.pose.pose.position.x;
  double sy = odom_.pose.pose.position.y;
  double gx = goal_.point.x;
  double gy = goal_.point.y;

  RCLCPP_INFO(get_logger(),
              "Planning from start (%.2f, %.2f) to goal (%.2f, %.2f)",
              sx, sy, gx, gy);

  // Optional: quick bounds check for nicer logs
  int s_ix, s_iy, g_ix, g_iy;
  if (!worldToGrid(map, sx, sy, s_ix, s_iy)) {
    RCLCPP_WARN(get_logger(),
                "Start world (%.2f, %.2f) out of map bounds", sx, sy);
    return;
  }
  if (!worldToGrid(map, gx, gy, g_ix, g_iy)) {
    RCLCPP_WARN(get_logger(),
                "Goal world (%.2f, %.2f) out of map bounds", gx, gy);
    return;
  }

  int width  = static_cast<int>(map.info.width);
  int height = static_cast<int>(map.info.height);
  auto idx = [&](int x, int y) { return y * width + x; };

  if (s_ix < 0 || s_ix >= width || s_iy < 0 || s_iy >= height ||
      g_ix < 0 || g_ix >= width || g_iy < 0 || g_iy >= height) {
    RCLCPP_WARN(get_logger(),
                "Start (%d,%d) or goal (%d,%d) index out of range %dx%d",
                s_ix, s_iy, g_ix, g_iy, width, height);
    return;
  }

  int8_t start_val = map.data[idx(s_ix, s_iy)];
  int8_t goal_val  = map.data[idx(g_ix, g_iy)];

  RCLCPP_INFO(get_logger(),
              "Start cell (%d,%d) value=%d, Goal cell (%d,%d) value=%d",
              s_ix, s_iy, static_cast<int>(start_val),
              g_ix, g_iy, static_cast<int>(goal_val));

  nav_msgs::msg::Path path_msg;
  PlannerCore core;

  bool ok = core.makePlan(current_map_, sx, sy, gx, gy, path_msg);

  if (!ok) {
    RCLCPP_WARN(get_logger(),
                "PlannerCore failed to find a path");
    return;
  }

  path_msg.header.frame_id = current_map_.header.frame_id;
  path_msg.header.stamp = now();

  RCLCPP_INFO(get_logger(), "Publishing path with %zu poses", path_msg.poses.size());
  path_pub_->publish(path_msg);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
