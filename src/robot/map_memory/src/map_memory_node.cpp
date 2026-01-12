#include "map_memory_node.hpp"

MapMemoryNode::MapMemoryNode()
: Node("map_memory")
{
  // Parameters for global map
  double resolution = declare_parameter<double>("resolution", 0.1);
  int width         = declare_parameter<int>("width", 500);   // 50m if res=0.1
  int height        = declare_parameter<int>("height", 500);  // 50m if res=0.1
  std::string frame_id = declare_parameter<std::string>("frame_id", "sim_world");
  double origin_x   = declare_parameter<double>("origin_x", -25.0);  // center at (0,0)
  double origin_y   = declare_parameter<double>("origin_y", -25.0);

  core_ = std::make_shared<MapMemoryCore>(
    resolution, width, height, frame_id, origin_x, origin_y);

  // Subscribe to odometry so MapMemoryCore knows robot pose in world
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10,
    std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  // Subscribe to local costmap to fuse into global map
  costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap", 10,
    std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));

  // Publisher for global occupancy grid
  map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/map", 10);

  RCLCPP_INFO(get_logger(), "map_memory node initialized");
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!core_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Received odom but MapMemoryCore is not initialized");
    return;
  }

  // Update robot pose inside the core (used to transform local -> global)
  core_->updateOdom(*msg);
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!core_) {
    RCLCPP_WARN(get_logger(), "MapMemoryCore not initialized");
    return;
  }

  // Integrate the new local costmap (in robot frame) into the global map
  core_->updateWithLocalCostmap(*msg);

  auto & global_map = core_->getMap();
  global_map.header.stamp = now();  // update timestamp

  map_pub_->publish(global_map);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
