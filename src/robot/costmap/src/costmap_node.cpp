#include <memory>
#include <chrono>

#include "costmap_node.hpp"

using std::placeholders::_1;

CostmapNode::CostmapNode()
: Node("costmap_node"),
  core_(this->get_logger()) 
{
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

  lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/lidar", 10, std::bind(&CostmapNode::scanCb, this, _1));
}

void CostmapNode::scanCb(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
  nav_msgs::msg::OccupancyGrid grid =
      core_.buildCostmapFromScan(*msg, this->get_clock()->now());
  costmap_pub_->publish(grid);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}
