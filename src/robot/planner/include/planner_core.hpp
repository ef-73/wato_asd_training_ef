#pragma once

#include <vector>
#include <unordered_map>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

// Simple integer grid index
struct CellIndex
{
  int x;
  int y;

  CellIndex() : x(0), y(0) {}
  CellIndex(int x_in, int y_in) : x(x_in), y(y_in) {}

  bool operator==(const CellIndex & other) const
  {
    return x == other.x && y == other.y;
  }

  bool operator!=(const CellIndex & other) const
  {
    return !(*this == other);
  }
};

// Hash for CellIndex so it can be used in unordered_map / unordered_set
struct CellIndexHash
{
  std::size_t operator()(const CellIndex & c) const noexcept
  {
    // Simple hash combine for two ints
    std::size_t h1 = std::hash<int>{}(c.x);
    std::size_t h2 = std::hash<int>{}(c.y);
    return h1 ^ (h2 << 1);
  }
};

struct AStarQueueNode
{
  CellIndex index;
  double f_score;

  AStarQueueNode(double f, const CellIndex & idx)
  : index(idx), f_score(f)
  {}
};

struct CompareFScore
{
  bool operator()(const AStarQueueNode & a,
                  const AStarQueueNode & b) const
  {
    // priority_queue is max-heap by default; we want smallest f on top
    return a.f_score > b.f_score;
  }
};

class PlannerCore
{
public:
  PlannerCore() = default;

  // Convert world (wx,wy) to grid CellIndex
  bool worldToGrid(const nav_msgs::msg::OccupancyGrid & map,
                   double wx, double wy,
                   CellIndex & out_idx) const;

  // Convert grid CellIndex to world (wx,wy)
  void gridToWorld(const nav_msgs::msg::OccupancyGrid & map,
                   const CellIndex & idx,
                   double & wx, double & wy) const;

  // Check if a cell is traversable (based on occupancy value)
  bool isCellTraversable(const nav_msgs::msg::OccupancyGrid & map,
                         const CellIndex & idx) const;

  // Get all traversable 8-connected neighbors
  std::vector<CellIndex> getNeighbors(const nav_msgs::msg::OccupancyGrid & map,
                                      const CellIndex & idx) const;

  // Heuristic distance for A*
  double heuristic(const CellIndex & a, const CellIndex & b) const;

  // Reconstruct a path from came_from chain
  bool reconstructPath(
    const CellIndex & start,
    const CellIndex & goal,
    const std::unordered_map<CellIndex, CellIndex, CellIndexHash> & came_from,
    const nav_msgs::msg::OccupancyGrid & map,
    nav_msgs::msg::Path & path_out) const;

  // Main planning function:
  // - snaps start to nearby free cell if needed
  // - BFS to adjust goal if original is blocked
  // - runs A* from start_idx to goal_idx
  bool makePlan(const nav_msgs::msg::OccupancyGrid & map,
                double start_x, double start_y,
                double goal_x,  double goal_y,
                nav_msgs::msg::Path & path_out);
};
