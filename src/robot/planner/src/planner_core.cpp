#include "planner_core.hpp"

#include <queue>
#include <limits>
#include <cmath>
#include <algorithm>
#include <unordered_set>

#include "rclcpp/rclcpp.hpp"

// Local logger for this translation unit only
namespace {
  rclcpp::Logger logger_ = rclcpp::get_logger("planner_core");
}

// How "dangerous" a cell must be (0–100) to be treated as blocked.
// 100 = only hard obstacles; 80 = obstacles + a chunk of inflation.
static constexpr int LETHAL_COST = 50;

// ------------------- Basic helpers -------------------

bool PlannerCore::worldToGrid(const nav_msgs::msg::OccupancyGrid & map,
                              double wx, double wy,
                              CellIndex & out_idx) const
{
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  double res      = map.info.resolution;
  int width       = static_cast<int>(map.info.width);
  int height      = static_cast<int>(map.info.height);

  int gx = static_cast<int>((wx - origin_x) / res);
  int gy = static_cast<int>((wy - origin_y) / res);

  if (gx < 0 || gy < 0 || gx >= width || gy >= height) {
    return false;
  }

  out_idx = CellIndex(gx, gy);
  return true;
}

void PlannerCore::gridToWorld(const nav_msgs::msg::OccupancyGrid & map,
                              const CellIndex & idx,
                              double & wx, double & wy) const
{
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  double res      = map.info.resolution;

  wx = origin_x + (idx.x + 0.5) * res;
  wy = origin_y + (idx.y + 0.5) * res;
}

// Treat -1 (unknown) as NOT traversable (conservative).
// Treat cost >= LETHAL_COST as blocked.
bool PlannerCore::isCellTraversable(const nav_msgs::msg::OccupancyGrid & map,
                                    const CellIndex & idx) const
{
  int width  = static_cast<int>(map.info.width);
  int height = static_cast<int>(map.info.height);

  if (idx.x < 0 || idx.y < 0 || idx.x >= width || idx.y >= height) {
    return false;
  }

  int linear_index = idx.y * width + idx.x;
  int8_t val = map.data[linear_index];

  // Unknown or hard / inflated obstacle
  if (val < 0) {
    return false;
  }
  if (val >= LETHAL_COST) {
    return false;
  }

  // 0 <= val < LETHAL_COST → free / low cost
  return true;
}

std::vector<CellIndex> PlannerCore::getNeighbors(const nav_msgs::msg::OccupancyGrid & map,
                                                 const CellIndex & idx) const
{
  std::vector<CellIndex> neighbors;
  neighbors.reserve(8);

  // 8-connected grid
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      CellIndex n(idx.x + dx, idx.y + dy);
      if (isCellTraversable(map, n)) {
        neighbors.push_back(n);
      }
    }
  }
  return neighbors;
}

double PlannerCore::heuristic(const CellIndex & a, const CellIndex & b) const
{
  // Euclidean distance in grid units
  double dx = static_cast<double>(a.x - b.x);
  double dy = static_cast<double>(a.y - b.y);
  return std::sqrt(dx * dx + dy * dy);
}

bool PlannerCore::reconstructPath(
    const CellIndex & start,
    const CellIndex & goal,
    const std::unordered_map<CellIndex, CellIndex, CellIndexHash> & came_from,
    const nav_msgs::msg::OccupancyGrid & map,
    nav_msgs::msg::Path & path_out) const
{
  std::vector<CellIndex> cells;
  CellIndex current = goal;
  cells.push_back(current);

  // Walk backwards from goal to start
  auto it = came_from.find(current);
  while (it != came_from.end() && current != start) {
    current = it->second;
    cells.push_back(current);
    it = came_from.find(current);
  }

  if (current != start) {
    // No valid chain from goal back to start
    return false;
  }

  // Now cells is from goal -> start; reverse to start -> goal
  std::reverse(cells.begin(), cells.end());

  path_out.poses.clear();
  path_out.poses.reserve(cells.size());

  for (const auto & c : cells) {
    double wx, wy;
    gridToWorld(map, c, wx, wy);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = map.header.frame_id;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;  // no yaw for now
    path_out.poses.push_back(pose);
  }

  return true;
}

// ------------------- Main A* (+ start snap + BFS goal fix) -------------------

bool PlannerCore::makePlan(const nav_msgs::msg::OccupancyGrid & map,
                           double start_x, double start_y,
                           double goal_x,  double goal_y,
                           nav_msgs::msg::Path & path_out)
{
  if (map.data.empty() || map.info.width == 0 || map.info.height == 0) {
    RCLCPP_WARN(logger_, "PlannerCore: map is empty");
    return false;
  }

  CellIndex start_idx;
  CellIndex goal_idx;

  if (!worldToGrid(map, start_x, start_y, start_idx)) {
    RCLCPP_WARN(logger_, "PlannerCore: start (%.2f, %.2f) outside map", start_x, start_y);
    return false;
  }
  if (!worldToGrid(map, goal_x, goal_y, goal_idx)) {
    RCLCPP_WARN(logger_, "PlannerCore: goal (%.2f, %.2f) outside map", goal_x, goal_y);
    return false;
  }

  int width  = static_cast<int>(map.info.width);
  int height = static_cast<int>(map.info.height);

  auto lin = [width](const CellIndex & c) {
    return c.y * width + c.x;
  };

  auto cellVal = [&](const CellIndex & c) -> int8_t {
    if (c.x < 0 || c.y < 0 || c.x >= width || c.y >= height) {
      return 100; // treat out-of-bounds as lethal
    }
    return map.data[lin(c)];
  };

  int8_t start_val = cellVal(start_idx);
  int8_t goal_val  = cellVal(goal_idx);

  RCLCPP_INFO(logger_,
              "PlannerCore: start_idx=(%d,%d) val=%d, goal_idx=(%d,%d) val=%d",
              start_idx.x, start_idx.y, (int)start_val,
              goal_idx.x, goal_idx.y, (int)goal_val);

  // ---------- 1) Snap START to nearest traversable cell if needed ----------

  auto isTraversableRaw = [&](int8_t v) {
    if (v < 0) return false;
    if (v >= LETHAL_COST) return false;
    return true;
  };

  if (!isTraversableRaw(start_val)) {
    RCLCPP_WARN(logger_,
                "PlannerCore: start cell not traversable (val=%d), snapping to nearby free cell",
                (int)start_val);

    bool found = false;
    CellIndex best = start_idx;
    double best_dist2 = std::numeric_limits<double>::infinity();

    int max_radius = 5;  // cells; tune as needed
    for (int r = 1; r <= max_radius; ++r) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (dx == 0 && dy == 0) continue;

          CellIndex cand{start_idx.x + dx, start_idx.y + dy};
          if (cand.x < 0 || cand.y < 0 || cand.x >= width || cand.y >= height) {
            continue;
          }
          int8_t v = cellVal(cand);
          if (!isTraversableRaw(v)) {
            continue;
          }
          double ddx = static_cast<double>(cand.x - start_idx.x);
          double ddy = static_cast<double>(cand.y - start_idx.y);
          double d2  = ddx * ddx + ddy * ddy;
          if (d2 < best_dist2) {
            best_dist2 = d2;
            best = cand;
            found = true;
          }
        }
      }
      if (found) break;
    }

    if (!found) {
      RCLCPP_WARN(logger_, "PlannerCore: could not find free cell near start, aborting");
      return false;
    }

    start_idx = best;
    start_val = cellVal(start_idx);
    RCLCPP_INFO(logger_,
                "PlannerCore: snapped start to (%d,%d) val=%d",
                start_idx.x, start_idx.y, (int)start_val);
  }

  // ---------- 2) If GOAL is bad, BFS from START to find reachable substitute ----------

  CellIndex original_goal_idx = goal_idx;

  if (!isTraversableRaw(goal_val)) {
    RCLCPP_WARN(logger_,
                "PlannerCore: goal cell not traversable (val=%d), running BFS to find nearest reachable cell",
                (int)goal_val);

    std::queue<CellIndex> q;
    std::unordered_set<CellIndex, CellIndexHash> visited;

    q.push(start_idx);
    visited.insert(start_idx);

    bool found = false;
    CellIndex best_goal = start_idx;
    double best_goal_dist2 = std::numeric_limits<double>::infinity();

    while (!q.empty()) {
      CellIndex cur = q.front();
      q.pop();

      // Update best candidate based on distance to original goal
      double ddx = static_cast<double>(cur.x - original_goal_idx.x);
      double ddy = static_cast<double>(cur.y - original_goal_idx.y);
      double d2  = ddx * ddx + ddy * ddy;
      if (d2 < best_goal_dist2) {
        best_goal_dist2 = d2;
        best_goal = cur;
        found = true;
      }

      // Expand neighbors (traversable only)
      auto nbrs = getNeighbors(map, cur);
      for (const auto & n : nbrs) {
        if (visited.find(n) != visited.end()) {
          continue;
        }
        visited.insert(n);
        q.push(n);
      }
    }

    if (!found) {
      RCLCPP_WARN(logger_,
                  "PlannerCore: BFS could not find any reachable traversable cell for goal");
      return false;
    }

    goal_idx = best_goal;
    goal_val = cellVal(goal_idx);
    RCLCPP_INFO(logger_,
                "PlannerCore: adjusted goal to (%d,%d) val=%d",
                goal_idx.x, goal_idx.y, (int)goal_val);
  }

  // Final guard (should normally pass now)
  if (!isCellTraversable(map, start_idx) || !isCellTraversable(map, goal_idx)) {
    RCLCPP_WARN(logger_, "PlannerCore: start or goal still not traversable after adjustment");
    return false;
  }

  // ---------- 3) Standard A* from start_idx to goal_idx ----------

  using PQ = std::priority_queue<AStarQueueNode,
                                 std::vector<AStarQueueNode>,
                                 CompareFScore>;

  PQ open_set;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;

  const double INF = std::numeric_limits<double>::infinity();

  // Initialize
  g_score[start_idx] = 0.0;
  double f0 = heuristic(start_idx, goal_idx);
  open_set.emplace(f0, start_idx);

  path_out.header = map.header;

  // A* loop
  while (!open_set.empty()) {
    AStarQueueNode current_node = open_set.top();
    open_set.pop();

    CellIndex current = current_node.index;

    if (current == goal_idx) {
      // Reconstruct path
      bool ok = reconstructPath(start_idx, goal_idx, came_from, map, path_out);
      if (!ok) {
        RCLCPP_WARN(logger_, "PlannerCore: reconstructPath failed even though goal reached");
      }
      return ok;
    }

    double current_g = g_score.count(current) ? g_score[current] : INF;
    if (current_g == INF) {
      continue;
    }

    // Explore neighbors
    auto neighbors = getNeighbors(map, current);
    for (const auto & nbr : neighbors) {
      // Cost between cells: diagonal ~1.414, straight ~1.0
      double step_cost =
        (nbr.x != current.x && nbr.y != current.y) ? std::sqrt(2.0) : 1.0;

      double tentative_g = current_g + step_cost;

      auto it_g = g_score.find(nbr);
      if (it_g == g_score.end() || tentative_g < it_g->second) {
        // Better path found
        g_score[nbr] = tentative_g;
        came_from[nbr] = current;

        double f = tentative_g + heuristic(nbr, goal_idx);
        open_set.emplace(f, nbr);
      }
    }
  }

  // Open set exhausted, no path
  RCLCPP_WARN(logger_, "PlannerCore: failed to find a path");
  return false;
}
