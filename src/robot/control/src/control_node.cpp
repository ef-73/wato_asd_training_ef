#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

class ControlNode : public rclcpp::Node
{
public:
  ControlNode()
  : Node("control_node"),
    has_path_(false),
    has_odom_(false),
    last_omega_(0.0)
  {
    // Parameters (with defaults)
    lookahead_distance_ = declare_parameter<double>("lookahead_distance", 0.6);   // a bit larger
    goal_tolerance_     = declare_parameter<double>("goal_tolerance", 0.3);
    linear_speed_       = declare_parameter<double>("linear_speed", 1.0);
    max_angular_speed_  = declare_parameter<double>("max_angular_speed", 0.7);   // slightly smaller

    // Proportional turning gain (turn-in-place & small-heading zone)
    Kp_turn_            = declare_parameter<double>("Kp_turn", 0.5);

    // Optional smoothing of angular velocity (rad/s per control step)
    max_delta_omega_    = declare_parameter<double>("max_delta_omega", 0.3);
    heading_deadband_   = declare_parameter<double>("heading_deadband", 0.03);

    // New: small heading zone where we strongly prefer going straight
    small_heading_thresh_ = declare_parameter<double>("small_heading_thresh", 0.25); // ~14 deg
    small_heading_gain_   = declare_parameter<double>("small_heading_gain", 0.5);

    // New: minimum distance used in curvature denominator (avoid huge kappa)
    min_L_for_curvature_  = declare_parameter<double>("min_L_for_curvature", 0.5);

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/path", 10,
      std::bind(&ControlNode::pathCallback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10,
      std::bind(&ControlNode::odomCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),  // 20 Hz
      std::bind(&ControlNode::timerCallback, this));

    RCLCPP_INFO(get_logger(), "control_node initialized");
  }

private:
  // ------------- simple quat→yaw helper (no tf2) -------------

  double quatToYaw(double x, double y, double z, double w) const
  {
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  // ----------------- Callbacks -----------------

  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    current_path_ = *msg;
    has_path_ = !current_path_.poses.empty();

    if (has_path_) {
      const auto & goal_pose = current_path_.poses.back().pose;
      RCLCPP_INFO(get_logger(),
                  "Received path with %zu poses. Goal=(%.2f, %.2f)",
                  current_path_.poses.size(),
                  goal_pose.position.x,
                  goal_pose.position.y);
    } else {
      RCLCPP_WARN(get_logger(), "Received empty path");
    }
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_odom_ = *msg;
    has_odom_ = true;
  }

  // ----------------- Main control loop -----------------

  void timerCallback()
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;

    if (!has_path_ || !has_odom_) {
      cmd_pub_->publish(cmd);
      return;
    }

    // Robot pose in world
    double rx = current_odom_.pose.pose.position.x;
    double ry = current_odom_.pose.pose.position.y;

    // Get yaw from quaternion
    const auto & q = current_odom_.pose.pose.orientation;
    double yaw = quatToYaw(q.x, q.y, q.z, q.w);

    // Final goal
    const auto & goal_pose = current_path_.poses.back().pose;
    double gx = goal_pose.position.x;
    double gy = goal_pose.position.y;

    double dx_goal = gx - rx;
    double dy_goal = gy - ry;
    double dist_to_goal = std::hypot(dx_goal, dy_goal);

    // Stop if within goal tolerance
    if (dist_to_goal < goal_tolerance_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Goal reached (dist=%.3f < %.3f). Stopping.",
                           dist_to_goal, goal_tolerance_);
      last_omega_ = 0.0;
      cmd_pub_->publish(cmd);
      return;
    }

    // 1) Find lookahead point along the path
    double lx = gx;
    double ly = gy;
    bool found_lookahead = false;

    for (const auto & pose_stamped : current_path_.poses) {
      double px = pose_stamped.pose.position.x;
      double py = pose_stamped.pose.position.y;
      double d = std::hypot(px - rx, py - ry);
      if (d >= lookahead_distance_) {
        lx = px;
        ly = py;
        found_lookahead = true;
        break;
      }
    }

    if (!found_lookahead) {
      // No point at >= lookahead_distance, use final goal
      lx = gx;
      ly = gy;
    }

    // 2) Transform lookahead into robot frame
    double dx = lx - rx;
    double dy = ly - ry;

    double cos_y = std::cos(-yaw);
    double sin_y = std::sin(-yaw);

    double x_r =  cos_y * dx - sin_y * dy;
    double y_r =  sin_y * dx + cos_y * dy;

    // Heading error relative to robot frame
    double heading = std::atan2(y_r, x_r);  // [-pi, pi]
    double L = std::hypot(x_r, y_r);

    // ------------- Control logic -------------

    bool need_turn_in_place =
      (L < lookahead_distance_ * 0.4) || (x_r < 0.1);

    double v_cmd = 0.0;
    double omega_cmd = 0.0;

    if (need_turn_in_place) {
      // PROPORTIONAL TURN IN PLACE (gentle)
      omega_cmd = Kp_turn_ * heading;

      // Deadband: avoid jitter around zero
      if (std::fabs(heading) < heading_deadband_) {
        omega_cmd = 0.0;
      }

      // Saturate lower than normal max for safer in-place turning
      double turn_in_place_max = 0.7 * max_angular_speed_;
      if (omega_cmd >  turn_in_place_max) omega_cmd =  turn_in_place_max;
      if (omega_cmd < -turn_in_place_max) omega_cmd = -turn_in_place_max;

      v_cmd = 0.0;

      RCLCPP_DEBUG(get_logger(),
                   "Turn-in-place: heading=%.3f, omega_cmd=%.3f",
                   heading, omega_cmd);
    } else {
      // Normal forward tracking

      // Start with nominal linear speed
      v_cmd = linear_speed_;

      // Slow down if near goal
      if (dist_to_goal < 2.0 * goal_tolerance_) {
        v_cmd *= 0.5;
      }

      double abs_heading = std::fabs(heading);

      if (abs_heading < small_heading_thresh_) {
        // SMALL HEADING ZONE:
        // strongly prefer going straight; only mild proportional correction
        omega_cmd = small_heading_gain_ * heading;

        RCLCPP_DEBUG(get_logger(),
                     "Small-heading zone: heading=%.3f, omega_cmd=%.3f",
                     heading, omega_cmd);
      } else {
        // PURE PURSUIT STYLE, but with capped curvature
        double L_eff = std::max(L, min_L_for_curvature_);
        double kappa = 2.0 * y_r / (L_eff * L_eff);

        omega_cmd = kappa * v_cmd;
      }

      // Saturate angular speed
      if (omega_cmd >  max_angular_speed_) omega_cmd =  max_angular_speed_;
      if (omega_cmd < -max_angular_speed_) omega_cmd = -max_angular_speed_;
    }

    // ------------- Smoothing of omega -------------

    double delta = omega_cmd - last_omega_;
    if (delta >  max_delta_omega_) delta =  max_delta_omega_;
    if (delta < -max_delta_omega_) delta = -max_delta_omega_;
    omega_cmd = last_omega_ + delta;
    last_omega_ = omega_cmd;

    cmd.linear.x  = v_cmd;
    cmd.angular.z = omega_cmd;

    cmd_pub_->publish(cmd);
  }

  // ----------------- Members -----------------

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::Path current_path_;
  nav_msgs::msg::Odometry current_odom_;
  bool has_path_;
  bool has_odom_;

  double lookahead_distance_;
  double goal_tolerance_;
  double linear_speed_;
  double max_angular_speed_;

  double Kp_turn_;             // proportional gain for turning
  double max_delta_omega_;     // smoothing limit per control step
  double heading_deadband_;    // rad

  double small_heading_thresh_; // rad, "drive mostly straight" zone
  double small_heading_gain_;   // gain inside that zone

  double min_L_for_curvature_;  // minimum L in denominator for curvature

  double last_omega_;
};

// ----------------- main -----------------

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
