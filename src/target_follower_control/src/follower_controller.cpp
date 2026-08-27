#include "target_follower_control/follower_controller.hpp"

namespace target_follower_control
{

FollowerControllerNode::FollowerControllerNode(const rclcpp::NodeOptions & options)
: Node("target_follower_controller", options),
  state_(TrackingState::SEARCHING),
  has_target_data_(false),
  has_scan_data_(false)
{
  declareParameters();
  loadParameters();

  // Create PID Controllers
  angular_pid_ = std::make_unique<PIDController>();
  linear_pid_ = std::make_unique<PIDController>();

  // Configure PID Gains
  double ang_kp = this->get_parameter("angular_pid.kp").as_double();
  double ang_ki = this->get_parameter("angular_pid.ki").as_double();
  double ang_kd = this->get_parameter("angular_pid.kd").as_double();
  double ang_i_limit = this->get_parameter("angular_pid.integral_limit").as_double();
  angular_pid_->setGains(ang_kp, ang_ki, ang_kd);
  angular_pid_->setLimits(-max_angular_vel_, max_angular_vel_, ang_i_limit);

  double lin_kp = this->get_parameter("linear_pid.kp").as_double();
  double lin_ki = this->get_parameter("linear_pid.ki").as_double();
  double lin_kd = this->get_parameter("linear_pid.kd").as_double();
  double lin_i_limit = this->get_parameter("linear_pid.integral_limit").as_double();
  linear_pid_->setGains(lin_kp, lin_ki, lin_kd);
  linear_pid_->setLimits(min_linear_vel_, max_linear_vel_, lin_i_limit);

  // Subscriptions & Publishers
  tracking_sub_ = this->create_subscription<target_follower_msgs::msg::TargetTrackingError>(
    "/target/tracking_error", 10,
    std::bind(&FollowerControllerNode::trackingErrorCallback, this, std::placeholders::_1));

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&FollowerControllerNode::laserScanCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  // 50 Hz Control Timer Loop
  double loop_rate = this->get_parameter("controller_frequency").as_double();
  auto period = std::chrono::duration<double>(1.0 / loop_rate);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&FollowerControllerNode::controlLoopCallback, this));

  last_loop_time_ = this->now();
  last_target_time_ = this->now();
  last_scan_time_ = this->now();

  RCLCPP_INFO(this->get_logger(), "Dynamic Target Follower & Safety Controller initialized.");
}

void FollowerControllerNode::declareParameters()
{
  this->declare_parameter<double>("controller_frequency", 50.0);

  // Angular PID Parameters
  this->declare_parameter<double>("angular_pid.kp", 1.8);
  this->declare_parameter<double>("angular_pid.ki", 0.02);
  this->declare_parameter<double>("angular_pid.kd", 0.15);
  this->declare_parameter<double>("angular_pid.integral_limit", 0.5);

  // Linear PID Parameters
  this->declare_parameter<double>("linear_pid.kp", 0.65);
  this->declare_parameter<double>("linear_pid.ki", 0.01);
  this->declare_parameter<double>("linear_pid.kd", 0.08);
  this->declare_parameter<double>("linear_pid.integral_limit", 0.4);

  // Operational limits
  this->declare_parameter<double>("target_following_distance", 1.0);
  this->declare_parameter<double>("max_linear_vel", 0.6);
  this->declare_parameter<double>("min_linear_vel", -0.15);
  this->declare_parameter<double>("max_angular_vel", 1.5);

  // LiDAR Safety reflex
  this->declare_parameter<double>("obstacle_critical_dist", 0.28);
  this->declare_parameter<double>("obstacle_warning_dist", 0.55);
  this->declare_parameter<double>("safety_repulsion_gain", 0.4);
  this->declare_parameter<double>("target_timeout_sec", 1.0);
  this->declare_parameter<double>("search_angular_vel", 0.40);
}

void FollowerControllerNode::loadParameters()
{
  target_following_distance_ = this->get_parameter("target_following_distance").as_double();
  max_linear_vel_ = this->get_parameter("max_linear_vel").as_double();
  min_linear_vel_ = this->get_parameter("min_linear_vel").as_double();
  max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
  obstacle_critical_dist_ = this->get_parameter("obstacle_critical_dist").as_double();
  obstacle_warning_dist_ = this->get_parameter("obstacle_warning_dist").as_double();
  safety_repulsion_gain_ = this->get_parameter("safety_repulsion_gain").as_double();
  target_timeout_sec_ = this->get_parameter("target_timeout_sec").as_double();
  search_angular_vel_ = this->get_parameter("search_angular_vel").as_double();
}

void FollowerControllerNode::trackingErrorCallback(
  const target_follower_msgs::msg::TargetTrackingError::SharedPtr msg)
{
  latest_target_msg_ = *msg;
  has_target_data_ = true;
  last_target_time_ = this->now();
}

void FollowerControllerNode::laserScanCallback(
  const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  latest_scan_msg_ = *msg;
  has_scan_data_ = true;
  last_scan_time_ = this->now();
}

ObstacleSectors FollowerControllerNode::processLaserScan(
  const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
  ObstacleSectors sectors;
  sectors.front_min_dist = scan->range_max;
  sectors.left_min_dist = scan->range_max;
  sectors.right_min_dist = scan->range_max;

  if (scan->ranges.empty()) {
    return sectors;
  }

  double angle = scan->angle_min;
  for (size_t i = 0; i < scan->ranges.size(); ++i, angle += scan->angle_increment) {
    double r = scan->ranges[i];
    // Ignore invalid readings and self-chassis reflections (< 0.15m)
    if (std::isnan(r) || std::isinf(r) || r < 0.15 || r > scan->range_max) {
      continue;
    }

    // Front Sector: [-30 deg, +30 deg]
    if (angle >= -0.5236 && angle <= 0.5236) {
      if (r < sectors.front_min_dist) {
        sectors.front_min_dist = r;
      }
    }
    // Left Sector: [30 deg, 85 deg]
    else if (angle > 0.5236 && angle <= 1.4835) {
      if (r < sectors.left_min_dist) {
        sectors.left_min_dist = r;
      }
    }
    // Right Sector: [-85 deg, -30 deg]
    else if (angle >= -1.4835 && angle < -0.5236) {
      if (r < sectors.right_min_dist) {
        sectors.right_min_dist = r;
      }
    }
  }

  return sectors;
}

void FollowerControllerNode::controlLoopCallback()
{
  auto now = this->now();
  double dt = (now - last_loop_time_).seconds();
  last_loop_time_ = now;

  if (dt <= 0.0 || dt > 0.5) {
    dt = 0.02; // Default 50Hz step if timestamp discontinuity
  }

  geometry_msgs::msg::Twist cmd_vel;
  cmd_vel.linear.x = 0.0;
  cmd_vel.angular.z = 0.0;

  bool target_fresh = has_target_data_ &&
                      latest_target_msg_.target_detected &&
                      ((now - last_target_time_).seconds() < target_timeout_sec_);

  ObstacleSectors obstacles;
  obstacles.front_min_dist = 10.0;
  obstacles.left_min_dist = 10.0;
  obstacles.right_min_dist = 10.0;

  if (has_scan_data_) {
    auto scan_ptr = std::make_shared<sensor_msgs::msg::LaserScan>(latest_scan_msg_);
    obstacles = processLaserScan(scan_ptr);
  }

  // --- STATE MACHINE & CONTROL ARBITRATION ---

  // 1. EMERGENCY SAFETY OVERRIDE (Obstacle dangerously close in front sector)
  if (obstacles.front_min_dist < obstacle_critical_dist_) {
    state_ = TrackingState::EMERGENCY_STOP;

    // Back away if too close to an obstacle to avoid getting pinned
    if (obstacles.front_min_dist < 0.22) {
      cmd_vel.linear.x = -0.12;
    } else {
      cmd_vel.linear.x = 0.0;
    }

    // Steer sharply toward the side with more clearance
    if (obstacles.left_min_dist >= obstacles.right_min_dist) {
      cmd_vel.angular.z = max_angular_vel_ * 0.75; // Turn Left
    } else {
      cmd_vel.angular.z = -max_angular_vel_ * 0.75; // Turn Right
    }

    angular_pid_->reset();
    linear_pid_->reset();

    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1500,
      "CLEARANCE REFLEX: Obstacle at %.2fm. Reversing & Steering to open side.",
      obstacles.front_min_dist);

    cmd_vel_pub_->publish(cmd_vel);
    return;
  }

  // 2. TARGET TRACKING MODE
  if (target_fresh) {
    state_ = TrackingState::TRACKING;

    // Angular Loop
    double angular_error = -latest_target_msg_.x_error;
    double raw_angular_cmd = angular_pid_->calculate(angular_error, dt);

    // Linear Loop
    double current_dist = latest_target_msg_.estimated_distance;
    if (current_dist <= 0.0) {
      current_dist = target_following_distance_;
    }
    double distance_error = current_dist - target_following_distance_;
    double raw_linear_cmd = linear_pid_->calculate(distance_error, dt);

    // Deadbands
    if (std::abs(distance_error) < 0.08) {
      raw_linear_cmd = 0.0;
    }
    if (std::abs(angular_error) < 0.03) {
      raw_angular_cmd = 0.0;
    }

    // Obstacle Avoidance Velocity Scaling & Repulsion
    if (obstacles.front_min_dist < obstacle_warning_dist_) {
      state_ = TrackingState::OBSTACLE_AVOIDANCE;
      double scale = (obstacles.front_min_dist - obstacle_critical_dist_) /
                     (obstacle_warning_dist_ - obstacle_critical_dist_);
      scale = std::clamp(scale, 0.0, 1.0);
      raw_linear_cmd *= scale;

      double repulsion = 0.0;
      if (obstacles.left_min_dist < obstacle_warning_dist_) {
        repulsion -= safety_repulsion_gain_ / (obstacles.left_min_dist + 0.1);
      }
      if (obstacles.right_min_dist < obstacle_warning_dist_) {
        repulsion += safety_repulsion_gain_ / (obstacles.right_min_dist + 0.1);
      }
      raw_angular_cmd += repulsion;
    }

    cmd_vel.linear.x = std::clamp(raw_linear_cmd, min_linear_vel_, max_linear_vel_);
    cmd_vel.angular.z = std::clamp(raw_angular_cmd, -max_angular_vel_, max_angular_vel_);
  }
  // 3. TARGET LOST / SEARCHING MODE
  else {
    state_ = TrackingState::SEARCHING;
    angular_pid_->reset();
    linear_pid_->reset();

    // Rotate toward whichever side has greater clearance
    if (obstacles.left_min_dist >= obstacles.right_min_dist) {
      cmd_vel.angular.z = search_angular_vel_;
    } else {
      cmd_vel.angular.z = -search_angular_vel_;
    }

    // Small forward bias if front is completely clear to avoid spinning statically in corners
    if (obstacles.front_min_dist > 0.8) {
      cmd_vel.linear.x = 0.08;
    } else {
      cmd_vel.linear.x = 0.0;
    }
  }

  cmd_vel_pub_->publish(cmd_vel);
}

}  // namespace target_follower_control

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<target_follower_control::FollowerControllerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
