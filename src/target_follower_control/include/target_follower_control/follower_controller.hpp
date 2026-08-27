#ifndef TARGET_FOLLOWER_CONTROL__FOLLOWER_CONTROLLER_HPP_
#define TARGET_FOLLOWER_CONTROL__FOLLOWER_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "target_follower_msgs/msg/target_tracking_error.hpp"
#include "target_follower_control/pid_controller.hpp"

namespace target_follower_control
{

enum class TrackingState
{
  SEARCHING,
  TRACKING,
  OBSTACLE_AVOIDANCE,
  EMERGENCY_STOP
};

struct ObstacleSectors
{
  double front_min_dist;
  double left_min_dist;
  double right_min_dist;
};

class FollowerControllerNode : public rclcpp::Node
{
public:
  explicit FollowerControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  virtual ~FollowerControllerNode() = default;

private:
  // Callback Handlers
  void trackingErrorCallback(const target_follower_msgs::msg::TargetTrackingError::SharedPtr msg);
  void laserScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void controlLoopCallback();

  // Helper Methods
  ObstacleSectors processLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr scan);
  void declareParameters();
  void loadParameters();

  // Subscriptions & Publishers
  rclcpp::Subscription<target_follower_msgs::msg::TargetTrackingError>::SharedPtr tracking_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // State and Sensor Data
  TrackingState state_;
  target_follower_msgs::msg::TargetTrackingError latest_target_msg_;
  sensor_msgs::msg::LaserScan latest_scan_msg_;
  rclcpp::Time last_target_time_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time last_loop_time_;
  bool has_target_data_;
  bool has_scan_data_;

  // Controllers
  std::unique_ptr<PIDController> angular_pid_;
  std::unique_ptr<PIDController> linear_pid_;

  // Parameters
  double target_following_distance_; // Desired distance in meters (e.g. 1.2 m)
  double max_linear_vel_;            // Max forward velocity (m/s)
  double min_linear_vel_;            // Min linear velocity (m/s)
  double max_angular_vel_;           // Max angular velocity (rad/s)
  
  // LiDAR Safety Reflex Parameters
  double obstacle_critical_dist_;    // Emergency stop distance (e.g. 0.40 m)
  double obstacle_warning_dist_;     // Obstacle avoidance slowdown threshold (e.g. 0.85 m)
  double safety_repulsion_gain_;     // Repulsive steering gain away from obstacles
  double target_timeout_sec_;        // Time before switching to SEARCHING state
  double search_angular_vel_;        // Rotation speed when searching
};

}  // namespace target_follower_control

#endif  // TARGET_FOLLOWER_CONTROL__FOLLOWER_CONTROLLER_HPP_
