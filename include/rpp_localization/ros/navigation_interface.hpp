#pragma once

#include <rpp_localization/estimation/prepared_queue.hpp>
#include <rpp_ros_interfaces/msg/estimator_estimate.hpp>
#include <rpp_ros_interfaces/msg/numeric_port.hpp>
#include <rpp_ros_interfaces/msg/numeric_sample.hpp>
#include <rpp_ros_interfaces/srv/set_pose.hpp>
#include <rpp_interfaces/field_layout.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <rpp_ros2/transform_context.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>

#include <array>
#include <limits>
#include <optional>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rpp_localization
{
class EstimatorScriptNode;

// Optional navigation output/reset facade. Publications run on the executor;
// only prediction_policy() runs on the numerical worker. They share immutable
// routes and exchange commands through their own prepared SPSC queue.
class NavigationInterface
{
public:
  explicit NavigationInterface(EstimatorScriptNode& node);
  void accept_layout();
  std::optional<rpp_ros_interfaces::msg::NumericPort> control_state_port() const;
  bool contributes_to_control_state(const std::vector<std::size_t> & indices) const;
  void reset();  // Management thread, with the worker paused.
  void publish(const rpp_ros_interfaces::msg::EstimatorEstimate& estimate);

private:
  static constexpr std::size_t missing = std::numeric_limits<std::size_t>::max();
  struct Binding
  {
    Binding() {values.fill(missing); tangent.fill(missing);}
    std::array<std::size_t, 15> values, tangent;
    std::optional<std::size_t> quaternion;
    std::uint16_t mask{0};
  };
  struct Control
  {
    std::array<double, 6> values{};
    std::uint64_t time{0};
  };
  Binding bind(const rpp_interfaces::FieldLayout& layout, bool complete) const;
  std::optional<tf2::Transform> transform(const std::string& target, const std::string& source,
    const builtin_interfaces::msg::Time& stamp);
  void set_pose(const geometry_msgs::msg::PoseWithCovarianceStamped& message);
  void control(const geometry_msgs::msg::Twist& message);
  std::uint8_t prediction_policy(std::uint64_t end, std::uint64_t dt,
    const rpp_ros_interfaces::msg::EstimatorEstimate& state,
    rpp::List<double>& input, rpp::List<double>& q);

  EstimatorScriptNode& node_;
  std::string resource_, world_, body_;
  bool two_d_{false};
  Binding state_;
  std::array<bool, 6> control_axes_{};
  std::array<double, 6> acceleration_limits_{}, acceleration_gains_{}, deceleration_limits_{}, deceleration_gains_{};
  std::array<std::size_t, 9> control_route_{};
  estimation::PreparedQueue<Control> controls_;
  Control worker_control_;
  std::uint64_t control_timeout_{0}, last_published_{0};
  bool use_control_{false}, dynamic_noise_{false}, published_{false};
  bool permit_corrected_{false};
  bool publish_control_state_{false};
  std::size_t control_state_dimensions_{2};
  rpp_ros_interfaces::msg::NumericSample control_state_;
  std::optional<rpp_interfaces::FieldLayout> control_state_layout_;
  rclcpp::Publisher<rpp_ros_interfaces::msg::NumericSample>::SharedPtr control_state_publisher_;
  std::shared_ptr<rpp_ros2::TransformContext> transform_context_;
  nav_msgs::msg::Odometry odometry_;
  geometry_msgs::msg::AccelWithCovarianceStamped acceleration_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr acceleration_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transforms_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr control_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr set_pose_subscription_;
  rclcpp::Service<rpp_ros_interfaces::srv::SetPose>::SharedPtr set_pose_service_;
};
}  // namespace rpp_localization
