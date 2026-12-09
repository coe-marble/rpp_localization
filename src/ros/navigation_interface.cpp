#include <rpp_localization/ros/navigation_interface.hpp>
#include <rpp_localization/ros/estimator_node_helpers.hpp>
#include <rpp_localization/ros/estimator_script_node.hpp>
#include <rpp_ros2/measurement_helpers.hpp>
#include <rpp_ros2/script_layout.hpp>

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

namespace rpp_localization
{
namespace h = ros_helpers;
namespace c = rpp_interfaces::contract;
namespace
{
constexpr std::uint16_t pose_mask = 0x003f, twist_mask = 0x0fc0, acceleration_mask = 0x7000;
std::array<double, 15> absent()
{std::array<double, 15> values; values.fill(std::numeric_limits<double>::quiet_NaN()); return values;}
bool orientation(const geometry_msgs::msg::Quaternion& quaternion,
  std::array<double, 15>& values, std::array<double, 4>& raw)
{
  raw = {quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  double norm = 0.0; for (const auto value : raw) {norm += value * value;}
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {return false;}
  tf2::Matrix3x3(tf2::Quaternion(raw[0], raw[1], raw[2], raw[3])).getRPY(values[3], values[4], values[5]);
  return true;
}
int axis(const std::string& name)
{
  const auto suffix = name.substr(name.find_last_of('.') == std::string::npos ? 0 : name.find_last_of('.') + 1);
  if (suffix == "roll" || suffix == "vroll" || suffix == "aroll" || suffix == "wx") {return 0;}
  if (suffix == "pitch" || suffix == "vpitch" || suffix == "apitch" || suffix == "wy") {return 1;}
  if (suffix == "yaw" || suffix == "vyaw" || suffix == "ayaw" || suffix == "wz") {return 2;}
  if (!suffix.empty() && suffix.back() == 'x') {return 0;}
  if (!suffix.empty() && suffix.back() == 'y') {return 1;}
  if (!suffix.empty() && suffix.back() == 'z') {return 2;}
  return -1;
}

}

NavigationInterface::NavigationInterface(EstimatorScriptNode& node) : node_(node)
{
  resource_ = h::parameter<std::string>(node_, "navigation.resource", "base");
  use_control_ = h::parameter(node_, "navigation.use_control", false);
  dynamic_noise_ = h::parameter(node_, "navigation.dynamic_process_noise", false);
  permit_corrected_ = h::parameter(node_, "navigation.permit_corrected_publication", false);
  two_d_ = h::parameter(node_, "navigation.two_d_mode", false);
  publish_control_state_ = h::parameter(node_, "navigation.publish_control_state", false);
  const auto dimensions = h::parameter<std::int64_t>(node_, "navigation.control_state_dimensions", 2);
  if (dimensions != 2 && dimensions != 3) {throw std::invalid_argument("navigation.control_state_dimensions must be 2 or 3");}
  control_state_dimensions_ = static_cast<std::size_t>(dimensions);
  if (publish_control_state_) {
    control_state_publisher_ = node_.create_publisher<rpp_ros_interfaces::msg::NumericSample>("~/navigation/state", rclcpp::QoS(10));
  }
  const auto timeout = h::parameter(node_, "navigation.control_timeout_sec", 0.2);
  if (!std::isfinite(timeout) || timeout < 0 || timeout > 1e9) {throw std::invalid_argument("Invalid navigation.control_timeout_sec");}
  control_timeout_ = static_cast<std::uint64_t>(timeout * 1e9);
  const auto enabled = h::parameter(node_, "navigation.control_config", std::vector<bool>(6, false));
  if (enabled.size() != 6) {
    throw std::invalid_argument("navigation.control_config must contain six flags");
  }
  for (std::size_t index = 0; index < 6; ++index) {
    control_axes_[index] = enabled[index];
  }
  const auto load = [&](const std::string & name, std::array<double, 6> & output) {
      const auto values = h::parameter(node_, "navigation." + name, std::vector<double>(6, 1.0));
      if (values.size() != 6) {throw std::invalid_argument(name + " must contain six values");}
      for (std::size_t index = 0; index < 6; ++index) {
        if (!std::isfinite(values[index]) || values[index] < 0) {
          throw std::invalid_argument(name + " must be finite and nonnegative");
        }
        output[index] = values[index];
      }
    };
  load("acceleration_limits", acceleration_limits_);
  load("acceleration_gains", acceleration_gains_);
  load("deceleration_limits", deceleration_limits_);
  load("deceleration_gains", deceleration_gains_);
  controls_.prepare(16, [] {return Control{};});
  accept_layout();
  transform_context_ = rpp_ros2::acquire_transform_context(node_.adapter_runtime_);
  odometry_publisher_ = node_.create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", rclcpp::QoS(10));
  if (h::parameter(node_, "navigation.publish_acceleration", false)) {
    acceleration_publisher_ = node_.create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>("accel/filtered", rclcpp::QoS(10));
  }
  if (h::parameter(node_, "navigation.publish_tf", false)) {transforms_ = std::make_unique<tf2_ros::TransformBroadcaster>(&node_);}
  if (use_control_) {control_subscription_ = node_.create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10), [this](geometry_msgs::msg::Twist::ConstSharedPtr value) {control(*value);});}
  set_pose_subscription_ = node_.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "set_pose", rclcpp::QoS(1), [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr value) {set_pose(*value);});
  set_pose_service_ = node_.create_service<rpp_ros_interfaces::srv::SetPose>("set_pose",
    [this](rpp_ros_interfaces::srv::SetPose::Request::SharedPtr request, rpp_ros_interfaces::srv::SetPose::Response::SharedPtr) {set_pose(request->pose);});
  if (use_control_ || dynamic_noise_) {
    node_.set_prediction_policy([this](auto time, auto dt, const auto& state, auto& input, auto& q) {
      return prediction_policy(time, dt, state, input, q);
    });
  }
}

NavigationInterface::Binding NavigationInterface::bind(const rpp_interfaces::FieldLayout& layout, bool complete) const
{
  Binding result;
  for (std::size_t index = 0; index < layout.fields().size(); ++index) {
    const auto& field = layout.fields()[index]; const auto range = layout.ranges()[index];
    if (field.resource != resource_) {if (complete) {throw std::invalid_argument("Navigation measurement mixes resources");} continue;}
    int first = field.quantity == c::QUANTITY_LINEAR_POSITION ? 0 : field.quantity == c::QUANTITY_ANGULAR_POSITION ? 3 :
      field.quantity == c::QUANTITY_LINEAR_VELOCITY ? 6 : field.quantity == c::QUANTITY_ANGULAR_VELOCITY ? 9 :
      field.quantity == c::QUANTITY_LINEAR_ACCELERATION ? 12 : -1;
    if (field.quantity == c::QUANTITY_ORIENTATION && field.kind == c::COORDINATE_QUATERNION) {
      if (result.mask & 0x0038) {throw std::invalid_argument("Repeated navigation orientation");}
      result.quaternion = range.offset;
      for (std::size_t component = 0; component < 3; ++component) {result.tangent[3 + component] = range.tangent_offset + component;}
      result.mask |= 0x0038; continue;
    }
    const bool linear = first == 0 || first == 6 || first == 12;
    if (first < 0 || (range.size != 1 && range.size != 3 && !(linear && range.size == 2))) {
      if (complete) {throw std::invalid_argument("Unsupported navigation measurement field");} continue;
    }
    const auto suffix = field.name.substr(field.name.find_last_of('.') == std::string::npos ? 0 : field.name.find_last_of('.') + 1);
    const bool planar_angle = range.size == 1 && ((first == 3 && suffix == "orientation") ||
      (first == 9 && suffix == "angularVelocity"));
    const int start = range.size > 1 ? 0 : planar_angle ? 2 : axis(field.name);
    if (start < 0) {if (complete) {throw std::invalid_argument("Navigation scalar field needs an axis suffix");} continue;}
    for (std::size_t component = 0; component < range.size; ++component) {
      const auto role = static_cast<std::size_t>(first + start) + component;
      if (result.mask & (1u << role)) {throw std::invalid_argument("Repeated navigation coordinate");}
      result.values[role] = range.offset + component; result.tangent[role] = range.tangent_offset + component;
      result.mask |= 1u << role;
    }
  }
  return result;
}

void NavigationInterface::accept_layout()
{
  state_ = bind(node_.state_layout(), false);
  if ((state_.mask & 0x0023) != 0x0023) {throw std::invalid_argument("Navigation output needs at least x/y position and yaw for the selected resource");}
  world_.clear(); body_.clear();
  for (const auto& field : node_.state_layout().fields()) {
    if (field.resource != resource_) {continue;}
    if (field.quantity == c::QUANTITY_LINEAR_POSITION || field.quantity == c::QUANTITY_ANGULAR_POSITION || field.quantity == c::QUANTITY_ORIENTATION) {
      if (!world_.empty() && world_ != field.frameId) {throw std::invalid_argument("Navigation pose fields use different world frames");}
      world_ = field.frameId;
      if (!body_.empty() && body_ != field.childFrameId) {throw std::invalid_argument("Navigation pose fields use different body frames");}
      body_ = field.childFrameId;
    }
  }
  if (world_.empty() || body_.empty() || world_ == body_) {throw std::invalid_argument("Navigation needs distinct nonempty world and body frames");}
  for (const auto& field : node_.state_layout().fields()) {
    if (field.resource == resource_ && (field.quantity == c::QUANTITY_LINEAR_VELOCITY ||
      field.quantity == c::QUANTITY_ANGULAR_VELOCITY || field.quantity == c::QUANTITY_LINEAR_ACCELERATION) && field.frameId != body_) {
      throw std::invalid_argument("Navigation velocity and acceleration must use the body frame");
    }
  }
  if (use_control_) {
    const std::array<const char*, 9> names{"control.ax", "control.ay", "control.az", "control.aroll", "control.apitch",
      "control.ayaw", "control.overrideAx", "control.overrideAy", "control.overrideAz"};
    if (node_.input_layout().size() != 9) {
      throw std::invalid_argument("Navigation control requires the prepared-control input layout");
    }
    for (std::size_t axis = 0; axis < 6; ++axis) {
      if (control_axes_[axis] && state_.values[6 + axis] == missing) {throw std::invalid_argument("Enabled navigation control axis has no measured velocity");}
    }
    for (std::size_t index = 0; index < names.size(); ++index) {
      const auto field = rpp_interfaces::find_field(node_.input_layout(), resource_ + "." + names[index]);
      if (!field || node_.input_layout().ranges()[*field].size != 1) {throw std::invalid_argument("Missing prepared navigation input");}
      const auto& description = node_.input_layout().fields()[*field];
      const auto quantity = index < 3 ? c::QUANTITY_LINEAR_ACCELERATION : index < 6 ? c::QUANTITY_ANGULAR_ACCELERATION : c::QUANTITY_NORMALIZED;
      if (description.kind != c::COORDINATE_EUCLIDEAN || description.quantity != quantity ||
        description.resource != resource_ || description.frameId != body_ || description.childFrameId != body_) {
        throw std::invalid_argument("Prepared navigation input has incompatible units or frames");
      }
      control_route_[index] = node_.input_layout().ranges()[*field].offset;
    }
  }
  if (dynamic_noise_ && (state_.mask & 0x7fff) != 0x7fff) {throw std::invalid_argument("Dynamic navigation noise needs the full navigation coordinate set");}
  if (dynamic_noise_ && !use_control_ && !node_.input_layout().fields().empty()) {
    throw std::invalid_argument("Dynamic navigation noise with external inputs needs an explicit prediction policy");
  }
  odometry_.header.frame_id = world_;
  odometry_.child_frame_id = body_;
  acceleration_.header.frame_id = odometry_.child_frame_id;
  if (publish_control_state_) {
    const auto required_velocity = control_state_dimensions_ == 2 ? 0x08c0 : twist_mask;
    if ((state_.mask & required_velocity) != required_velocity) {
      throw std::invalid_argument("Control projection requires the corresponding body velocities");
    }
    if (control_state_dimensions_ == 3 && (state_.mask & pose_mask) != pose_mask) {
      throw std::invalid_argument("Spatial control projection requires a complete spatial pose");
    }
    const auto linear = static_cast<std::uint32_t>(control_state_dimensions_);
    const auto angular = control_state_dimensions_ == 2 ? 1u : 3u;
    const bool planar = control_state_dimensions_ == 2;
    const rpp_interfaces::FieldLayout layout({
      {resource_ + ".position", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_POSITION, linear, world_, body_, resource_},
      {resource_ + ".orientation", planar ? c::COORDINATE_CONTINUOUS_ANGLE : c::COORDINATE_QUATERNION,
        planar ? c::QUANTITY_ANGULAR_POSITION : c::QUANTITY_ORIENTATION, planar ? 1u : 4u, world_, body_, resource_},
      {resource_ + ".linearVelocity", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_VELOCITY, linear, body_, body_, resource_},
      {resource_ + ".angularVelocity", c::COORDINATE_EUCLIDEAN, c::QUANTITY_ANGULAR_VELOCITY, angular, body_, body_, resource_}});
    if (control_state_layout_ && (control_state_layout_->size() != layout.size() ||
      !rpp_interfaces::validate_required_fields(layout, *control_state_layout_))) {
      throw std::invalid_argument("Cannot redefine the published navigation control interface");
    }
    control_state_layout_ = layout;
    control_state_.interface_name = resource_; control_state_.values.resize(layout.size());
  }
  reset();
}

std::optional<rpp_ros_interfaces::msg::NumericPort>
NavigationInterface::control_state_port() const
{
  if (!control_state_layout_) {return std::nullopt;}
  rpp_ros_interfaces::msg::NumericPort interface;
  interface.id = "/navigation/state/" + resource_;
  interface.name = resource_;
  interface.direction = rpp_ros_interfaces::msg::NumericPort::DIRECTION_OUTPUT;
  interface.role = "state";
  interface.layout = rpp_ros2::describe_numeric_layout<decltype(interface.layout)>(
    *control_state_layout_);
  interface.topic = control_state_publisher_->get_topic_name();
  interface.topic_type = "rpp_ros_interfaces/msg/NumericSample";
  return interface;
}

bool NavigationInterface::contributes_to_control_state(
  const std::vector<std::size_t> & indices) const
{
  const auto contains = [&](std::size_t index) {
    return std::find(indices.begin(), indices.end(), index) != indices.end();
  };
  if (state_.quaternion) {
    for (std::size_t i = 0; i < 4; ++i) {
      if (contains(*state_.quaternion + i)) {return true;}
    }
  }
  for (std::size_t i = 0; i < 12; ++i) {
    if (control_state_dimensions_ == 2 && (i == 2 || i == 8 || i == 9 || i == 10)) {continue;}
    if (contains(state_.values[i])) {return true;}
  }
  return false;
}

void NavigationInterface::reset()
{
  controls_.reset(); worker_control_ = {}; published_ = false; last_published_ = 0;
}

std::optional<tf2::Transform> NavigationInterface::transform(const std::string& target,
  const std::string& source, const builtin_interfaces::msg::Time& stamp)
{
  if (source.empty() || !h::timestamp(stamp)) {return {};}
  if (target == source) {return tf2::Transform::getIdentity();}
  try {
    tf2::Transform result;
    tf2::fromMsg(transform_context_->buffer().lookupTransform(target, source, rclcpp::Time(stamp, RCL_ROS_TIME)).transform, result);
    return result;
  } catch (const tf2::TransformException& error) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Navigation transform unavailable: %s", error.what());
    return {};
  }
}

void NavigationInterface::publish(const rpp_ros_interfaces::msg::EstimatorEstimate& estimate)
{
  const auto stamp = h::timestamp(estimate.stamp); if (!stamp || (published_ && !permit_corrected_ && *stamp <= last_published_)) {return;}
  const auto n = node_.state_layout().tangent_size();
  if (estimate.state.size() != node_.state_layout().size() || estimate.covariance.size() != n * n) {return;}
  auto& pose = odometry_.pose; auto& twist = odometry_.twist;
  pose.pose.position.x = estimate.state[state_.values[0]]; pose.pose.position.y = estimate.state[state_.values[1]];
  pose.pose.position.z = state_.values[2] == missing ? 0.0 : estimate.state[state_.values[2]];
  if (state_.quaternion) {
    const auto offset = *state_.quaternion;
    pose.pose.orientation.x = estimate.state[offset]; pose.pose.orientation.y = estimate.state[offset + 1];
    pose.pose.orientation.z = estimate.state[offset + 2]; pose.pose.orientation.w = estimate.state[offset + 3];
  } else {
    tf2::Quaternion quaternion;
    quaternion.setRPY(state_.values[3] == missing ? 0.0 : estimate.state[state_.values[3]],
      state_.values[4] == missing ? 0.0 : estimate.state[state_.values[4]], estimate.state[state_.values[5]]);
    pose.pose.orientation.x = quaternion.x(); pose.pose.orientation.y = quaternion.y();
    pose.pose.orientation.z = quaternion.z(); pose.pose.orientation.w = quaternion.w();
  }
  std::array<double*, 6> velocity{&twist.twist.linear.x, &twist.twist.linear.y, &twist.twist.linear.z,
    &twist.twist.angular.x, &twist.twist.angular.y, &twist.twist.angular.z};
  for (std::size_t axis = 0; axis < 6; ++axis) {*velocity[axis] = state_.values[6 + axis] == missing ? 0.0 : estimate.state[state_.values[6 + axis]];}
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      const auto pose_row = state_.tangent[row], pose_column = state_.tangent[column];
      pose.covariance[row * 6 + column] = pose_row == missing || pose_column == missing ?
        (row == column ? (two_d_ ? 1e-6 : 1e6) : 0.0) : estimate.covariance[pose_row * n + pose_column];
      const auto r = state_.tangent[6 + row], k = state_.tangent[6 + column];
      twist.covariance[row * 6 + column] = r == missing || k == missing ? (row == column ? 1e6 : 0.0) : estimate.covariance[r * n + k];
    }
  }
  odometry_.header.stamp = estimate.stamp; odometry_publisher_->publish(odometry_);
  if (publish_control_state_) {
    control_state_.stamp = estimate.stamp;
    if (control_state_dimensions_ == 2) {
      double roll, pitch, yaw;
      const auto& q = pose.pose.orientation;
      tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
      const std::array<double, 6> values{pose.pose.position.x, pose.pose.position.y, yaw,
        twist.twist.linear.x, twist.twist.linear.y, twist.twist.angular.z};
      std::copy(values.begin(), values.end(), control_state_.values.begin());
    } else {
      const auto& q = pose.pose.orientation;
      const std::array<double, 13> values{pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
        q.x, q.y, q.z, q.w, twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z,
        twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z};
      std::copy(values.begin(), values.end(), control_state_.values.begin());
    }
    control_state_publisher_->publish(control_state_);
  }
  if (transforms_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry_.header; transform.child_frame_id = odometry_.child_frame_id;
    transform.transform.translation.x = pose.pose.position.x; transform.transform.translation.y = pose.pose.position.y;
    transform.transform.translation.z = pose.pose.position.z; transform.transform.rotation = pose.pose.orientation;
    transforms_->sendTransform(transform);
  }
  if (acceleration_publisher_ && (state_.mask & acceleration_mask) == acceleration_mask) {
    acceleration_.header.stamp = estimate.stamp;
    acceleration_.accel.accel.linear.x = estimate.state[state_.values[12]];
    acceleration_.accel.accel.linear.y = estimate.state[state_.values[13]];
    acceleration_.accel.accel.linear.z = estimate.state[state_.values[14]];
    acceleration_.accel.covariance.fill(0.0);
    for (std::size_t row = 0; row < 3; ++row) {
      for (std::size_t column = 0; column < 3; ++column) {
        acceleration_.accel.covariance[row * 6 + column] = estimate.covariance[state_.tangent[12 + row] * n + state_.tangent[12 + column]];
      }
    }
    for (std::size_t axis = 3; axis < 6; ++axis) {acceleration_.accel.covariance[axis * 6 + axis] = 1e6;}
    acceleration_publisher_->publish(acceleration_);
  }
  published_ = true; last_published_ = *stamp;
}

void NavigationInterface::control(const geometry_msgs::msg::Twist& message)
{
  const auto time = node_.now().nanoseconds(); if (time < 0) {return;}
  Control command; command.time = static_cast<std::uint64_t>(time);
  command.values = {message.linear.x, message.linear.y, message.linear.z, message.angular.x, message.angular.y, message.angular.z};
  for (const auto value : command.values) {if (!std::isfinite(value)) {return;}}
  if (auto* output = controls_.write()) {*output = command; controls_.commit();}
}

void NavigationInterface::set_pose(const geometry_msgs::msg::PoseWithCovarianceStamped& message)
{
  EstimatorScriptNode::ManagementPause pause(node_);
  if (!node_.configured_) {node_.status(c::CODE_NOT_READY); return;}
  const auto frame = transform(odometry_.header.frame_id, message.header.frame_id, message.header.stamp); if (!frame) {return;}
  auto values = absent(); std::array<double, 4> quaternion{};
  if (!orientation(message.pose.pose.orientation, values, quaternion)) {node_.status(c::CODE_INVALID_INPUT, "Set-pose orientation must be a unit quaternion"); return;}
  const auto q = frame->getRotation() * tf2::Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
  const auto position = *frame * tf2::Vector3(message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z);
  values[0] = position.x(); values[1] = position.y(); values[2] = position.z();
  geometry_msgs::msg::Quaternion q_message; q_message.x = q.x(); q_message.y = q.y(); q_message.z = q.z(); q_message.w = q.w();
  orientation(q_message, values, quaternion);
  rpp_ros_interfaces::srv::ResetEstimate::Request request;
  request.stamp = message.header.stamp;
  const auto stamp = h::timestamp(request.stamp);
  if (stamp && *stamp == 0) {request.stamp = node_.now();}
  request.state.resize(node_.initial_state_.size()); request.covariance.resize(node_.initial_covariance_.size());
  for (std::size_t index = 0; index < request.state.size(); ++index) {request.state[index] = node_.initial_state_[index];}
  for (std::size_t index = 0; index < request.covariance.size(); ++index) {request.covariance[index] = node_.initial_covariance_[index];}
  for (std::size_t role = 0; role < 6; ++role) {
    if (state_.values[role] != missing) {request.state[state_.values[role]] = values[role];}
  }
  if (state_.quaternion) {
    if (two_d_) {
      tf2::Quaternion planar; planar.setRPY(0.0, 0.0, values[5]);
      quaternion = {planar.x(), planar.y(), planar.z(), planar.w()};
    }
    for (std::size_t axis = 0; axis < 4; ++axis) {request.state[*state_.quaternion + axis] = quaternion[axis];}
  }
  const auto covariance = tf2::transformCovariance(message.pose.covariance, *frame);
  const auto n = node_.state_layout().tangent_size();
  for (std::size_t role = 0; role < 6; ++role) {
    if (state_.tangent[role] == missing) {continue;}
    for (std::size_t other = 0; other < n; ++other) {
      request.covariance[state_.tangent[role] * n + other] = 0.0; request.covariance[other * n + state_.tangent[role]] = 0.0;
    }}
  for (std::size_t row = 0; row < 6; ++row) {for (std::size_t column = 0; column < 6; ++column) {
      if (state_.tangent[row] == missing || state_.tangent[column] == missing) {continue;}
      const auto value = covariance[row * 6 + column];
      request.covariance[state_.tangent[row] * n + state_.tangent[column]] = row == column ?
        rpp_ros2::ros_helpers::normalize_measurement_variance(value) : value;
    }}
  if (two_d_) {
    constexpr std::array<std::size_t, 7> constrained{2, 3, 4, 8, 9, 10, 14};
    for (const auto role : constrained) {
      if (state_.values[role] != missing) {request.state[state_.values[role]] = 0.0;}
      if (state_.tangent[role] == missing) {continue;}
      for (std::size_t other = 0; other < n; ++other) {
        request.covariance[state_.tangent[role] * n + other] = 0.0; request.covariance[other * n + state_.tangent[role]] = 0.0;
      }
      request.covariance[state_.tangent[role] * n + state_.tangent[role]] = 1e-6;
    }
  }
  request.activate = node_.estimator_active();
  rpp_ros_interfaces::srv::ResetEstimate::Response response;
  node_.reset(request, response, true);
}

std::uint8_t NavigationInterface::prediction_policy(std::uint64_t end, std::uint64_t dt,
  const rpp_ros_interfaces::msg::EstimatorEstimate& state, rpp::List<double>& input, rpp::List<double>& q)
{
  for (std::size_t count = 0; count < 16; ++count) {
    const auto* command = controls_.front(); if (!command) {break;}
    worker_control_ = *command; controls_.pop();
  }
  const double seconds = static_cast<double>(dt) * 1e-9;
  std::array<double, 6> effective{};
  if (use_control_) {
    const bool timed_out = worker_control_.time > end || end - worker_control_.time >= control_timeout_;
    for (std::size_t index = 0; index < 6; ++index) {
      if (control_axes_[index]) {
        const auto velocity = state.state[state_.values[6 + index]];
        const auto target = timed_out ? 0.0 : worker_control_.values[index];
        const auto error = target - velocity;
        const bool same_sign = std::abs(error) <= std::abs(target) + 0.01;
        const bool decelerating = std::abs(same_sign ? target : 0.0) < std::abs(velocity);
        const auto gain = decelerating ? deceleration_gains_[index] : acceleration_gains_[index];
        const auto limit = decelerating ? deceleration_limits_[index] : acceleration_limits_[index];
        effective[index] = std::clamp(gain * error, -limit, limit);
      }
      input[control_route_[index]] = effective[index];
    }
    for (std::size_t axis = 0; axis < 3; ++axis) {input[control_route_[6 + axis]] = control_axes_[axis] ? 1.0 : 0.0;}
  }
  if (dynamic_noise_) {
    double speed_squared = 0.0;
    for (std::size_t axis = 0; axis < 6; ++axis) {
      const double acceleration = axis < 3 ? (use_control_ && control_axes_[axis] ? effective[axis] :
        state.state[state_.values[12 + axis]]) : effective[axis];
      const double velocity = state.state[state_.values[6 + axis]] + seconds * acceleration;
      speed_squared += velocity * velocity;
    }
    const auto n = node_.state_layout().tangent_size(); const auto speed = std::sqrt(speed_squared);
    // Apply S Q S^T, including pose/velocity cross terms, to preserve PSD.
    for (std::size_t pose = 0; pose < 6; ++pose) {
      for (std::size_t other = 0; other < n; ++other) {
        const auto row = state_.tangent[pose] * n + other; q[row] = static_cast<double>(q[row]) * speed;
      }
    }
    for (std::size_t pose = 0; pose < 6; ++pose) {
      for (std::size_t other = 0; other < n; ++other) {
        const auto column = other * n + state_.tangent[pose]; q[column] = static_cast<double>(q[column]) * speed;
      }
    }
  }
  return c::CODE_OK;
}
}  // namespace rpp_localization
