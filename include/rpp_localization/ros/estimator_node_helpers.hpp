#pragma once

#include <rpp_interfaces/field_routing.hpp>
#include <rpp_interfaces/signal_router.hpp>
#include <rpp_localization/estimation/rpp_support.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <limits>
#include <optional>
#include <string>

namespace rpp_localization::ros_helpers
{
inline bool success(std::uint8_t code)
{return code == rpp_interfaces::contract::CODE_OK || code == rpp_interfaces::contract::CODE_LIMITED;}

inline std::optional<std::uint64_t> timestamp(const builtin_interfaces::msg::Time& value)
{
  if (value.sec < 0 || value.nanosec >= 1'000'000'000) {return {};}
  return static_cast<std::uint64_t>(value.sec) * 1'000'000'000 + value.nanosec;
}
inline std::optional<builtin_interfaces::msg::Time> timestamp(std::uint64_t value)
{
  if (value / 1'000'000'000 > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max())) {return {};}
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(value / 1'000'000'000);
  result.nanosec = static_cast<std::uint32_t>(value % 1'000'000'000);
  return result;
}
inline std::size_t covariance_size(const rpp_interfaces::FieldLayout& layout)
{
  const auto n = layout.tangent_size();
  if (layout.size() == 0 || n == 0) {throw std::invalid_argument("Estimator state and observation layouts must be nonempty");}
  if (n && n > rpp_interfaces::SignalRouter::max_values / n) {
    throw std::invalid_argument("Covariance exceeds prepared buffer capacity");
  }
  return n * n;
}
template<class Values>
inline bool copy(const Values& source, rpp::List<double>& output)
{
  if (source.size() != output.size()) {return false;}
  for (std::size_t index = 0; index < source.size(); ++index) {
    if (!std::isfinite(static_cast<double>(source[index]))) {return false;}
  }
  for (std::size_t index = 0; index < source.size(); ++index) {output[index] = source[index];}
  return true;
}
template<class Value>
Value parameter(rclcpp::Node& node, const std::string& name, const Value& value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<Value>(name, value, descriptor);
}
}  // namespace rpp_localization::ros_helpers
