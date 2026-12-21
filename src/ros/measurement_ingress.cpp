#include <rpp_localization/ros/estimator_script_node.hpp>
#include <rpp_localization/ros/estimator_node_helpers.hpp>
#include <rpp_plugin_types/rpp_interfaces/SignalSource.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rpp_localization
{
namespace c = rpp_interfaces::contract;
namespace h = ros_helpers;
constexpr auto unused_input = std::numeric_limits<std::size_t>::max();

void EstimatorScriptNode::prepare_measurement_sources(bool activate)
{
  measurement_sources_.clear();
  clear_source_measurements();
  measurement_sources_dirty_ = false;
  const auto slots = runtime_->get_context().list_subcomponents();
  if (std::find(slots.begin(), slots.end(), "signal_source") == slots.end()) {return;}
  for (const auto& component : runtime_->get_subcomponent_statuses("signal_source")) {
    if (component.state != rpp::LifecycleState::INACTIVE && component.state != rpp::LifecycleState::ACTIVE) {continue;}
    const auto& child = runtime_->get_context().get_subcomponent_context("signal_source", component.name);
    auto source = child.get_instance<rpp_interfaces::SignalSource>();
    MeasurementSourceBinding binding;
    binding.name = component.name;
    binding.instance_id = component.instance_id;
    binding.layout = rpp_interfaces::FieldLayout(source->getDesc().as_struct().fields);
    if (binding.layout.fields().empty()) {continue;}  // A disabled topic has no route.
    if (std::find(input_sources_.begin(), input_sources_.end(), binding.name) != input_sources_.end()) {
      const auto & input = input_layout();
      // A source may provide part of the input, for example one IMU channel.
      binding.input_route.clear();
      for (const auto & field : input.fields()) {
        const auto source = rpp_interfaces::find_field(binding.layout, field.name);
        binding.input_route.push_back(source ? *source : unused_input);
      }
      if (std::all_of(binding.input_route.begin(), binding.input_route.end(),
        [](auto index) {return index == unused_input;}))
      {
        RCLCPP_ERROR(get_logger(), "Input source '%s' provides no estimator input field", binding.name.c_str());
        continue;
      }
      binding.input = true;
      measurement_sources_.push_back(std::move(binding));
      if (activate && !child.is_active()) {
        runtime_->activate_component("signal_source", component.name).require_success("Activate input source");
      }
      continue;
    }
    const auto& layouts = measurement_layouts();
    for (std::size_t port = 0; port < layouts.size(); ++port) {
      const auto & destination = layouts[port];
      if (destination.size() != binding.layout.size() ||
        destination.tangent_size() != binding.layout.tangent_size() ||
        !rpp_interfaces::validate_required_fields(binding.layout, destination))
      {
        continue;
      }
      auto & target = binding.targets.emplace_back();
      target.port = static_cast<std::uint32_t>(port);
      target.value_route = rpp_interfaces::field_route(binding.layout, destination);
      std::vector<std::size_t> tangent_route;
      for (const auto & field : destination.fields()) {
        const auto source_field = rpp_interfaces::find_field(binding.layout, field.name).value();
        const auto range = binding.layout.ranges()[source_field];
        for (std::size_t axis = 0; axis < range.tangent_size; ++axis) {
          tangent_route.push_back(range.tangent_offset + axis);
        }
      }
      const auto width = tangent_route.size();
      for (const auto row : tangent_route) {
        for (const auto column : tangent_route) {
          target.covariance_route.push_back(row * width + column);
        }
      }
    }
    if (binding.targets.empty()) {
      RCLCPP_ERROR(get_logger(), "Measurement source '%s' has no compatible estimator port", binding.name.c_str());
      continue;
    }
    measurement_sources_.push_back(std::move(binding));
    if (activate && !child.is_active()) {
      runtime_->activate_component("signal_source", component.name).require_success("Activate measurement source");
    }
  }
}

void EstimatorScriptNode::clear_source_measurements()
{
  pending_measurements_.erase(std::remove_if(pending_measurements_.begin(), pending_measurements_.end(),
    [](const auto& sample) {return sample.source.has_value();}), pending_measurements_.end());
}

void EstimatorScriptNode::retain_measurement(PendingMeasurement sample)
{
  const auto position = std::upper_bound(pending_measurements_.begin(), pending_measurements_.end(), sample.time,
    [](auto stamp, const auto& pending) {return stamp < pending.time;});
  pending_measurements_.insert(position, std::move(sample));
}

std::uint8_t EstimatorScriptNode::retain_future_measurement(std::uint32_t port,
  const std::vector<double>& values, const std::vector<double>& covariance, std::uint64_t time)
{
  if (pending_measurements_.size() == queue_capacity_) {return c::CODE_BUDGET_EXCEEDED;}
  // The vector API borrows caller storage, so a deferred call needs an owned
  // snapshot. Native sources already provide retained views without this copy.
  rpp::List<double> retained_values(values.size()), retained_covariance(covariance.size());
  for (std::size_t index = 0; index < values.size(); ++index) {retained_values[index] = values[index];}
  for (std::size_t index = 0; index < covariance.size(); ++index) {
    if (!std::isfinite(covariance[index])) {return c::CODE_INVALID_INPUT;}
    retained_covariance[index] = covariance[index];
  }
  retain_measurement({std::nullopt, static_cast<rpp::ListConst<double>>(retained_values),
    static_cast<rpp::ListConst<double>>(retained_covariance), time, port});
  return c::CODE_OK;
}

void EstimatorScriptNode::poll_measurements()
{
  // Transport/RPC reads run on the ROS executor, never on the estimator worker.
  // The regular node tick drains due measurements in timestamp order. Future
  // samples stay queued, preserving acquisition time without another timer.
  for (std::size_t index = 0; index < measurement_sources_.size(); ++index) {
    const auto& binding = measurement_sources_[index];
    auto source = runtime_->get_context().get_active_component<rpp_interfaces::SignalSource>(
      "signal_source", binding.name, binding.instance_id);
    if (!source) {continue;}
    for (std::size_t read = 0; read < queue_capacity_; ++read) {
      if (pending_measurements_.size() == queue_capacity_) {break;}
      auto [values, covariance, stamp, code] = source->read();
      if (code == c::CODE_NOT_READY || code == c::CODE_BUDGET_EXCEEDED) {break;}
      if (code != c::CODE_OK) {status(code, "Measurement source '" + binding.name + "' rejected its sample"); break;}
      if (!configured_ || !enabled_) {continue;}
      const auto width = binding.layout.tangent_size();
      if (values.size() != binding.layout.size() || covariance.size() != width * width ||
        !binding.layout.valid_row(values)) {
        status(c::CODE_INVALID_INPUT, "Invalid measurement source sample: " + binding.name); continue;
      }
      retain_measurement({index, std::move(values), std::move(covariance), stamp});
    }
  }
  if (!configured_ || !enabled_) {pending_measurements_.clear(); return;}
  // Read the clock after transport calls: RPC reads can outlast a ROS clock tick.
  const auto current = now().nanoseconds();
  if (current < 0) {
    pending_measurements_.clear();
    status(c::CODE_INVALID_INPUT, "Negative ROS time");
    return;
  }
  const auto time = static_cast<std::uint64_t>(current);
  auto consumed = pending_measurements_.begin();
  for (; consumed != pending_measurements_.end() && consumed->time <= time; ++consumed) {
    const auto code = submit_pending_measurement(*consumed);
    if (code == c::CODE_BUDGET_EXCEEDED) {break;}  // Keep the sample until the worker frees capacity.
    if (!h::success(code)) {status(code, "Pending measurement was not queued");}
  }
  pending_measurements_.erase(pending_measurements_.begin(), consumed);
}

std::uint8_t EstimatorScriptNode::submit_pending_measurement(PendingMeasurement& sample)
{
  if (!sample.source) {return submit_measurement_target(sample, nullptr);}
  auto & binding = measurement_sources_[*sample.source];
  if (binding.input) {return submit_source_input(sample, binding);}
  for (; sample.next_target < binding.targets.size(); ++sample.next_target) {
    const auto code = submit_measurement_target(sample, &binding.targets[sample.next_target]);
    if (code == c::CODE_BUDGET_EXCEEDED) {return code;}
    if (!h::success(code)) {status(code, "Measurement source '" + binding.name + "' was rejected");}
  }
  return c::CODE_OK;
}

std::uint8_t EstimatorScriptNode::submit_measurement_target(const PendingMeasurement& sample,
  const MeasurementSourceBinding::Target* target)
{
  const auto port_index = target ? target->port : sample.port;
  // Shape and coordinate validity were checked at ingress. Native covariance
  // is validated while copying; generic owned snapshots were already validated.
  const auto copy_sample = [&](auto& values, auto& covariance) {
    for (std::size_t index = 0; index < sample.values.size(); ++index) {
      values[index] = sample.values[target ? target->value_route[index] : index];
    }
    for (std::size_t index = 0; index < sample.covariance.size(); ++index) {
      const auto value = sample.covariance[target ? target->covariance_route[index] : index];
      if (target && !std::isfinite(value)) {return false;}
      covariance[index] = value;
    }
    return true;
  };
  if (!initialized_) {
    ManagementPause pause(*this);
    if (!estimator_active()) {return c::CODE_NOT_READY;}
    auto& port = ports_[port_index];
    if (!copy_sample(port.values, port.covariance)) {return c::CODE_INVALID_INPUT;}
    const auto code = begin(sample.time, port_index);
    if (!h::success(code)) {return code;}
    if (code == c::CODE_LIMITED) {return c::CODE_OK;}
  }
  auto* event = incoming_.write();
  if (!event) {return c::CODE_BUDGET_EXCEEDED;}
  // Copy directly into worker-owned storage, without staging vectors or a
  // second timestamp/layout validation through the public ROS ingress API.
  if (!copy_sample(event->values, event->covariance)) {return c::CODE_INVALID_INPUT;}
  event->kind = EventKind::Measurement;
  event->index = port_index;
  event->epoch = epoch_;
  event->time = sample.time;
  event->dt = event->input_dt = 0;
  event->width = sample.values.size();
  event->square = sample.covariance.size();
  commit_event(*event);
  return c::CODE_OK;
}

std::uint8_t EstimatorScriptNode::submit_source_input(const PendingMeasurement& sample,
  MeasurementSourceBinding& binding)
{
  if (sample.time < epoch_start_) {return c::CODE_STALE_INPUT;}
  auto* event = incoming_.write();
  if (!event) {return c::CODE_BUDGET_EXCEEDED;}
  const auto & ranges = binding.layout.ranges();
  std::size_t column = 0;
  for (const auto field : binding.input_route) {
    const auto width = field == unused_input ? input_layout().ranges()[column].size : ranges[field].size;
    for (std::size_t axis = 0; axis < width; ++axis) {
      event->values[input_layout().ranges()[column].offset + axis] = field == unused_input ?
        std::numeric_limits<double>::quiet_NaN() : sample.values[ranges[field].offset + axis];
    }
    ++column;
  }
  // Sample spacing of this source; zero for its first sample.
  const auto input_dt = binding.last_input && sample.time > binding.last_input ? sample.time - binding.last_input : 0;
  binding.last_input = sample.time;
  event->kind = EventKind::Input;
  event->index = 0;
  event->epoch = epoch_;
  event->time = sample.time;
  event->dt = 0;
  event->input_dt = input_dt;
  event->width = input_layout().size();
  event->square = 0;
  commit_event(*event);
  return c::CODE_OK;
}

void EstimatorScriptNode::reset_measurement_sources()
{
  pending_measurements_.clear();
  std::vector<std::string> active;
  for (const auto& binding : measurement_sources_) {
    const auto& child = runtime_->get_context().get_subcomponent_context("signal_source", binding.name);
    if (child.is_active()) {active.push_back(binding.name);}
  }
  for (const auto& name : active) {runtime_->deactivate_component("signal_source", name).require_success("Reset measurement source");}
  for (const auto& name : active) {runtime_->activate_component("signal_source", name).require_success("Restart measurement source");}
}
}  // namespace rpp_localization
