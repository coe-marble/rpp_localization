#include <rpp_localization/ros/estimator_script_node.hpp>
#include <rpp_localization/ros/navigation_interface.hpp>
#include <rpp_interfaces/field_routing.hpp>
#include <rpp_plugin_types/rpp_interfaces/Estimator.hpp>
#include <rpp_plugin_types/rpp_interfaces/Model.hpp>
#include <rpp_plugin_types/rpp_interfaces/SignalSource.hpp>
#include <rpp_ros2/ros_source_endpoint.hpp>
#include <rpp_ros2/script_graph.hpp>
#include <rpp_ros_interfaces/msg/numeric_field.hpp>

#include <algorithm>
#include <exception>
#include <map>
#include <utility>

namespace rpp_localization
{
namespace messages = rpp_ros_interfaces::msg;

void EstimatorScriptNode::publish_layout() try
{
  using Port = messages::NumericPort;
  using Writer = rpp_ros2::ScriptGraphWriter<messages::ScriptGraph>;
  messages::ScriptGraph description;
  description.source = layout_source_;
  description.revision = revision_;
  Writer graph(description);
  if (benchmark_publisher_) {
    auto & port = graph.port(
      "", runtime_metrics_name_, runtime_metrics_name_, Port::DIRECTION_OUTPUT, {},
      benchmark_publisher_->get_topic_name(), "rpp_ros_interfaces/msg/NumericSample");
    port.role = "Runtime metrics";
    for (auto & name : BenchmarkTiming::field_names()) {
      auto & field = port.layout.fields.emplace_back();
      field.name = std::move(name);
      field.coordinate_kind = messages::NumericField::COORDINATE_EUCLIDEAN;
      field.offset = port.layout.value_count++;
      field.width = 1;
    }
  }
  const auto & context = runtime_->get_context();
  const auto put = [&](const std::string & owner, const std::string & name,
    std::uint8_t direction, const auto & fields, const std::string & role)
    {
      graph.port(owner, name, name, direction, rpp_interfaces::FieldLayout(fields)).role = role;
    };
  std::map<std::string, rpp_interfaces::FieldLayout> estimates, inputs;
  rpp_ros2::add_script_components(description, context,
    [&](const rpp::SubcomponentContext & child, const messages::ScriptComponent & entry) {
      const auto state = child.get_state();
      if (state != rpp::LifecycleState::INACTIVE && state != rpp::LifecycleState::ACTIVE) {return;}
      if (child.get_plugin_type() == "rpp_interfaces::Model") {
        const auto model = child.get_instance<rpp_interfaces::Model>()->getDesc().as_struct();
        put(entry.id, "state", Port::DIRECTION_INPUT, model.state.fields, "state");
        if (!model.inputs.fields.empty()) {
          put(entry.id, "input", Port::DIRECTION_INPUT, model.inputs.fields, "prediction_input");
        }
        put(entry.id, "prediction", Port::DIRECTION_OUTPUT, model.prediction.fields, "prediction");
        put(entry.id, "observation", Port::DIRECTION_OUTPUT, model.observations.fields,
          "observation");
      } else if (child.get_plugin_type() == "rpp_interfaces::Estimator") {
        const auto estimator_plugin = child.get_instance<rpp_interfaces::Estimator>();
        const auto estimator = estimator_plugin->getDesc().as_struct();
        put(entry.id, "estimate", Port::DIRECTION_OUTPUT, estimator.state.fields, "state");
        if (!estimator.inputs.fields.empty()) {
          put(entry.id, "input", Port::DIRECTION_INPUT, estimator.inputs.fields,
            "prediction_input");
        }
        for (std::size_t index = 0; index < estimator.measurements.size(); ++index) {
          put(entry.id, "measurement_" + std::to_string(index), Port::DIRECTION_INPUT,
            estimator.measurements[index].fields, "measurement");
        }
        if (std::find(estimator_instance_ids_.begin(), estimator_instance_ids_.end(),
          child.get_instance_id()) != estimator_instance_ids_.end())
        {
          estimates.emplace(entry.id, rpp_interfaces::FieldLayout(estimator.state.fields));
          inputs.emplace(entry.id, rpp_interfaces::FieldLayout(estimator.inputs.fields));
        }
      } else if (child.get_plugin_type() == "rpp_interfaces::SignalSource") {
        const auto source = child.get_instance<rpp_interfaces::SignalSource>();
        put(entry.id, "sample", Port::DIRECTION_OUTPUT, source->getDesc().as_struct().fields,
          "measurement");
        if (const auto endpoint = std::dynamic_pointer_cast<rpp_ros2::RosSourceEndpoint>(source)) {
          const auto topic = endpoint->source_topic();
          if (!topic.empty()) {
            graph.port(entry.id, "ros", "ROS message", Port::DIRECTION_INPUT);
            const auto type = endpoint->source_topic_type();
            const auto key = "ros_input" + topic + ":" + type;
            const auto id = Writer::id("", key);
            if (!graph.has_port(id)) {
              graph.port("", key, topic, Port::DIRECTION_INPUT, {}, topic, type);
            }
            graph.bind(id, Writer::id(entry.id, "ros"));
          }
        }
      }
    });

  if (!estimates.empty()) {
    const auto & input = input_layout();
    const auto & state = state_layout();
    graph.port("", "estimate", "estimate", Port::DIRECTION_OUTPUT, state,
      estimate_publisher_->get_topic_name(),
        "rpp_ros_interfaces/msg/EstimatorEstimate").role = "state";
    if (input.size()) {
      graph.port("", "input", "input", Port::DIRECTION_INPUT, input,
        input_subscription_->get_topic_name(),
          "rpp_ros_interfaces/msg/EstimatorInput").role = "prediction_input";
      for (const auto & [owner, fields] : inputs) {
        if (fields.size()) {
          graph.bind(Writer::id("", "input"), Writer::id(owner, "input"), {},
            rpp_interfaces::field_route(input, fields));
        }
      }
    }
    const auto state_indices = rpp_interfaces::field_route(state, state);
    for (const auto & [owner, fields] : estimates) {
      graph.bind_shared(Writer::id(owner, "estimate"), rpp_interfaces::field_route(state, fields),
        Writer::id("", "estimate"), state_indices);
    }
    for (const auto & binding : measurement_sources_) {
      const auto source = rpp_ros2::layout_component_id("signal_source", binding.name);
      if (binding.input) {
        for (const auto & [owner, fields] : inputs) {
          // A source that feeds part of the input is bound without a field route.
          if (fields.size()) {
            graph.bind(Writer::id(source, "sample"), Writer::id(owner, "input"), {},
              rpp_interfaces::validate_required_fields(binding.layout, fields) ?
              rpp_interfaces::field_route(binding.layout, fields) : std::vector<std::size_t>{});
          }
        }
      }
      for (const auto & target : binding.targets) {
        const auto [name, port] = estimator_measurement_port(target.port);
        const auto estimator = rpp_ros2::layout_component_id("estimator", name);
        graph.bind(Writer::id(source, "sample"),
          Writer::id(estimator, "measurement_" + std::to_string(port)), {}, target.value_route);
      }
    }
    for (const auto & route : state_routes_) {
      const auto & name = route.message.interface_name;
      const auto key = "state/" + name;
      graph.port("", key, name, Port::DIRECTION_OUTPUT, state_interface_definitions_.at(name),
        state_publisher_->get_topic_name(), "rpp_ros_interfaces/msg/NumericSample").role = "state";
      for (const auto & [owner, fields] : estimates) {
        graph.bind_shared(Writer::id(owner, "estimate"), rpp_interfaces::field_route(state, fields),
          Writer::id("", key), route.indices);
      }
    }
    if (navigation_) {
      if (auto projection = navigation_->control_state_port()) {
        const auto id = projection->id;
        description.ports.push_back(std::move(*projection));
        for (const auto & [owner, fields] : estimates) {
          if (const auto indices = rpp_interfaces::field_route(state, fields);
            navigation_->contributes_to_control_state(indices))
          {
            graph.bind(Writer::id(owner, "estimate"), id);
          }
        }
      }
    }
  }
  layout_publisher_->publish(description);
  layout_dirty_ = false;
} catch (const std::exception & error) {
  layout_dirty_ = false;
  RCLCPP_WARN(get_logger(), "Could not publish ScriptGraph: %s", error.what());
}
}  // namespace rpp_localization
