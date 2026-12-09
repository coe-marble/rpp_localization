#include <rpp_localization/estimation/replay_driver.hpp>
#include <rpp_localization/estimation/shared_estimator.hpp>

#include <stdexcept>
#include <utility>
#include <variant>

namespace rpp_localization::estimation
{
void ReplayDriver::prepare(
  rpp::ConcurrentScriptRuntime & runtime, rpp::RppDataManager & data, bool enabled,
  std::size_t queue_capacity, const std::string & estimator_name)
{
  *this = ReplayDriver{};
  const auto & child = runtime.get_context().get_subcomponent_context("estimator", estimator_name);
  auto instance = child.get_instance<rpp_interfaces::Estimator>();
  if (auto * shared = dynamic_cast<SharedEstimatorBase *>(instance.get())) {
    bind(*shared, std::move(instance), child, runtime, data, enabled, queue_capacity);
    return;
  }
  if (enabled) {
    throw std::invalid_argument(
            "ROS replay requires estimator '" + estimator_name +
            "' to derive from SharedEstimatorBase.");
  }
}

void ReplayDriver::bind(
  SharedEstimatorBase & estimator, std::shared_ptr<rpp_interfaces::Estimator> instance,
  const rpp::SubcomponentContext & child, rpp::ConcurrentScriptRuntime & runtime,
  rpp::RppDataManager & data, bool enabled, std::size_t capacity)
{
  if (enabled && estimator.replay_enabled()) {
    rpp::ComponentRequest request;
    for (const auto & status : runtime.get_subcomponent_statuses("estimator")) {
      if (status.instance_id != child.get_instance_id()) {continue;}
      const auto record = data.load_component_info(status.component);
      if (const auto * component = std::get_if<rpp::ComponentRecord>(&record)) {
        request = {component->folder, component->plugin_name};
      } else {
        request = {status.component, child.get_plugin_name()};
      }
      break;
    }
    if (request.path.empty()) {
      throw std::invalid_argument("Cannot resolve the selected estimator profile for replay");
    }
    estimator.prepare_replica(data, request, capacity);
  }
  keep_alive_ = std::move(instance);
  adopt_ = [&estimator] {return estimator.adopt_replay();};
  service_ = [&estimator](std::size_t limit) {return estimator.service_replay(limit);};
  cancel_ = [&estimator] {estimator.cancel_replay();};
  phase_ = [&estimator] {return estimator.replay_phase();};
  metrics_ = [&estimator] {return estimator.execution_metrics();};
}
}  // namespace rpp_localization::estimation
