#pragma once

#include <rpp_cpp/runtime_fwd.hpp>
#include <rpp_localization/estimation/async_replay.hpp>
#include <rpp_localization/estimation/execution_metrics.hpp>

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rpp
{
class RppDataManager;
}

namespace rpp_interfaces
{
class Estimator;
}

namespace rpp_localization::estimation
{
class SharedEstimatorBase;

// Cold native binding for an execution owner. Scripts use only Estimator;
// benchmark-policy selection stays within the estimator layer. The execution
// owner quiesces worker and replay callbacks before prepare/cancel/metrics.
class ReplayDriver
{
public:
  void prepare(
    rpp::ConcurrentScriptRuntime & runtime, rpp::RppDataManager & data, bool enabled,
    std::size_t queue_capacity, const std::string & estimator_name);

  bool adopt() const {return adopt_ && adopt_();}
  bool service(std::size_t limit) const {return !service_ || service_(limit);}
  void cancel() const {if (cancel_) {cancel_();}}
  AsyncReplay::Phase phase() const {return phase_ ? phase_() : AsyncReplay::Phase::Idle;}
  std::optional<ExecutionMetrics> metrics() const {return metrics_ ? metrics_() : std::nullopt;}

private:
  void bind(
    SharedEstimatorBase & estimator, std::shared_ptr<rpp_interfaces::Estimator> instance,
    const rpp::SubcomponentContext & child, rpp::ConcurrentScriptRuntime & runtime,
    rpp::RppDataManager & data, bool enabled, std::size_t capacity);
  std::shared_ptr<rpp_interfaces::Estimator> keep_alive_;
  std::function<bool()> adopt_;
  std::function<bool(std::size_t)> service_;
  std::function<void()> cancel_;
  std::function<AsyncReplay::Phase()> phase_;
  std::function<std::optional<ExecutionMetrics>()> metrics_;
};

// Each estimator owns and replays its own covariance block.
class ScriptReplay
{
public:
  void prepare(rpp::ConcurrentScriptRuntime & runtime, rpp::RppDataManager & data, bool enabled,
    std::size_t queue_capacity, const std::vector<std::string> & estimators)
  {
    drivers_.clear();
    drivers_.reserve(estimators.size());
    for (const auto & name : estimators) {
      drivers_.emplace_back().prepare(runtime, data, enabled, queue_capacity, name);
    }
  }

  bool adopt() const
  {
    bool adopted = false;
    for (const auto & driver : drivers_) {adopted = driver.adopt() || adopted;}
    return adopted;
  }

  bool service(std::size_t limit) const
  {
    bool success = true;
    for (const auto & driver : drivers_) {
      if (driver.phase() == AsyncReplay::Phase::Running || driver.phase() == AsyncReplay::Phase::Ready) {
        success = driver.service(limit) && success;
      }
    }
    return success;
  }

  void cancel() const
  {
    for (const auto & driver : drivers_) {driver.cancel();}
  }

  AsyncReplay::Phase phase() const
  {
    auto phase = AsyncReplay::Phase::Idle;
    for (const auto & driver : drivers_) {
      const auto current = driver.phase();
      if (current == AsyncReplay::Phase::Cancelled) {return current;}
      if (current == AsyncReplay::Phase::Ready ||
        (current == AsyncReplay::Phase::Running && phase == AsyncReplay::Phase::Idle))
      {
        phase = current;
      }
    }
    return phase;
  }

  std::optional<ExecutionMetrics> metrics() const
  {
    std::optional<ExecutionMetrics> result;
    for (const auto & driver : drivers_) {
      if (const auto metrics = driver.metrics()) {
        if (result) {result->merge(*metrics);}
        else {result = metrics;}
      }
    }
    return result;
  }

private:
  std::vector<ReplayDriver> drivers_;
};
}  // namespace rpp_localization::estimation
