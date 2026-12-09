#pragma once
#include <rpp_localization/estimation/ekf.hpp>
#include <rpp_localization/estimation/shared_estimator.hpp>

class Ekf final : public rpp_localization::estimation::SharedEstimatorBase
{
public:
  RPP_COMPONENTS({"model", "List[rpp_interfaces::Model]"})
  RPP_PARAMETERS(
    ParameterDescription::create<std::vector<FieldsDesc>>("measurements",
    std::vector<FieldsDesc>{}),
    ParameterDescription::create<std::vector<double>>("mahalanobis_thresholds", {}, false),
    ParameterDescription::create<std::vector<double>>("process_noise_density"),
    ParameterDescription::create<std::vector<double>>("initial_covariance"),
    ParameterDescription::create<std::vector<double>>("initial_state"),
    ParameterDescription::create<bool>("benchmark_enabled", false),
    ParameterDescription::create<std::int64_t>("history_capacity", 512),
    ParameterDescription::create<std::string>("replay_noise_policy", "reject_split")
  )
protected:
  std::uint8_t required_process_features() const override
  {return rpp_interfaces::contract::MODEL_PREDICT | rpp_interfaces::contract::MODEL_LINEARIZE;}
  std::uint8_t required_observation_features() const override
  {return rpp_interfaces::contract::MODEL_OBSERVE | rpp_interfaces::contract::MODEL_OBSERVATION_JACOBIAN;}
  std::unique_ptr<rpp_localization::estimation::GaussianFilter> create_filter(
    const rpp_localization::estimation::ProcessModel& model,
    const std::vector<rpp_localization::estimation::ObservationBinding>& observations,
    const rpp::ComponentContext&) override
  {
    namespace e = rpp_localization::estimation;
    return std::make_unique<e::Ekf>(model, observations, metrics_sink());
  }
};
