#pragma once
#include <rpp_localization/estimation/shared_estimator.hpp>
#include <rpp_localization/estimation/ukf.hpp>

class Ukf final : public rpp_localization::estimation::SharedEstimatorBase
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
    ParameterDescription::create<std::string>("replay_noise_policy", "reject_split"),
    ParameterDescription::create<double>("alpha", 0.001),
    ParameterDescription::create<double>("kappa", 0.0),
    ParameterDescription::create<double>("beta", 2.0),
    ParameterDescription::create<bool>("legacy_ukf_correction", true)
  )
protected:
  std::uint8_t required_process_features() const override
  {return rpp_interfaces::contract::MODEL_PREDICT;}
  std::uint8_t required_observation_features() const override
  {return rpp_interfaces::contract::MODEL_OBSERVE;}
  std::unique_ptr<rpp_localization::estimation::GaussianFilter> create_filter(
    const rpp_localization::estimation::ProcessModel& model,
    const std::vector<rpp_localization::estimation::ObservationBinding>& observations,
    const rpp::ComponentContext& context) override
  {
    namespace e = rpp_localization::estimation;
    e::UkfOptions options;
    options.alpha = context.get_parameter<double>("alpha");
    options.kappa = context.get_parameter<double>("kappa");
    options.beta = context.get_parameter<double>("beta");
    options.correction = context.get_parameter<bool>("legacy_ukf_correction") ?
      e::UkfCorrection::legacy : e::UkfCorrection::innovation;
    return std::make_unique<e::Ukf>(model, observations, options, metrics_sink());
  }
};
