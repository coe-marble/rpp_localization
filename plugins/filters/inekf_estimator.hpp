#pragma once
#include <rpp_localization/estimation/inekf.hpp>
#include <rpp_localization/estimation/shared_estimator.hpp>

// Right-invariant EKF for the inertial state of InertialModel. The IMU is the
// prediction input; the model supplies the mean and the observation models.
class InEkf final : public rpp_localization::estimation::SharedEstimatorBase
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
    // Must match the model's gravity.
    ParameterDescription::create<double>("gravity", 9.80665)
  )
protected:
  std::uint8_t required_process_features() const override
  {return rpp_interfaces::contract::MODEL_PREDICT;}
  std::uint8_t required_observation_features() const override
  {return rpp_interfaces::contract::MODEL_OBSERVE | rpp_interfaces::contract::MODEL_OBSERVATION_JACOBIAN;}
  std::unique_ptr<rpp_localization::estimation::GaussianFilter> create_filter(
    const rpp_localization::estimation::ProcessModel& model,
    const std::vector<rpp_localization::estimation::ObservationBinding>& observations,
    const rpp::ComponentContext& context) override
  {
    namespace e = rpp_localization::estimation;
    return std::make_unique<e::InvariantEkf>(model, observations,
      context.get_parameter<double>("gravity"), metrics_sink());
  }
};
