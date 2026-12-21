#include <gtest/gtest.h>
#include <kj/async-io.h>

#include <rpp_cpp/component_runtime_builder.hpp>
#include <rpp_cpp/network_utils.hpp>
#include <rpp_cpp/plugin_loader.hpp>
#include <rpp_plugin_types/rpp_interfaces/Estimator.hpp>
#include <rpp_plugin_types/rpp_interfaces/Model.hpp>
#include <rpp_localization/estimation/localization_script.hpp>
#include <rpp_localization/estimation/rpp_support.hpp>
#include <rpp_localization/estimation/replay_driver.hpp>
#include <rpp_localization/estimation/shared_estimator.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <limits>
#include <optional>
#include <stdexcept>

namespace
{
namespace c = rpp_interfaces::contract;
constexpr const char* ekf_id = "33333333-3333-4333-8333-333333333333";

// Quaternion attitude and a 3D position; derivatives hold distinct values.
class QuaternionTestModel final : public rpp_interfaces::Model
{
  using Pool = rpp_localization::estimation::shared::OutputPool;
  using Result = std::tuple<rpp::ListConst<double>, std::uint8_t>;
  using Derivatives = std::tuple<rpp::ListConst<double>, rpp::ListConst<double>, std::uint8_t>;
public:
  QuaternionTestModel()
  {
    layout_ = rpp_interfaces::FieldLayout(std::vector<rpp_interfaces::Field>{
        {"body.attitude", c::COORDINATE_QUATERNION, c::QUANTITY_ORIENTATION, 4, "map", "body", "body"},
        {"body.position", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_POSITION, 3, "map", "body", "body"}});
    values_.prepare(7); derivatives_.prepare(36, 0);
  }
  rpp_schema::rpp_interfaces::ModelDesc::Const getDesc() override
  {
    rpp_schema::rpp_interfaces::ModelDesc result;
    auto state = result.state(); layout_.write(state);
    auto prediction = result.prediction(); layout_.write(prediction);
    auto observation = result.observations(); layout_.write(observation);
    result.features() = c::MODEL_PREDICT | c::MODEL_LINEARIZE | c::MODEL_OBSERVE | c::MODEL_OBSERVATION_JACOBIAN;
    return rpp_schema::rpp_interfaces::ModelDesc::Const(std::move(result));
  }
  Result predict(rpp::ListConst<double> state, rpp::ListConst<double>, uint64_t, uint64_t, uint64_t) override
  {return copy(state);}
  Derivatives linearize(rpp::ListConst<double>, rpp::ListConst<double>, uint64_t, uint64_t, uint64_t) override
  {return derivatives(0.0);}
  Result retract(rpp::ListConst<double>, rpp::ListConst<double>) override {return unsupported();}
  Result difference(rpp::ListConst<double>, rpp::ListConst<double>) override {return unsupported();}
  Result observe(rpp::ListConst<double> state, rpp::ListConst<double>, uint64_t, uint64_t) override
  {return copy(state);}
  Derivatives observationJacobian(rpp::ListConst<double>, rpp::ListConst<double>, uint64_t, uint64_t) override
  {return derivatives(100.0);}
  Result inverseDynamics(rpp::ListConst<double>, rpp::ListConst<double>) override {return unsupported();}
  Result observationDifference(rpp::ListConst<double>, rpp::ListConst<double>) override {return unsupported();}

private:
  Result copy(rpp::ListConst<double> state)
  {
    const auto slot = values_.acquire();
    for (std::size_t index = 0; index < 7; ++index) {values_.first(slot)[index] = state[index];}
    return {values_.first_view(slot), c::CODE_OK};
  }
  Derivatives derivatives(double base)
  {
    const auto slot = derivatives_.acquire();
    for (std::size_t index = 0; index < 36; ++index) {derivatives_.first(slot)[index] = base + index;}
    return {derivatives_.first_view(slot), derivatives_.second_view(slot), c::CODE_OK};
  }
  Result unsupported() {return {values_.empty(), c::CODE_UNSUPPORTED};}
  rpp_interfaces::FieldLayout layout_;
  Pool values_, derivatives_;
};

TEST(SharedModel, QuaternionStateUsesTangentRowsAndColumns)
{
  namespace e = rpp_localization::estimation;
  QuaternionTestModel model;
  e::shared::ModelBinding binding(model.getDesc().as_struct());
  ASSERT_EQ(binding.state_space().size(), 7);
  ASSERT_EQ(binding.state_space().tangent_size(), 6);
  e::Vector state(7);
  state << 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 3.0;
  const e::Vector input;
  const e::shared::ModelBinding::Call call(binding, model);
  e::Vector next(7);
  ASSERT_TRUE(binding.predict(state, input, 0, 1, 0, next));
  EXPECT_EQ(next, state);
  e::Matrix a(6, 6);
  ASSERT_TRUE(binding.linearize(state, input, 0, 1, 0, a));
  e::Matrix h(3, 6);
  ASSERT_TRUE(binding.observation_jacobian(state, input, 0, 0, {3, 4, 5}, h));
  for (Eigen::Index row = 0; row < 6; ++row) {
    for (Eigen::Index column = 0; column < 6; ++column) {
      EXPECT_EQ(a(row, column), static_cast<double>(row * 6 + column));
      if (row >= 3) {EXPECT_EQ(h(row - 3, column), 100.0 + static_cast<double>(row * 6 + column));}
    }
  }
  e::Vector position(3);
  ASSERT_TRUE(binding.observe(state, input, 0, 0, {4, 5, 6}, position));
  EXPECT_EQ(position, state.tail<3>());
}

TEST(SharedEstimator, CovarianceCacheRevalidatesChangedCorrelationsAndInvalidValues)
{
  namespace s = rpp_localization::estimation::shared;
  s::CovarianceValidator validator(2);
  rpp_localization::estimation::Matrix matrix = rpp_localization::estimation::Matrix::Identity(2, 2);
  EXPECT_TRUE(validator.valid(matrix));
  matrix(0, 1) = matrix(1, 0) = 0.2;
  EXPECT_TRUE(validator.valid(matrix));
  EXPECT_TRUE(validator.valid(matrix));
  // The same buffer now contains an indefinite covariance with positive diagonal.
  matrix(0, 1) = matrix(1, 0) = 1.5;
  EXPECT_FALSE(validator.valid(matrix));
  matrix(0, 1) = matrix(1, 0) = 0.2;
  EXPECT_TRUE(validator.valid(matrix));
  matrix(0, 0) = -1.0;
  EXPECT_FALSE(validator.valid(matrix));
  matrix(0, 0) = 1.0; matrix(0, 1) = 0.3;
  EXPECT_FALSE(validator.valid(matrix));
  matrix(0, 1) = 0.2; matrix(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validator.valid(matrix));
  matrix.setZero();
  EXPECT_TRUE(validator.valid(matrix));
}

rpp::List<double> values(std::size_t size, double value = 0.0)
{
  rpp::List<double> result;
  result.resize(size);
  for (std::size_t index = 0; index < size; ++index) {result[index] = value;}
  return result;
}

rpp::List<double> covariance(std::size_t size, double diagonal)
{
  auto result = values(size * size);
  for (std::size_t index = 0; index < size; ++index) {result[index * size + index] = diagonal;}
  return result;
}

rpp::ComponentRequest benchmark_component(const std::string & configuration)
{
  const bool ekf = configuration == "ekf";
  const auto source = std::filesystem::path(RPP_LOCALIZATION_SOURCE_DIR) / ".rppws/parts" /
    (ekf ? "rpp_localization__ekf" : "rpp_localization__ukf") /
    (ekf ? ekf_id : "44444444-4444-4444-8444-444444444444");
  return {source.string(), ekf ? "rpp_localization::Ekf" : "rpp_localization::Ukf"};
}

TEST(SharedEstimator, RegisteredInvariantEkfUsesTheQuaternionStateAndImuInput)
{
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
  const auto source = std::filesystem::path(RPP_LOCALIZATION_SOURCE_DIR) / ".rppws/parts" /
    "rpp_localization__in_ekf" / "c1000000-0000-4000-8000-000000000001";
  auto runtime = builder.build_component({source.string(), "rpp_localization::InEkf"});
  ASSERT_TRUE(runtime.configure().success);
  const auto estimator = runtime.get_instance<rpp_interfaces::Estimator>();
  const auto description = estimator->getDesc().as_struct();
  const rpp_interfaces::FieldLayout state(description.state.fields);
  ASSERT_EQ(state.size(), 16u);
  ASSERT_EQ(state.tangent_size(), 15u);
  ASSERT_EQ(description.inputs.fields.size(), 6u);
  // Profile ports: pose subsets by bit mask, then linear velocity subsets; mask 7 is x/y/z.
  ASSERT_EQ(description.measurements.size(), 70u);
  ASSERT_EQ(rpp_interfaces::FieldLayout(description.measurements[6].fields).size(), 3u);
  auto initial = values(16);
  initial[6] = 1.0;
  // Position, attitude, body velocity, gyro bias and accel bias variances.
  auto p = covariance(15, 0.0), q = covariance(15, 1e-8);
  const std::array<double, 5> variances{0.1, 1e-4, 1e-2, 1e-8, 1e-6};
  for (std::size_t index = 0; index < 15; ++index) {p[index * 15 + index] = variances[index / 3];}
  ASSERT_EQ(estimator->initialize(initial, p, 0), c::CODE_OK);
  ASSERT_TRUE(runtime.activate().success);
  // A level IMU at rest reads gravity, so the state stays put.
  auto imu = values(6);
  imu[5] = 9.80665;
  const std::uint64_t dt = 10'000'000;
  for (std::uint64_t step = 1; step <= 100; ++step) {
    ASSERT_EQ(estimator->predict(imu, q, step * dt, dt, dt), c::CODE_OK);
  }
  auto position = values(3);
  position[0] = 0.1;
  ASSERT_EQ(estimator->correct(6, position, covariance(3, 0.01), 100 * dt), c::CODE_OK);
  const auto [estimate, estimate_covariance, time, status] = estimator->estimate();
  ASSERT_EQ(status, c::CODE_OK);
  EXPECT_EQ(time, 100 * dt);
  ASSERT_EQ(estimate.size(), 16u);
  ASSERT_EQ(estimate_covariance.size(), 225u);
  EXPECT_GT(estimate[0], 0.05);
  EXPECT_LT(estimate[0], 0.1);
  EXPECT_NEAR(std::abs(estimate[1]) + std::abs(estimate[2]), 0.0, 1e-3);
  EXPECT_NEAR(estimate[6], 1.0, 1e-4);
  const double norm = std::sqrt(estimate[3] * estimate[3] + estimate[4] * estimate[4] +
    estimate[5] * estimate[5] + estimate[6] * estimate[6]);
  EXPECT_NEAR(norm, 1.0, 1e-12);
  ASSERT_TRUE(runtime.deactivate().success);
  ASSERT_TRUE(runtime.cleanup().success);
}

TEST(SharedEstimatorBenchmark, RegisteredEstimatorsUseTheRuntimeMetricsFlag)
{
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    for (const bool enabled : {false, true}) {
      SCOPED_TRACE(enabled);
      rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
      rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
      const auto request = benchmark_component(configuration);
      builder.set_parameter_overrides({{request.plugin_name, {{"benchmark_enabled", enabled}}}});
      auto runtime = builder.build_component(request);
      ASSERT_TRUE(runtime.configure().success);
      const auto estimator = runtime.get_instance<rpp_interfaces::Estimator>();
      const auto * shared =
        dynamic_cast<const rpp_localization::estimation::SharedEstimatorBase *>(estimator.get());
      ASSERT_NE(shared, nullptr);
      auto initial = values(15), p = covariance(15, 0.1), q = covariance(15, 0.0);
      auto r = covariance(15, 0.1), empty = values(0);
      ASSERT_EQ(estimator->initialize(initial, p, 0), c::CODE_OK);
      ASSERT_TRUE(runtime.activate().success);
      ASSERT_EQ(estimator->predict(empty, q, 0, 0, 0), c::CODE_OK);
      ASSERT_EQ(estimator->correct(0, initial, r, 0), c::CODE_OK);
      const auto counts = shared->execution_metrics();
      ASSERT_EQ(counts.has_value(), enabled);
      if (counts) {
        EXPECT_EQ(counts->core_predictions, 1u);
        EXPECT_EQ(counts->core_corrections, 1u);
        EXPECT_EQ(counts->projected_corrections, 1u);
        EXPECT_EQ(counts->covariance_diagonal_checks, 3u);
        EXPECT_EQ(counts->covariance_factorizations, 0u);
      }
      ASSERT_TRUE(runtime.deactivate().success);
      ASSERT_TRUE(runtime.cleanup().success);
    }
  }
}

TEST(SharedEstimatorBenchmark, ReplayCountersSurviveRoleChangesAndCancellation)
{
  namespace e = rpp_localization::estimation;
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    const auto request = benchmark_component(configuration);
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ConcurrentComponentRuntimeBuilder builder(manager);
    builder.set_parameter_overrides({{request.plugin_name, {{"benchmark_enabled", true}}}});
    auto runtime = builder.build_component(request);
    ASSERT_TRUE(runtime.configure().success);
    auto estimator = runtime.get_instance<rpp_interfaces::Estimator>();
    auto * shared = dynamic_cast<e::SharedEstimatorBase *>(estimator.get());
    ASSERT_NE(shared, nullptr);
    shared->prepare_replica(manager, request, 16);
    auto initial = values(15), p = covariance(15, 0.01), q = covariance(15, 0.0);
    auto measurement = values(15), r = covariance(15, 0.1), empty = values(0);
    measurement[0] = 1.0;
    ASSERT_EQ(estimator->initialize(initial, p, 10), c::CODE_OK);
    ASSERT_TRUE(runtime.activate().success);
    ASSERT_EQ(estimator->predict(empty, q, 20, 10, 0), c::CODE_OK);
    ASSERT_EQ(estimator->predict(empty, q, 30, 10, 0), c::CODE_OK);
    ASSERT_EQ(estimator->correct(0, measurement, r, 20), c::CODE_LIMITED);
    ASSERT_EQ(estimator->correct(0, measurement, r, 20), c::CODE_LIMITED);
    ASSERT_EQ(estimator->correct(0, measurement, r, 0), c::CODE_LIMITED);
    ASSERT_TRUE(shared->service_replay(16)); ASSERT_TRUE(shared->adopt_replay());
    const auto first_batch = shared->execution_metrics();
    ASSERT_TRUE(first_batch.has_value());
    EXPECT_EQ(first_batch->replay_jobs_started, 1u);
    EXPECT_EQ(first_batch->replay_attempts, 1u);
    EXPECT_EQ(first_batch->replay_states.count, 1u);
    const double corrected = std::get<0>(estimator->estimate())[0];
    EXPECT_GT(corrected, 0.01);
    ASSERT_EQ(estimator->correct(0, measurement, r, 20), c::CODE_LIMITED);
    ASSERT_TRUE(shared->service_replay(16));
    ASSERT_TRUE(runtime.deactivate().success);
    EXPECT_FALSE(shared->adopt_replay());
    const auto counts = shared->execution_metrics();
    ASSERT_TRUE(counts.has_value());
    EXPECT_EQ(counts->replay_jobs_started, 2u);
    EXPECT_EQ(counts->replay_role_switches, 1u);
    EXPECT_EQ(counts->replay_jobs_cancelled, 1u);
    EXPECT_EQ(counts->replay_stale_corrections, 1u);
    EXPECT_EQ(counts->replay_states.count, 2u);
    EXPECT_FALSE(counts->replay_pending);
    ASSERT_TRUE(runtime.activate().success);
    EXPECT_NEAR(std::get<0>(estimator->estimate())[0], corrected, 1e-12);
    ASSERT_TRUE(runtime.deactivate().success); ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, ScriptRoutesReorderedMeasurementsAndTheirCovarianceForEitherPlugin)
{
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
    auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
      std::optional<std::string>{configuration}, std::nullopt});
    ASSERT_TRUE(runtime.configure().success);
    const auto& child = runtime.get_context().get_subcomponent_context("estimator",
      configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator");
    auto estimator = child.get_instance<rpp_interfaces::Estimator>();
    auto description = estimator->getDesc().as_struct();
    ASSERT_EQ(description.state.fields.size(), 15u);
    ASSERT_EQ(description.measurements.size(), 1u);
    auto fields = description.measurements[0].fields;
    std::reverse(fields.begin(), fields.end());
    rpp_localization::GenericLocalizationScript script(runtime.get_context());
    script.prepare({}, {rpp_interfaces::FieldLayout(fields)});
    auto initial = values(15);
    initial[6] = 1.0;
    auto p = covariance(15, 0.01);
    ASSERT_EQ(script.initialize(initial, p, 0), c::CODE_OK);
    EXPECT_EQ(estimator->initialize(initial, p, 0), c::CODE_REJECTED);
    auto empty = values(0);
    auto q = covariance(15, 0.0);
    ASSERT_EQ(script.predict(empty, q, 0, 0, 123), c::CODE_OK);
    auto [predicted, predicted_p, time, status] = script.estimate();
    ASSERT_EQ(status, c::CODE_OK);
    auto measurement = values(15);
    auto r = covariance(15, 0.0);
    for (std::size_t index = 0; index < 15; ++index) {
      measurement[index] = predicted[14 - index];
      r[index * 15 + index] = 0.1 + 0.01 * index;
    }
    measurement[14] = 1.0;  // x is last in the source layout.
    ASSERT_EQ(script.correct(0, measurement, r, 0), c::CODE_OK);
    auto [state, result_p, result_time, result_status] = script.estimate();
    ASSERT_EQ(result_status, c::CODE_OK);
    EXPECT_NEAR(state[0], 0.01 / (0.01 + 0.24), 1e-7);
    EXPECT_EQ(result_time, 0u);
    EXPECT_EQ(result_p.size(), 225u);
    EXPECT_EQ(script.correct(7, measurement, r, 0), c::CODE_INVALID_INPUT);
    ASSERT_TRUE(child.deactivate().success);
    ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, NamedEstimatorsInOneScriptMaintainIndependentState)
{
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
  const std::string source_dir = RPP_LOCALIZATION_SOURCE_DIR;
  rpp::ScriptRequest request{};
  request.source.emplace<rpp::ScriptDescriptionPath>().path =
    source_dir + "/test/data/overlapping_estimators.json";
  request.parts_folder = source_dir + "/.rppws/parts";
  auto runtime = builder.build_script(request);
  const auto configured = runtime.configure();
  ASSERT_TRUE(configured.success) << configured.message;

  const auto & context = runtime.get_context();
  rpp_localization::GenericLocalizationScript combined(context);
  EXPECT_THROW(combined.prepare(), std::invalid_argument);
  rpp_localization::GenericLocalizationScript ekf(context, std::string("DefaultEkfEstimator"));
  rpp_localization::GenericLocalizationScript ukf(context, std::string("DefaultUkfEstimator"));
  ekf.prepare();
  ukf.prepare();
  auto ekf_initial = values(15);
  auto ukf_initial = values(15);
  ekf_initial[0] = 2.0;
  ukf_initial[0] = 7.0;
  auto initial_covariance = covariance(15, 0.01);
  ASSERT_EQ(ekf.initialize(ekf_initial, initial_covariance, 0), c::CODE_OK);
  ASSERT_EQ(ukf.initialize(ukf_initial, initial_covariance, 0), c::CODE_OK);
  ASSERT_TRUE(ekf.is_active());
  ASSERT_TRUE(ukf.is_active());

  auto [ekf_state, ekf_covariance, ekf_time, ekf_code] = ekf.estimate();
  auto [ukf_state, ukf_covariance, ukf_time, ukf_code] = ukf.estimate();
  ASSERT_EQ(ekf_code, c::CODE_OK);
  ASSERT_EQ(ukf_code, c::CODE_OK);
  EXPECT_DOUBLE_EQ(ekf_state[0], 2.0);
  EXPECT_DOUBLE_EQ(ukf_state[0], 7.0);
  EXPECT_EQ(ekf_covariance.size(), 225u);
  EXPECT_EQ(ukf_covariance.size(), 225u);
  EXPECT_EQ(ekf_time, 0u);
  EXPECT_EQ(ukf_time, 0u);
  ASSERT_TRUE(ekf.deactivate());
  EXPECT_TRUE(ukf.is_active());
  ASSERT_TRUE(ukf.deactivate());
}

TEST(SharedEstimator, EstimatorConfigurationRejectsTwoModelsWritingTheSameField)
{
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
  builder.set_parameter_overrides({
    {"rpp_localization::NavigationModel", {{"resource", std::string("base")}}}
  });
  auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
    std::optional<std::string>{"combined"}, std::nullopt});
  const auto configured = runtime.configure();
  EXPECT_FALSE(configured.success);
  EXPECT_NE(configured.message.find("base.x"), std::string::npos);
  EXPECT_NE(configured.message.find("SecondaryUkfEstimatorModel"), std::string::npos);
  EXPECT_NE(configured.message.find("PayloadUkfEstimatorModel"), std::string::npos);
}

TEST(SharedEstimator, ScriptPublishesOneBlockDiagonalEstimateForDisjointStates)
{
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager, rpp::ClockOptions(rpp::RPP_CLOCK_MOCK));
  using CovarianceValues = rpp::params::ParameterValue::Array;
  builder.set_parameter_overrides({
      {"rpp_localization::Ekf", {{"initial_covariance", CovarianceValues(15, 0.1)},
          {"process_noise_density", CovarianceValues(15, 0.01)}}},
      {"rpp_localization::Ukf", {{"process_noise_density", CovarianceValues(30, 0.02)},
          {"initial_state", CovarianceValues(30, 0.25)}}}});
  auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
    std::optional<std::string>{"combined"}, std::nullopt});
  const auto configured = runtime.configure();
  ASSERT_TRUE(configured.success) << configured.message;

  rpp_localization::GenericLocalizationScript script(runtime.get_context());
  script.prepare();
  constexpr std::size_t width = 45;
  constexpr std::size_t secondary = 15;
  constexpr std::size_t payload = 30;
  ASSERT_EQ(script.state_layout().size(), width);
  ASSERT_EQ(script.measurement_layouts().size(), 3u);
  EXPECT_EQ(script.state_layout().fields()[0].name, "base.x");
  EXPECT_EQ(script.state_layout().fields()[secondary].name, "secondary.x");
  EXPECT_EQ(script.state_layout().fields()[payload].name, "payload.x");
  rpp::List<double> configured_state;
  script.assemble_initial_state(configured_state);
  EXPECT_DOUBLE_EQ(configured_state[0], 0.0);
  EXPECT_DOUBLE_EQ(configured_state[secondary], 0.25);
  EXPECT_DOUBLE_EQ(configured_state[payload], 0.25);
  rpp::List<double> initial_prior, noise_density;
  script.assemble_estimator_covariance("initial_covariance", 1e-9, initial_prior);
  script.assemble_estimator_covariance("process_noise_density", 0.0, noise_density);
  EXPECT_DOUBLE_EQ(initial_prior[0], 0.1);
  EXPECT_DOUBLE_EQ(initial_prior[secondary * width + secondary], 1e-9);
  EXPECT_DOUBLE_EQ(noise_density[0], 0.01);
  EXPECT_DOUBLE_EQ(noise_density[secondary * width + secondary], 0.02);
  EXPECT_DOUBLE_EQ(noise_density[payload * width + payload], 0.02);
  EXPECT_DOUBLE_EQ(noise_density[secondary], 0.0);
  auto initial = values(width);
  initial[0] = 2.0;
  initial[secondary] = 7.0;
  initial[payload] = 11.0;
  auto initial_covariance = covariance(width, 0.1);
  initial_covariance[secondary] = initial_covariance[secondary * width] = 0.01;
  EXPECT_EQ(script.initialize(initial, initial_covariance, 0), c::CODE_INVALID_INPUT);
  initial_covariance[secondary] = initial_covariance[secondary * width] = 0.0;
  initial_covariance[secondary * width + secondary] = 0.2;
  // The secondary and payload models use the same UKF and retain their correlation.
  initial_covariance[secondary * width + payload] = 0.03;
  initial_covariance[payload * width + secondary] = 0.03;
  ASSERT_EQ(script.initialize(initial, initial_covariance, 0), c::CODE_OK);
  auto input = values(0);
  auto process_noise = covariance(width, 0.0);
  ASSERT_EQ(script.predict(input, process_noise, 10, 10, 0), c::CODE_OK);
  auto [state, combined_covariance, time, status] = script.estimate();
  ASSERT_EQ(status, c::CODE_OK);
  EXPECT_EQ(time, 10u);
  EXPECT_NEAR(state[0], 2.0, 1e-8);
  EXPECT_NEAR(state[secondary], 7.0, 1e-8);
  EXPECT_NEAR(state[payload], 11.0, 1e-8);
  EXPECT_NEAR(combined_covariance[0], 0.1, 1e-8);
  EXPECT_NEAR(combined_covariance[secondary * width + secondary], 0.2, 1e-8);
  EXPECT_NEAR(combined_covariance[secondary * width + payload], 0.03, 1e-8);
  EXPECT_DOUBLE_EQ(combined_covariance[secondary], 0.0);
  EXPECT_DOUBLE_EQ(combined_covariance[secondary * width], 0.0);

  auto measurement = values(15);
  for (std::size_t axis = 0; axis < measurement.size(); ++axis) {
    measurement[axis] = state[payload + axis];
  }
  measurement[0] = 12.0;
  auto measurement_covariance = covariance(15, 0.05);
  ASSERT_EQ(script.correct(2, measurement, measurement_covariance, time), c::CODE_OK);
  auto [corrected, corrected_covariance, corrected_time, corrected_status] = script.estimate();
  ASSERT_EQ(corrected_status, c::CODE_OK);
  EXPECT_EQ(corrected_time, time);
  EXPECT_NEAR(corrected[0], 2.0, 1e-8);
  EXPECT_GT(corrected[secondary], 7.0);
  EXPECT_GT(corrected[payload], 11.0);
  EXPECT_DOUBLE_EQ(corrected_covariance[secondary], 0.0);
}

TEST(SharedEstimator, LiveGatesRetainThePosteriorAndStartNewReplayHistory)
{
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ConcurrentComponentRuntimeBuilder builder(manager);
    const rpp::LibraryScript profile{"rpp_localization", "localization_generic"};
    auto runtime = builder.build_script({profile, configuration, std::nullopt});
    ASSERT_TRUE(runtime.configure().success);
    const auto & context = runtime.get_context();
    const std::string name = configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator";
    const auto estimator = context.get_subcomponent_context("estimator", name)
      .get_instance<rpp_interfaces::Estimator>();
    rpp_localization::estimation::ReplayDriver replay;
    replay.prepare(runtime, manager, true, 16, name);
    rpp_localization::GenericLocalizationScript script(context);
    script.prepare();
    const auto initial = values(15);
    const auto p = covariance(15, 0.01), q = covariance(15, 0.0), r = covariance(15, 0.1);
    const auto empty = values(0);
    auto measurement = values(15);
    measurement[0] = 1.0;
    ASSERT_EQ(script.initialize(initial, p, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 10, 10, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 20, 10, 0), c::CODE_OK);
    ASSERT_EQ(script.correct(0, measurement, r, 10), c::CODE_LIMITED);

    const auto set_gates = [&](rpp::params::ParameterValue::Array thresholds) {
        return estimator->on_override_parameters(
          rpp::params::Parameters({{"mahalanobis_thresholds", std::move(thresholds)}}));
      };
    EXPECT_FALSE(set_gates({0.1, 0.2}).success);
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Running);
    ASSERT_TRUE(set_gates({0.1}).success);
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Idle);
    EXPECT_EQ(script.correct(0, measurement, r, 10), c::CODE_STALE_INPUT);
    EXPECT_EQ(script.correct(0, measurement, r, 20), c::CODE_REJECTED);
    EXPECT_NEAR(std::get<0>(script.estimate())[0], 0.0, 1e-8);

    ASSERT_TRUE(set_gates({}).success);
    ASSERT_EQ(script.correct(0, measurement, r, 20), c::CODE_OK);
    EXPECT_GT(std::get<0>(script.estimate())[0], 0.0);
    ASSERT_TRUE(script.deactivate());
    ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, OneScriptUsesAStableEstimatorWhileItsReplicaReplaysAndChangesRoles)
{
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ConcurrentComponentRuntimeBuilder builder(manager);
    auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
      std::optional<std::string>{configuration}, std::nullopt});
    ASSERT_TRUE(runtime.configure().success);
    const auto& context = runtime.get_context();
    const std::string name = configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator";
    auto estimator = context.get_subcomponent_context("estimator", name)
      .get_instance<rpp_interfaces::Estimator>();
    rpp_localization::estimation::ReplayDriver replay;
    replay.prepare(runtime, manager, true, 16, name);
    rpp_localization::GenericLocalizationScript script(runtime.get_context());
    script.prepare();
    auto initial = values(15); initial[6] = 1.0;
    auto p = covariance(15, 0.01), q = covariance(15, 0.0), r = covariance(15, 0.1);
    auto empty = values(0), measurement = values(15); measurement[0] = 1.0;
    ASSERT_EQ(script.initialize(initial, p, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 10, 10, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 20, 10, 0), c::CODE_OK);
    const double before = std::get<0>(script.estimate())[0];
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Idle);
    ASSERT_EQ(script.correct(0, measurement, r, 10), c::CODE_LIMITED);
    EXPECT_DOUBLE_EQ(std::get<0>(script.estimate())[0], before);
    ASSERT_TRUE(replay.service(16));
    // Live execution continues while the repaired candidate is ready. It must
    // consume the same next prediction before the role switch is accepted.
    ASSERT_EQ(script.predict(empty, q, 30, 10, 0), c::CODE_OK);
    EXPECT_FALSE(replay.adopt());
    ASSERT_TRUE(replay.service(16)); ASSERT_TRUE(replay.adopt());
    auto [state, result_p, time, code] = script.estimate();
    ASSERT_EQ(code, c::CODE_OK); EXPECT_EQ(time, 30u); EXPECT_GT(state[0], before + 0.01);
    EXPECT_EQ(context.get_subcomponent_context("estimator", name)
      .get_instance<rpp_interfaces::Estimator>().get(), estimator.get());
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Idle);
    const double corrected = state[0];
    ASSERT_TRUE(script.deactivate()); ASSERT_TRUE(script.activate());
    EXPECT_NEAR(std::get<0>(script.estimate())[0], corrected, 1e-12);
    // The other physical instance is reused on the following late measurement.
    ASSERT_EQ(script.correct(0, measurement, r, 10), c::CODE_LIMITED);
    ASSERT_TRUE(replay.service(16)); ASSERT_TRUE(replay.adopt());
    ASSERT_TRUE(script.deactivate());
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Idle);
    EXPECT_EQ(script.predict(empty, q, 40, 10, 0), c::CODE_NOT_READY);
    ASSERT_TRUE(script.activate());
    ASSERT_EQ(script.predict(empty, q, 40, 10, 0), c::CODE_OK);
    ASSERT_EQ(script.correct(0, measurement, r, 30), c::CODE_LIMITED);
    ASSERT_TRUE(replay.service(16));
    ASSERT_EQ(script.reset(initial, p, 0, true), c::CODE_OK);
    EXPECT_EQ(replay.phase(), rpp_localization::estimation::AsyncReplay::Phase::Idle);
    EXPECT_FALSE(replay.adopt());
    EXPECT_EQ(std::get<2>(script.estimate()), 0u);
    ASSERT_TRUE(script.deactivate());
    ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, RosReplayModeDoesNotConstructAReplicaWhenHistoryIsDisabled)
{
  namespace e = rpp_localization::estimation;
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    const std::string plugin = configuration == "ekf" ? "rpp_localization::Ekf" : "rpp_localization::Ukf";
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ConcurrentComponentRuntimeBuilder builder(manager);
    builder.set_parameter_overrides({{plugin, {{"history_capacity", std::int64_t{0}}}}});
    auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
      std::optional<std::string>{configuration}, std::nullopt});
    ASSERT_TRUE(runtime.configure().success);
    const auto& context = runtime.get_context();
    const std::string name = configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator";
    auto estimator = context.get_subcomponent_context("estimator", name)
      .get_instance<rpp_interfaces::Estimator>();
    const auto * shared = dynamic_cast<const e::SharedEstimatorBase *>(estimator.get());
    ASSERT_NE(shared, nullptr); EXPECT_FALSE(shared->replay_enabled());
    e::ReplayDriver replay;
    ASSERT_NO_THROW(replay.prepare(runtime, manager, true, 16, name));
    rpp_localization::GenericLocalizationScript script(runtime.get_context());
    script.prepare();
    auto initial = values(15), p = covariance(15, 0.01), q = covariance(15, 0.0);
    auto r = covariance(15, 0.1), empty = values(0);
    ASSERT_EQ(script.initialize(initial, p, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 20, 20, 0), c::CODE_OK);
    auto measurement = values(15);
    measurement[0] = 0.1;
    ASSERT_EQ(script.correct(0, measurement, r, 10), c::CODE_OK);
    auto [state, posterior_covariance, time, code] = script.estimate();
    ASSERT_EQ(code, c::CODE_OK);
    EXPECT_GT(state[0], 0.0);
    EXPECT_LT(posterior_covariance[0], p[0]);
    EXPECT_EQ(time, 20u);
    EXPECT_EQ(replay.phase(), e::AsyncReplay::Phase::Idle);
    EXPECT_FALSE(replay.adopt()); EXPECT_FALSE(replay.metrics().has_value());
    ASSERT_TRUE(script.deactivate()); ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, StaleSamplesDoNotDiscardARepairedCandidateAndDeactivationCancelsIt)
{
  namespace e = rpp_localization::estimation;
  for (const std::string configuration : {"ekf", "ukf"}) {
    SCOPED_TRACE(configuration);
    rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
    rpp::ConcurrentComponentRuntimeBuilder builder(manager);
    auto runtime = builder.build_script({rpp::LibraryScript{"rpp_localization", "localization_generic"},
      std::optional<std::string>{configuration}, std::nullopt});
    ASSERT_TRUE(runtime.configure().success);
    const std::string name = configuration == "ekf" ? "DefaultEkfEstimator" : "DefaultUkfEstimator";
    e::ReplayDriver replay;
    replay.prepare(runtime, manager, true, 16, name);
    rpp_localization::GenericLocalizationScript script(runtime.get_context());
    script.prepare();
    auto initial = values(15), p = covariance(15, 0.01), q = covariance(15, 0.0);
    auto measurement = values(15), r = covariance(15, 0.1), empty = values(0);
    measurement[0] = 1.0;
    ASSERT_EQ(script.initialize(initial, p, 10), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 20, 10, 0), c::CODE_OK);
    ASSERT_EQ(script.predict(empty, q, 30, 10, 0), c::CODE_OK);
    // A known-stale sample cannot fork away the valid retained history.
    EXPECT_EQ(script.correct(0, measurement, r, 0), c::CODE_STALE_INPUT);
    EXPECT_EQ(replay.phase(), e::AsyncReplay::Phase::Idle);
    ASSERT_EQ(script.correct(0, measurement, r, 20), c::CODE_LIMITED);
    // While replay is active, only its owner can inspect the older bank.
    ASSERT_EQ(script.correct(0, measurement, r, 0), c::CODE_LIMITED);
    ASSERT_TRUE(replay.service(16)); ASSERT_TRUE(replay.adopt());
    const double corrected = std::get<0>(script.estimate())[0];
    EXPECT_GT(corrected, 0.01);
    ASSERT_EQ(script.correct(0, measurement, r, 20), c::CODE_LIMITED);
    ASSERT_TRUE(script.deactivate());
    EXPECT_EQ(replay.phase(), e::AsyncReplay::Phase::Idle);
    EXPECT_FALSE(replay.adopt());
    ASSERT_TRUE(script.activate());
    EXPECT_NEAR(std::get<0>(script.estimate())[0], corrected, 1e-12);
    ASSERT_TRUE(script.deactivate()); ASSERT_TRUE(runtime.cleanup().success);
  }
}

TEST(SharedEstimator, RetainedSnapshotsRemainStableAndPoolExhaustionIsExplicit)
{
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager);
  const std::string path = std::string(RPP_LOCALIZATION_SOURCE_DIR) +
    "/.rppws/parts/rpp_localization__ekf/" + ekf_id;
  auto runtime = builder.build_component({path, "rpp_localization::Ekf"});
  ASSERT_TRUE(runtime.configure().success);
  auto estimator = runtime.get_instance<rpp_interfaces::Estimator>();
  auto initial = values(15);
  initial[6] = 1.0;
  auto p = covariance(15, 0.01);
  ASSERT_EQ(estimator->initialize(initial, p, 0), c::CODE_OK);
  ASSERT_TRUE(runtime.activate().success);
  using Snapshot = decltype(estimator->estimate());
  std::optional<Snapshot> first(estimator->estimate());
  std::optional<Snapshot> second(estimator->estimate());
  std::optional<Snapshot> third(estimator->estimate());
  EXPECT_EQ(std::get<3>(*first), c::CODE_OK);
  EXPECT_EQ(std::get<3>(estimator->estimate()), c::CODE_BUDGET_EXCEEDED);
  auto empty = values(0);
  auto q = covariance(15, 0.0);
  ASSERT_EQ(estimator->predict(empty, q, 100'000'000, 100'000'000, 0), c::CODE_OK);
  EXPECT_DOUBLE_EQ(std::get<0>(*first)[0], 0.0);
  second.reset();
  auto current = estimator->estimate();
  ASSERT_EQ(std::get<3>(current), c::CODE_OK);
  EXPECT_NEAR(std::get<0>(current)[0], 0.1, 1e-12);
  ASSERT_TRUE(runtime.deactivate().success);
  ASSERT_TRUE(runtime.cleanup().success);
  EXPECT_DOUBLE_EQ(std::get<0>(*first)[0], 0.0);
  EXPECT_NEAR(std::get<0>(current)[0], 0.1, 1e-12);
}

TEST(SharedEstimator, RegisteredRpcAdaptersReachTheModelAndOwnedCore)
{
  auto io = kj::setupAsyncIo();
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager);
  const std::string path = std::string(RPP_LOCALIZATION_SOURCE_DIR) +
    "/.rppws/parts/rpp_localization__ekf/" + ekf_id;
  auto runtime = builder.build_component({path, "rpp_localization::Ekf"});
  ASSERT_TRUE(runtime.configure().success);
  auto estimator = runtime.get_instance<rpp_interfaces::Estimator>();
  const auto info = manager.get_plugin_info_from_lib("rpp_localization::Ekf");
  auto server = rpp::load_plugin_adapter_server(info, estimator);
  const auto port = ::get_available_port();
  server->start_adapter_server__(io, "127.0.0.1", port);
  {
    rpp::RppRuntimeClientContext connection("127.0.0.1", port, std::chrono::seconds(5), &io);
    auto adapter = rpp::load_plugin_adapter_client(info);
    ASSERT_TRUE(adapter->connect_adapter_client__(connection));
    auto* client = dynamic_cast<rpp_interfaces::Estimator*>(adapter.get());
    ASSERT_NE(client, nullptr);
    EXPECT_EQ(client->getDesc().as_struct().state.fields.size(), 15u);
    auto state = values(15);
    state[6] = 1.0;
    auto p = covariance(15, 0.01);
    ASSERT_EQ(client->initialize(state, p, 0), c::CODE_OK);
    ASSERT_TRUE(runtime.activate().success);
    auto empty = values(0);
    auto q = covariance(15, 0.0);
    ASSERT_EQ(client->predict(empty, q, 100'000'000, 100'000'000, 1'000'000), c::CODE_OK);
    auto [estimate, result_p, time, status] = client->estimate();
    ASSERT_EQ(status, c::CODE_OK);
    EXPECT_NEAR(estimate[0], 0.1, 1e-12);
    EXPECT_EQ(result_p.size(), 225u);
    EXPECT_EQ(time, 100'000'000u);
  }
  server->close_adapter_server__();
  ASSERT_TRUE(runtime.deactivate().success);
  ASSERT_TRUE(runtime.cleanup().success);
}

TEST(SharedModel, RegisteredRpcAdaptersExposePredictionAndRowMajorDerivatives)
{
  auto io = kj::setupAsyncIo();
  rpp::RppDataManager manager(rpp::RPP_HOME, RPP_LOCALIZATION_SOURCE_DIR);
  rpp::ComponentRuntimeBuilder builder(manager);
  const std::string path = std::string(RPP_LOCALIZATION_SOURCE_DIR) +
    "/.rppws/parts/rpp_localization__ekf/" + ekf_id +
    "/subcomponents/33333333-3333-4333-8333-333333333334";
  auto runtime = builder.build_component({path, "rpp_localization::NavigationModel"});
  ASSERT_TRUE(runtime.configure().success);
  auto model = runtime.get_instance<rpp_interfaces::Model>();
  const auto info = manager.get_plugin_info_from_lib("rpp_localization::NavigationModel");
  auto server = rpp::load_plugin_adapter_server(info, model);
  const auto port = ::get_available_port();
  server->start_adapter_server__(io, "127.0.0.1", port);
  ASSERT_TRUE(runtime.activate().success);
  {
    rpp::RppRuntimeClientContext connection("127.0.0.1", port, std::chrono::seconds(5), &io);
    auto adapter = rpp::load_plugin_adapter_client(info);
    ASSERT_TRUE(adapter->connect_adapter_client__(connection));
    auto* client = dynamic_cast<rpp_interfaces::Model*>(adapter.get());
    ASSERT_NE(client, nullptr);
    const auto description = client->getDesc().as_struct();
    EXPECT_EQ(description.prediction.fields.size(), 15u);
    EXPECT_EQ(description.inputs.fields.size(), 0u);
    auto state = values(15);
    state[6] = 1.0;
    auto empty = values(0);
    auto [next, status] = client->predict(state, empty, 0, 100'000'000, 0);
    ASSERT_EQ(status, c::CODE_OK);
    EXPECT_NEAR(next[0], 0.1, 1e-12);
    auto [a, b, derivative_status] = client->linearize(state, empty, 0, 100'000'000, 0);
    ASSERT_EQ(derivative_status, c::CODE_OK);
    ASSERT_EQ(a.size(), 225u);
    EXPECT_NEAR(a[6], 0.1, 1e-12);  // dx/dvx in row-major order.
    EXPECT_EQ(b.size(), 0u);
  }
  server->close_adapter_server__();
  ASSERT_TRUE(runtime.deactivate().success);
  ASSERT_TRUE(runtime.cleanup().success);
}
}  // namespace
