#pragma once

#include <rpp_cpp/plugin.hpp>
#include <rpp_plugin_types/rpp_interfaces/Model.hpp>
#include <rpp_schema/rpp_interfaces/ModelDesc.hpp>
#include <capnp_gen/rpp_interfaces/model/constants.capnp.h>

#include <rpp_localization/estimation/inertial.hpp>
#include <rpp_localization/estimation/rpp_support.hpp>

#include <limits>
#include <optional>
#include <tuple>

// Strapdown IMU model. The state is position, quaternion attitude, body
// velocity and the IMU biases; the IMU sample is the input. Observations are
// position, roll/pitch/yaw and body velocity, as published by the ROS sources.
class InertialModel final : public rpp_interfaces::Model
{
  using Vector = rpp_localization::estimation::Vector;
  using Matrix = rpp_localization::estimation::Matrix;
  using Pool = rpp_localization::estimation::shared::OutputPool;
  using Description = rpp_schema::rpp_interfaces::ModelDesc;
  using Square = rpp_localization::estimation::inertial::Square;
  static constexpr Eigen::Index n = rpp_localization::estimation::inertial::tangent_size;
  static constexpr Eigen::Index stored = rpp_localization::estimation::inertial::stored_size;
  static constexpr Eigen::Index inputs = rpp_localization::estimation::inertial::input_size;
  static constexpr Eigen::Index observed = 9;
public:
  using Result = std::tuple<rpp::ListConst<double>, std::uint8_t>;
  using Derivatives = std::tuple<rpp::ListConst<double>, rpp::ListConst<double>, std::uint8_t>;
  using ParameterDescription = rpp::params::ParameterDescription;
  RPP_PARAMETERS(
    ParameterDescription::create<std::string>("world_frame", "map"),
    ParameterDescription::create<std::string>("body_frame", "base_link"),
    ParameterDescription::create<std::string>("resource", "base"),
    ParameterDescription::create<std::string>("input_resource", "base"),
    ParameterDescription::create<std::string>("bias_resource", "imu"),
    ParameterDescription::create<double>("gravity", 9.80665)
  )

  rpp::CallbackResult on_configure(const rpp::ComponentContext& context) override
  {
    if (active_) {return rpp::CallbackResult::failure("Deactivate the model before configuration");}
    configured_ = false;
    const auto world = context.get_parameter<std::string>("world_frame");
    const auto body = context.get_parameter<std::string>("body_frame");
    const auto resource = context.get_parameter<std::string>("resource");
    const auto input = context.get_parameter<std::string>("input_resource");
    const auto bias = context.get_parameter<std::string>("bias_resource");
    gravity_ = context.get_parameter<double>("gravity");
    if (world.empty() || body.empty() || resource.empty() || input.empty() || bias.empty() || bias == resource) {
      return rpp::CallbackResult::failure("Model frames and resources must be nonempty; biases need their own resource");
    }
    if (!std::isfinite(gravity_) || gravity_ < 0.0) {return rpp::CallbackResult::failure("Gravity must be finite and nonnegative");}
    namespace c = rpp_interfaces::contract;
    state_layout_ = rpp_interfaces::FieldLayout(std::vector<rpp_interfaces::Field>{
        {resource + ".position", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_POSITION, 3, world, body, resource},
        {resource + ".orientation", c::COORDINATE_QUATERNION, c::QUANTITY_ORIENTATION, 4, world, body, resource},
        {resource + ".velocity", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_VELOCITY, 3, body, body, resource},
        {bias + ".gyro_bias", c::COORDINATE_EUCLIDEAN, c::QUANTITY_ANGULAR_VELOCITY, 3, body, body, bias},
        {bias + ".accel_bias", c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_ACCELERATION, 3, body, body, bias}});
    std::vector<rpp_interfaces::Field> fields;
    for (const auto* name : {"vroll", "vpitch", "vyaw"}) {
      fields.push_back({input + "." + name, c::COORDINATE_EUCLIDEAN, c::QUANTITY_ANGULAR_VELOCITY, 1, body, body, input});
    }
    for (const auto* name : {"ax", "ay", "az"}) {
      fields.push_back({input + "." + name, c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_ACCELERATION, 1, body, body, input});
    }
    input_layout_ = rpp_interfaces::FieldLayout(std::move(fields));
    fields.clear();
    for (const auto* name : {"x", "y", "z"}) {
      fields.push_back({resource + "." + name, c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_POSITION, 1, world, body, resource});
    }
    for (const auto* name : {"roll", "pitch", "yaw"}) {
      fields.push_back({resource + "." + name, c::COORDINATE_CONTINUOUS_ANGLE, c::QUANTITY_ANGULAR_POSITION, 1, world, body, resource});
    }
    for (const auto* name : {"vx", "vy", "vz"}) {
      fields.push_back({resource + "." + name, c::COORDINATE_EUCLIDEAN, c::QUANTITY_LINEAR_VELOCITY, 1, body, body, resource});
    }
    observation_layout_ = rpp_interfaces::FieldLayout(std::move(fields));
    space_.emplace(rpp_localization::estimation::shared::vector_space(state_layout_));
    observation_space_.emplace(rpp_localization::estimation::shared::vector_space(observation_layout_));
    state_.resize(stored); input_.resize(inputs); other_.resize(stored); value_.resize(stored);
    delta_.resize(n); observation_.resize(observed); observation_other_.resize(observed);
    observation_delta_.resize(observed);
    a_.resize(n, n); b_.resize(n, inputs); h_.resize(observed, n); hb_.resize(observed, inputs);
    states_.prepare(stored); deltas_.prepare(n); observations_.prepare(observed);
    derivatives_.prepare(n * n, n * inputs); observation_derivatives_.prepare(observed * n, observed * inputs);
    configured_ = true;
    return {};
  }

  Description::Const getDesc() override
  {
    if (!configured_) {throw std::logic_error("Configure the model first");}
    Description result;
    auto state = result.state(); state_layout_.write(state);
    auto input = result.inputs(); input_layout_.write(input);
    auto prediction = result.prediction(); state_layout_.write(prediction);
    auto observation = result.observations(); observation_layout_.write(observation);
    namespace c = rpp_interfaces::contract;
    result.features() = c::MODEL_PREDICT | c::MODEL_LINEARIZE | c::MODEL_OBSERVE |
      c::MODEL_OBSERVATION_JACOBIAN;
    return Description::Const(std::move(result));
  }

  Result predict(rpp::ListConst<double> state, rpp::ListConst<double> input,
    std::uint64_t time, std::uint64_t dt, std::uint64_t) override
  {
    namespace c = rpp_interfaces::contract;
    if (!active_) {return failure(c::CODE_NOT_READY);}
    if (dt > std::numeric_limits<std::uint64_t>::max() - time || !read(state, input)) {return failure(c::CODE_INVALID_INPUT);}
    rpp_localization::estimation::inertial::propagate(state_, input_, gravity_, seconds(dt), value_);
    return write(states_, value_);
  }

  // A in layout coordinates, from the invariant transition: T(next) * Phi * T(state)^-1.
  Derivatives linearize(rpp::ListConst<double> state, rpp::ListConst<double> input,
    std::uint64_t time, std::uint64_t dt, std::uint64_t) override
  {
    namespace c = rpp_interfaces::contract;
    namespace i = rpp_localization::estimation::inertial;
    if (!active_) {return derivative_failure(derivatives_, c::CODE_NOT_READY);}
    if (dt > std::numeric_limits<std::uint64_t>::max() - time || !read(state, input)) {
      return derivative_failure(derivatives_, c::CODE_INVALID_INPUT);
    }
    i::propagate(state_, input_, gravity_, seconds(dt), value_);
    const auto before = i::group(state_);
    i::to_invariant(before, inverse_);
    i::transition(before, gravity_, seconds(dt), phi_);
    i::to_layout(i::group(value_), map_);
    a_ = map_ * phi_ * inverse_;
    b_.setZero();
    return derivative_write(derivatives_, a_, b_);
  }

  Result retract(rpp::ListConst<double> state, rpp::ListConst<double> delta) override
  {
    namespace c = rpp_interfaces::contract;
    namespace s = rpp_localization::estimation::shared;
    if (!active_) {return failure(c::CODE_NOT_READY);}
    if (!s::read(state, state_) || !s::read(delta, delta_)) {return failure(c::CODE_INVALID_INPUT);}
    space_->retract(state_, delta_, value_);
    return write(states_, value_);
  }

  Result difference(rpp::ListConst<double> origin, rpp::ListConst<double> target) override
  {
    namespace c = rpp_interfaces::contract;
    namespace s = rpp_localization::estimation::shared;
    if (!active_) {return failure(c::CODE_NOT_READY);}
    if (!s::read(origin, state_) || !s::read(target, other_)) {return failure(c::CODE_INVALID_INPUT);}
    space_->difference(state_, other_, delta_);
    return write(deltas_, delta_);
  }

  Result observe(rpp::ListConst<double> state, rpp::ListConst<double> input,
    std::uint64_t, std::uint64_t) override
  {
    namespace c = rpp_interfaces::contract;
    namespace i = rpp_localization::estimation::inertial;
    if (!active_) {return failure(c::CODE_NOT_READY);}
    if (!read(state, input)) {return failure(c::CODE_INVALID_INPUT);}
    const auto current = i::group(state_);
    observation_.head<3>() = current.position;
    observation_.segment<3>(3) = i::euler(current.rotation);
    observation_.tail<3>() = state_.segment<3>(i::velocity);
    return write(observations_, observation_);
  }

  Derivatives observationJacobian(rpp::ListConst<double> state, rpp::ListConst<double> input,
    std::uint64_t, std::uint64_t) override
  {
    namespace c = rpp_interfaces::contract;
    namespace i = rpp_localization::estimation::inertial;
    if (!active_) {return derivative_failure(observation_derivatives_, c::CODE_NOT_READY);}
    if (!read(state, input)) {return derivative_failure(observation_derivatives_, c::CODE_INVALID_INPUT);}
    h_.setZero(); hb_.setZero();
    h_.block<3, 3>(0, i::tangent_position).setIdentity();
    h_.block<3, 3>(3, i::tangent_rotation) = i::euler_rates(i::euler(i::group(state_).rotation));
    h_.block<3, 3>(6, i::tangent_velocity).setIdentity();
    return derivative_write(observation_derivatives_, h_, hb_);
  }

  Result observationDifference(rpp::ListConst<double> origin, rpp::ListConst<double> target) override
  {
    namespace c = rpp_interfaces::contract;
    namespace s = rpp_localization::estimation::shared;
    if (!active_) {return failure(c::CODE_NOT_READY);}
    if (!s::read(origin, observation_) || !s::read(target, observation_other_)) {return failure(c::CODE_INVALID_INPUT);}
    observation_space_->difference(observation_, observation_other_, observation_delta_);
    return write(observations_, observation_delta_);
  }

  Result inverseDynamics(rpp::ListConst<double>, rpp::ListConst<double>) override
  {return failure(rpp_interfaces::contract::CODE_UNSUPPORTED);}

  rpp::CallbackResult on_activate() override
  {
    if (!configured_) {return rpp::CallbackResult::failure("Configure the model first");}
    active_ = true;
    return {};
  }
  rpp::CallbackResult on_deactivate() override {active_ = false; return {};}
  rpp::CallbackResult on_cleanup() override
  {
    active_ = configured_ = false;
    states_.clear(); deltas_.clear(); observations_.clear();
    derivatives_.clear(); observation_derivatives_.clear();
    space_.reset(); observation_space_.reset();
    return {};
  }

private:
  static double seconds(std::uint64_t dt) {return static_cast<double>(dt) * 1e-9;}
  bool read(rpp::ListConst<double> state, rpp::ListConst<double> input)
  {
    namespace s = rpp_localization::estimation::shared;
    return s::read(state, state_) && s::read(input, input_);
  }
  Result failure(std::uint8_t code) const {return {states_.empty(), code};}
  Derivatives derivative_failure(const Pool& pool, std::uint8_t code) const
  {return {pool.empty(), pool.empty(), code};}
  Result write(Pool& pool, const Vector& value)
  {
    namespace c = rpp_interfaces::contract;
    if (!value.allFinite()) {return failure(c::CODE_INFEASIBLE);}
    const auto slot = pool.acquire();
    if (slot == Pool::unavailable) {return failure(c::CODE_BUDGET_EXCEEDED);}
    rpp_localization::estimation::shared::write_vector(value, pool.first(slot));
    return {pool.first_view(slot), c::CODE_OK};
  }
  Derivatives derivative_write(Pool& pool, const Matrix& a, const Matrix& b)
  {
    namespace c = rpp_interfaces::contract;
    if (!a.allFinite() || !b.allFinite()) {return derivative_failure(pool, c::CODE_INFEASIBLE);}
    const auto slot = pool.acquire();
    if (slot == Pool::unavailable) {return derivative_failure(pool, c::CODE_BUDGET_EXCEEDED);}
    rpp_localization::estimation::shared::write_matrix(a, pool.first(slot));
    rpp_localization::estimation::shared::write_matrix(b, pool.second(slot));
    return {pool.first_view(slot), pool.second_view(slot), c::CODE_OK};
  }

  rpp_interfaces::FieldLayout state_layout_, input_layout_, observation_layout_;
  std::optional<rpp_localization::estimation::VectorSpace> space_, observation_space_;
  Vector state_, input_, other_, value_, delta_, observation_, observation_other_, observation_delta_;
  Matrix a_, b_, h_, hb_;
  Square map_, inverse_, phi_;
  Pool states_, deltas_, observations_, derivatives_, observation_derivatives_;
  double gravity_{9.80665};
  bool configured_{false}, active_{false};
};
