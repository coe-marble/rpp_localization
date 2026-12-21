#pragma once

#include "rpp_localization/estimation/filter.hpp"
#include "rpp_localization/estimation/inertial.hpp"
#include "rpp_localization/estimation/prepared_algebra.hpp"

#include <Eigen/Cholesky>

namespace rpp_localization::estimation
{

// Right-invariant EKF on the inertial state of inertial.hpp. The covariance
// is kept in layout tangent coordinates and mapped to the invariant error for
// each step, so checkpoints and replay need no extra history.
class InvariantEkf final : public GaussianFilter
{
  using Square = inertial::Square;
public:
  InvariantEkf(const ProcessModel& process, const std::vector<ObservationBinding>& observations,
    double gravity, ExecutionMetrics* metrics = nullptr)
  : GaussianFilter(process, metrics), gravity_(gravity)
  {
    if (size_ != inertial::stored_size || tangent_size_ != inertial::tangent_size ||
      input_size_ != inertial::input_size || !space_.angles().empty() || space_.quaternions().size() != 1 ||
      space_.quaternions().front() != inertial::quaternion)
    {
      throw std::invalid_argument("The invariant EKF requires the inertial state and IMU input layout");
    }
    if (!std::isfinite(gravity) || gravity < 0.0) {throw std::invalid_argument("Gravity must be finite and nonnegative");}
    corrections_.reserve(observations.size());
    for (const auto& binding : observations) {
      validate_binding(binding);
      corrections_.emplace_back(binding);
    }
  }

  Status predict(VectorIn input, MatrixIn process_covariance, TimeNs time,
    TimeNs dt, TimeNs input_dt = 0) override
  {
    if (metrics_) {++metrics_->core_predictions;}
    const auto status = prediction_input(input, process_covariance, time, dt);
    if (status != Status::ok) {return status;}
    if (!evaluate([&] {return process_.predict(state_, input, time_, dt, input_dt, next_state_);})) {
      return Status::model_failure;
    }
    if (!next_state_.allFinite()) {return Status::numerical_failure;}
    space_.normalize(next_state_);
    // Q is discrete and given in layout coordinates, like the state covariance.
    const auto before = inertial::group(state_);
    inertial::to_invariant(before, inverse_);
    inertial::transition(before, gravity_, static_cast<double>(dt) * 1e-9, phi_);
    work_ = covariance_;
    work_ += process_covariance;
    invariant_.noalias() = inverse_ * work_ * inverse_.transpose();
    work_.noalias() = phi_ * invariant_ * phi_.transpose();
    inertial::to_layout(inertial::group(next_state_), map_);
    invariant_.noalias() = map_ * work_ * map_.transpose();
    next_covariance_ = invariant_;
    symmetrize(next_covariance_);
    if (!valid_candidate()) {return Status::numerical_failure;}
    commit(time);
    return Status::ok;
  }

  Status correct(std::size_t observation, VectorIn measurement, MatrixIn measurement_covariance,
    VectorIn input, TimeNs time, TimeNs input_dt = 0) override
  {
    if (metrics_) {++metrics_->core_corrections;}
    if (observation >= corrections_.size()) {return Status::invalid_input;}
    auto& work = corrections_[observation];
    const auto status = correction_input(work.space, work.input_size,
      measurement, measurement_covariance, input, time);
    if (status != Status::ok) {return status;}
    if (metrics_ && time < time_) {++metrics_->late_measurements;}
    if (!evaluate([&] {
        return work.binding.model->observe(state_, input, time_, input_dt, work.predicted) &&
               work.binding.model->jacobian(state_, input, time_, input_dt, work.h);
      })) {return Status::model_failure;}
    if (!work.predicted.allFinite() || !work.h.allFinite()) {return Status::numerical_failure;}
    work.space.difference(work.predicted, measurement, work.innovation);
    // H in invariant coordinates is the layout Jacobian times d(layout)/d(xi).
    const auto current = inertial::group(state_);
    inertial::to_layout(current, map_);
    inertial::to_invariant(current, inverse_);
    work_ = covariance_;
    invariant_.noalias() = inverse_ * work_ * inverse_.transpose();
    work.hi.noalias() = work.h * map_;
    work.pht.noalias() = invariant_ * work.hi.transpose();
    work.s.noalias() = work.hi * work.pht;
    work.s += measurement_covariance;
    symmetrize(work.s);
    if (!work.s.allFinite() || !work.innovation.allFinite()) {return Status::numerical_failure;}
    work.ldlt.compute(work.s);
    if (work.ldlt.info() != Eigen::Success || !work.ldlt.vectorD().allFinite() ||
      work.ldlt.vectorD().minCoeff() <= 0.0) {return Status::numerical_failure;}
    work.weighted = work.ldlt.solve(work.innovation);
    const double squared_distance = work.innovation.dot(work.weighted);
    if (!work.weighted.allFinite() || !std::isfinite(squared_distance) || squared_distance < 0.0) {
      return Status::numerical_failure;
    }
    if (!gate(squared_distance, work.binding.gating_threshold())) {return Status::gated;}
    solve_transposed(work.ldlt, work.pht, work.gain_transpose, work.weighted);
    work.gain = work.gain_transpose.transpose();
    error_.noalias() = work.gain * work.innovation;
    inertial::apply(state_, error_, next_state_);
    space_.normalize(next_state_);
    // Joseph form in invariant coordinates.
    residual_.setIdentity();
    residual_.noalias() -= work.gain * work.hi;
    work_.noalias() = residual_ * invariant_ * residual_.transpose();
    work.kr.noalias() = work.gain * measurement_covariance;
    work_.noalias() += work.kr * work.gain.transpose();
    inertial::to_layout(inertial::group(next_state_), map_);
    invariant_.noalias() = map_ * work_ * map_.transpose();
    next_covariance_ = invariant_;
    symmetrize(next_covariance_);
    if (!valid_candidate()) {return Status::numerical_failure;}
    commit(time_);
    return Status::ok;
  }

private:
  struct Correction
  {
    explicit Correction(const ObservationBinding& value)
    : binding(value), space(value.model->observation_space()), input_size(value.model->input_size()),
      predicted(space.size()), innovation(space.tangent_size()), weighted(space.tangent_size()),
      h(space.tangent_size(), inertial::tangent_size), hi(space.tangent_size(), inertial::tangent_size),
      pht(inertial::tangent_size, space.tangent_size()), s(space.tangent_size(), space.tangent_size()),
      ldlt(space.tangent_size()), gain(inertial::tangent_size, space.tangent_size()),
      gain_transpose(space.tangent_size(), inertial::tangent_size),
      kr(inertial::tangent_size, space.tangent_size())
    {}

    ObservationBinding binding;
    VectorSpace space;
    Eigen::Index input_size;
    Vector predicted, innovation, weighted;
    Matrix h, hi, pht, s;
    Eigen::LDLT<Matrix> ldlt;
    Matrix gain, gain_transpose, kr;
  };

  double gravity_;
  Square map_, inverse_, phi_, invariant_, work_, residual_;
  inertial::Error error_;
  std::vector<Correction> corrections_;
};

}  // namespace rpp_localization::estimation
