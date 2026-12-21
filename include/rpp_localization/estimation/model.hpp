#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <angles/angles.h>

#include <algorithm>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace rpp_localization::estimation
{

using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
using VectorIn = Eigen::Ref<const Vector>;
using VectorOut = Eigen::Ref<Vector>;
using MatrixIn = Eigen::Ref<const Matrix>;
using MatrixOut = Eigen::Ref<Matrix>;
using TimeNs = std::uint64_t;

// Coordinates: Euclidean scalars, scalar angles and unit quaternions (xyzw).
// A quaternion is stored as 4 values with a 3D tangent; covariance and
// increments use the tangent. Quaternion increments are body-frame:
// target = origin * Exp(delta).
class VectorSpace
{
public:
  explicit VectorSpace(Eigen::Index size, std::vector<Eigen::Index> angles = {},
    std::vector<Eigen::Index> quaternions = {})
  : size_(size), angles_(std::move(angles)), quaternions_(std::move(quaternions))
  {
    if (size <= 0) {
      throw std::invalid_argument("Coordinate spaces must have positive dimension");
    }
    std::vector<bool> used(static_cast<std::size_t>(size), false);
    for (const auto index : angles_) {
      if (index < 0 || index >= size || used[static_cast<std::size_t>(index)]) {
        throw std::invalid_argument("Angle coordinates must be unique indices within the space");
      }
      used[static_cast<std::size_t>(index)] = true;
    }
    std::sort(quaternions_.begin(), quaternions_.end());
    for (const auto offset : quaternions_) {
      for (Eigen::Index axis = 0; axis < 4; ++axis) {
        if (offset < 0 || offset + axis >= size || used[static_cast<std::size_t>(offset + axis)]) {
          throw std::invalid_argument("Quaternion coordinates must be unique blocks within the space");
        }
        used[static_cast<std::size_t>(offset + axis)] = true;
      }
    }
    tangent_size_ = size_ - static_cast<Eigen::Index>(quaternions_.size());
    tangent_.resize(static_cast<std::size_t>(size_));
    Eigen::Index tangent = 0;
    for (Eigen::Index index = 0; index < size_;) {
      if (std::binary_search(quaternions_.begin(), quaternions_.end(), index)) {
        quaternion_tangents_.push_back(tangent);
        for (Eigen::Index axis = 0; axis < 4; ++axis) {tangent_[static_cast<std::size_t>(index + axis)] = -1;}
        index += 4; tangent += 3;
      } else {
        tangent_[static_cast<std::size_t>(index++)] = tangent++;
      }
    }
  }

  // Stored width.
  Eigen::Index size() const { return size_; }
  // Increment and covariance width.
  Eigen::Index tangent_size() const { return tangent_size_; }
  const std::vector<Eigen::Index>& angles() const { return angles_; }
  const std::vector<Eigen::Index>& quaternions() const { return quaternions_; }
  // Tangent index of a scalar stored coordinate; -1 inside a quaternion.
  Eigen::Index tangent_index(Eigen::Index stored) const {return tangent_[static_cast<std::size_t>(stored)];}

  void normalize(VectorOut value) const
  {
    for (const auto index : angles_) {
      value(index) = ::angles::normalize_angle(value(index));
    }
    for (const auto offset : quaternions_) {
      value.segment<4>(offset).normalize();
    }
  }

  // delta has tangent width.
  void difference(VectorIn origin, VectorIn target, VectorOut delta) const
  {
    if (quaternions_.empty()) {
      delta = target - origin;
      normalize(delta);
      return;
    }
    for (Eigen::Index index = 0; index < size_; ++index) {
      const auto t = tangent_index(index);
      if (t >= 0) {delta(t) = target(index) - origin(index);}
    }
    for (const auto index : angles_) {
      const auto t = tangent_index(index);
      delta(t) = ::angles::normalize_angle(delta(t));
    }
    for (std::size_t block = 0; block < quaternions_.size(); ++block) {
      delta.segment<3>(quaternion_tangents_[block]) =
        log(quaternion(origin, quaternions_[block]).conjugate() * quaternion(target, quaternions_[block]));
    }
  }

  // delta has tangent width.
  void retract(VectorIn origin, VectorIn delta, VectorOut next) const
  {
    perturb(origin, delta, next);
    normalize(next);
  }

  // Retract scale * delta without wrapping angles, as UKF sigma points require.
  void perturb(VectorIn origin, VectorIn delta, VectorOut next, double scale = 1.0) const
  {
    if (quaternions_.empty()) {
      next = origin + scale * delta;
      return;
    }
    next = origin;
    for (Eigen::Index index = 0; index < size_; ++index) {
      const auto t = tangent_index(index);
      if (t >= 0) {next(index) += scale * delta(t);}
    }
    for (std::size_t block = 0; block < quaternions_.size(); ++block) {
      const Eigen::Vector3d rotation = scale * delta.segment<3>(quaternion_tangents_[block]);
      const auto q = quaternion(origin, quaternions_[block]) * exp(rotation);
      next.segment<4>(quaternions_[block]) = q.normalized().coeffs();
    }
  }

  void mean(MatrixIn points, VectorIn weights, VectorOut result) const
  {
    result.setZero();
    for (Eigen::Index point = 0; point < points.cols(); ++point) {
      result.noalias() += weights(point) * points.col(point);
    }
    // Preserve the existing UKF's mean around the central sigma point.
    for (const auto index : angles_) {
      double offset = 0.0;
      for (Eigen::Index point = 1; point < points.cols(); ++point) {
        offset += weights(point) * ::angles::normalize_angle(points(index, point) - points(index, 0));
      }
      result(index) = ::angles::normalize_angle(points(index, 0) + offset);
    }
    // Quaternions average their body-frame increments around the central point.
    for (const auto block : quaternions_) {
      const Eigen::Quaterniond center = quaternion(points.col(0), block);
      Eigen::Vector3d offset = Eigen::Vector3d::Zero();
      for (Eigen::Index point = 1; point < points.cols(); ++point) {
        offset += weights(point) * log(center.conjugate() * quaternion(points.col(point), block));
      }
      result.segment<4>(block) = (center * exp(offset)).normalized().coeffs();
    }
  }

  static Eigen::Quaterniond exp(const Eigen::Vector3d& rotation)
  {
    const double angle = rotation.norm();
    if (angle < 1e-12) {
      return Eigen::Quaterniond(1.0, 0.5 * rotation.x(), 0.5 * rotation.y(), 0.5 * rotation.z()).normalized();
    }
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation / angle));
  }

  static Eigen::Vector3d log(const Eigen::Quaterniond& value)
  {
    // Shortest rotation: q and -q are the same orientation.
    const Eigen::Quaterniond q = value.w() < 0.0 ? Eigen::Quaterniond(-value.coeffs()) : value;
    const double sine = q.vec().norm();
    if (sine < 1e-12) {return 2.0 * q.vec();}
    return 2.0 * std::atan2(sine, q.w()) * q.vec() / sine;
  }

private:
  static Eigen::Quaterniond quaternion(VectorIn value, Eigen::Index offset)
  {
    return Eigen::Quaterniond(value(offset + 3), value(offset), value(offset + 1), value(offset + 2));
  }

  Eigen::Index size_;
  Eigen::Index tangent_size_{0};
  std::vector<Eigen::Index> angles_;
  std::vector<Eigen::Index> quaternions_;
  std::vector<Eigen::Index> quaternion_tangents_;
  std::vector<Eigen::Index> tangent_;
};

// Models own configuration and optional scratch, never a live estimate. Calls
// write prepared outputs, preserve their dimensions, and return false on failure.
// A configured model must outlive its filters and be called serially.
class ProcessModel
{
public:
  virtual ~ProcessModel() = default;
  virtual const VectorSpace& state_space() const = 0;
  virtual Eigen::Index input_size() const = 0;
  virtual bool predict(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, VectorOut next) const = 0;
  virtual bool linearize(VectorIn state, VectorIn input, TimeNs time, TimeNs dt,
    TimeNs input_dt, MatrixOut a) const = 0;

  virtual bool predict_and_linearize(VectorIn state, VectorIn input, TimeNs time,
    TimeNs dt, TimeNs input_dt, VectorOut next, MatrixOut a) const
  {
    return predict(state, input, time, dt, input_dt, next) &&
           linearize(state, input, time, dt, input_dt, a);
  }
};

// Explicit native capability: every output is exactly one state coordinate,
// independent of time/input, with matching Euclidean or scalar-angle semantics.
// Field names and a Jacobian at one state do not establish this contract.
class NativeStateObservation
{
public:
  virtual ~NativeStateObservation() = default;
  virtual std::vector<Eigen::Index> observation_state_indices() const = 0;
};

class ObservationModel
{
public:
  virtual ~ObservationModel() = default;
  virtual Eigen::Index state_size() const = 0;
  virtual Eigen::Index input_size() const = 0;
  virtual const VectorSpace& observation_space() const = 0;
  // Immutable after preparation. nullptr retains the general observation path.
  virtual const std::vector<Eigen::Index>* state_projection() const noexcept {return nullptr;}
  virtual bool observe(VectorIn state, VectorIn input, TimeNs time,
    TimeNs input_dt, VectorOut values) const = 0;
  virtual bool jacobian(VectorIn state, VectorIn input, TimeNs time,
    TimeNs input_dt, MatrixOut h) const = 0;
};

struct ObservationBinding
{
  const ObservationModel* model;
  double mahalanobis_threshold;
  // Prepared estimator bindings may provide a stable value shared by filter workspaces.
  const double * live_threshold{nullptr};

  double gating_threshold() const noexcept
  {return live_threshold ? *live_threshold : mahalanobis_threshold;}
};

// A configured state-subset observation, including angular residual routing.
class StateSubsetObservation final : public ObservationModel
{
public:
  StateSubsetObservation(const VectorSpace& state, std::vector<Eigen::Index> indices)
  : state_size_(state.size()), indices_(std::move(indices)),
    space_(make_space(state, indices_)) {}

  Eigen::Index state_size() const override { return state_size_; }
  Eigen::Index input_size() const override { return 0; }
  const VectorSpace& observation_space() const override { return space_; }
  const std::vector<Eigen::Index>* state_projection() const noexcept override {return &indices_;}

  bool observe(VectorIn state, VectorIn, TimeNs, TimeNs, VectorOut values) const override
  {
    for (std::size_t index = 0; index < indices_.size(); ++index) {
      values(static_cast<Eigen::Index>(index)) = state(indices_[index]);
    }
    return true;
  }

  bool jacobian(VectorIn, VectorIn, TimeNs, TimeNs, MatrixOut h) const override
  {
    h.setZero();
    for (std::size_t index = 0; index < indices_.size(); ++index) {
      h(static_cast<Eigen::Index>(index), indices_[index]) = 1.0;
    }
    return true;
  }

private:
  static VectorSpace make_space(const VectorSpace& state, const std::vector<Eigen::Index>& indices)
  {
    std::vector<bool> used(static_cast<std::size_t>(state.size()), false);
    std::vector<Eigen::Index> angles;
    for (std::size_t index = 0; index < indices.size(); ++index) {
      const auto axis = indices[index];
      if (axis < 0 || axis >= state.size() || used[static_cast<std::size_t>(axis)]) {
        throw std::invalid_argument("Observation indices must be unique state coordinates");
      }
      used[static_cast<std::size_t>(axis)] = true;
      if (state.tangent_index(axis) < 0) {
        throw std::invalid_argument("Observation indices cannot select quaternion components");
      }
      for (const auto angle : state.angles()) {
        if (axis == angle) {
          angles.push_back(static_cast<Eigen::Index>(index));
        }
      }
    }
    return VectorSpace(static_cast<Eigen::Index>(indices.size()), std::move(angles));
  }

  Eigen::Index state_size_;
  std::vector<Eigen::Index> indices_;
  VectorSpace space_;
};

}  // namespace rpp_localization::estimation
