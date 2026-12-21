#pragma once

#include "rpp_localization/estimation/model.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

// Inertial navigation state shared by InertialModel and the invariant EKF.
// World z points up; a level IMU at rest reads +gravity on its z axis.
namespace rpp_localization::estimation::inertial
{
using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Square = Eigen::Matrix<double, 15, 15>;
using Error = Eigen::Matrix<double, 15, 1>;

// Stored: position, quaternion xyzw (body to world), body velocity, gyro bias, accel bias.
constexpr Eigen::Index stored_size = 16, tangent_size = 15, input_size = 6;
constexpr Eigen::Index position = 0, quaternion = 3, velocity = 7, gyro_bias = 10, accel_bias = 13;
// Layout tangent: position, body rotation, body velocity, gyro bias, accel bias.
constexpr Eigen::Index tangent_position = 0, tangent_rotation = 3, tangent_velocity = 6;
constexpr Eigen::Index tangent_gyro_bias = 9, tangent_accel_bias = 12;
// Right-invariant error: world rotation, velocity, position, then the biases.
constexpr Eigen::Index error_rotation = 0, error_velocity = 3, error_position = 6;
constexpr Eigen::Index error_gyro_bias = 9, error_accel_bias = 12;

inline Matrix3 skew(const Vector3& value)
{
  Matrix3 result;
  result << 0.0, -value.z(), value.y(), value.z(), 0.0, -value.x(), -value.y(), value.x(), 0.0;
  return result;
}

inline Matrix3 rotation_exp(const Vector3& rotation)
{
  const double angle = rotation.norm();
  if (angle < 1e-9) {return Matrix3::Identity() + skew(rotation);}
  return Eigen::AngleAxisd(angle, rotation / angle).toRotationMatrix();
}

// Left Jacobian of SO(3), which maps the SE_2(3) translation parts.
inline Matrix3 left_jacobian(const Vector3& rotation)
{
  const double angle = rotation.norm();
  const Matrix3 w = skew(rotation);
  if (angle < 1e-6) {return Matrix3::Identity() + 0.5 * w;}
  const double a = (1.0 - std::cos(angle)) / (angle * angle);
  const double b = (angle - std::sin(angle)) / (angle * angle * angle);
  return Matrix3::Identity() + a * w + b * w * w;
}

// World frame pose and velocity.
struct Group
{
  Matrix3 rotation;
  Vector3 velocity, position;
};

inline Group group(VectorIn state)
{
  const Eigen::Quaterniond q(state(quaternion + 3), state(quaternion), state(quaternion + 1),
    state(quaternion + 2));
  Group result;
  result.rotation = q.normalized().toRotationMatrix();
  result.velocity = result.rotation * state.segment<3>(velocity);
  result.position = state.segment<3>(position);
  return result;
}

// Writes the group part and keeps the biases of `state`.
inline void store(const Group& value, VectorOut state)
{
  const Eigen::Quaterniond q = Eigen::Quaterniond(value.rotation).normalized();
  state.segment<3>(position) = value.position;
  state(quaternion) = q.x(); state(quaternion + 1) = q.y();
  state(quaternion + 2) = q.z(); state(quaternion + 3) = q.w();
  state.segment<3>(velocity) = value.rotation.transpose() * value.velocity;
}

// Layout tangent from invariant error, delta = T * xi.
inline void to_layout(const Group& value, Square& t)
{
  t.setZero();
  t.block<3, 3>(tangent_position, error_position).setIdentity();
  t.block<3, 3>(tangent_position, error_rotation) = -skew(value.position);
  t.block<3, 3>(tangent_rotation, error_rotation) = value.rotation.transpose();
  t.block<3, 3>(tangent_velocity, error_velocity) = value.rotation.transpose();
  t.block<6, 6>(tangent_gyro_bias, error_gyro_bias).setIdentity();
}

// Inverse of to_layout, xi = T^-1 * delta.
inline void to_invariant(const Group& value, Square& t)
{
  t.setZero();
  t.block<3, 3>(error_rotation, tangent_rotation) = value.rotation;
  t.block<3, 3>(error_velocity, tangent_velocity) = value.rotation;
  t.block<3, 3>(error_position, tangent_position).setIdentity();
  t.block<3, 3>(error_position, tangent_rotation) = skew(value.position) * value.rotation;
  t.block<6, 6>(error_gyro_bias, tangent_gyro_bias).setIdentity();
}

// Strapdown step with the bias corrected IMU sample held over dt.
inline void propagate(VectorIn state, VectorIn imu, double gravity, double dt, VectorOut next)
{
  const auto current = group(state);
  const Vector3 rate = imu.head<3>() - state.segment<3>(gyro_bias);
  const Vector3 force = imu.tail<3>() - state.segment<3>(accel_bias);
  const Vector3 acceleration = current.rotation * force - Vector3(0.0, 0.0, gravity);
  Group moved;
  moved.rotation = current.rotation * rotation_exp(rate * dt);
  moved.velocity = current.velocity + acceleration * dt;
  moved.position = current.position + current.velocity * dt + 0.5 * acceleration * dt * dt;
  next = state;
  store(moved, next);
}

// Right-invariant error transition about the state before the step. Only the
// bias coupling depends on the state.
inline void transition(const Group& value, double gravity, double dt, Square& phi)
{
  Square dynamics = Square::Zero();
  dynamics.block<3, 3>(error_velocity, error_rotation) = skew(Vector3(0.0, 0.0, -gravity));
  dynamics.block<3, 3>(error_position, error_velocity).setIdentity();
  dynamics.block<3, 3>(error_rotation, error_gyro_bias) = -value.rotation;
  dynamics.block<3, 3>(error_velocity, error_gyro_bias) = -skew(value.velocity) * value.rotation;
  dynamics.block<3, 3>(error_position, error_gyro_bias) = -skew(value.position) * value.rotation;
  dynamics.block<3, 3>(error_velocity, error_accel_bias) = -value.rotation;
  const Square step = dynamics * dt;
  phi = Square::Identity() + step + step * step / 2.0 + step * step * step / 6.0;
}

// Applies exp(xi) on the left of the group and adds the bias errors.
inline void apply(VectorIn state, const Error& xi, VectorOut next)
{
  const auto current = group(state);
  const Vector3 rotation = xi.segment<3>(error_rotation);
  const Matrix3 r = rotation_exp(rotation), j = left_jacobian(rotation);
  Group moved;
  moved.rotation = r * current.rotation;
  moved.velocity = r * current.velocity + j * xi.segment<3>(error_velocity);
  moved.position = r * current.position + j * xi.segment<3>(error_position);
  next = state;
  next.segment<3>(gyro_bias) += xi.segment<3>(error_gyro_bias);
  next.segment<3>(accel_bias) += xi.segment<3>(error_accel_bias);
  store(moved, next);
}

// Roll, pitch and yaw (ZYX) of a rotation from body to world.
inline Vector3 euler(const Matrix3& rotation)
{
  return Vector3(std::atan2(rotation(2, 1), rotation(2, 2)),
    std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0)), std::atan2(rotation(1, 0), rotation(0, 0)));
}

// Derivative of roll, pitch and yaw by a body-frame rotation increment.
inline Matrix3 euler_rates(const Vector3& angles)
{
  const double sr = std::sin(angles.x()), cr = std::cos(angles.x());
  const double tp = std::tan(angles.y()), cp = std::cos(angles.y());
  Matrix3 result;
  result << 1.0, sr * tp, cr * tp, 0.0, cr, -sr, 0.0, sr / cp, cr / cp;
  return result;
}
}  // namespace rpp_localization::estimation::inertial
