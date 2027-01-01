#ifndef THRUSTER_DRIVER__OMNI_DYNAMICS_HPP_
#define THRUSTER_DRIVER__OMNI_DYNAMICS_HPP_

#include <array>
#include <cstddef>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace njord::thruster_controller
{
// Planar rigid body at its centre of mass. Velocity is expressed in base_link.
struct OmniDynamicsParameters
{
  double mass_kg;
  double yaw_inertia_kg_m2;
  std::array<double, 3> response_rate_per_sec;
  std::array<double, 3> linear_damping;
};

inline std::array<double, 3> omniDynamicsWrench(
  const OmniDynamicsParameters & p, const std::array<double, 3> & reference,
  const std::array<double, 3> & measured)
{
  if (!std::isfinite(p.mass_kg) || p.mass_kg <= 0.0 ||
    !std::isfinite(p.yaw_inertia_kg_m2) || p.yaw_inertia_kg_m2 <= 0.0)
  {
    throw std::invalid_argument("mass and yaw inertia must be positive and finite");
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(p.response_rate_per_sec[i]) || p.response_rate_per_sec[i] <= 0.0 ||
      !std::isfinite(p.linear_damping[i]) || p.linear_damping[i] < 0.0 ||
      !std::isfinite(reference[i]) || !std::isfinite(measured[i]))
    {
      throw std::invalid_argument("invalid dynamics input");
    }
  }
  const double ax = p.response_rate_per_sec[0] * (reference[0] - measured[0]);
  const double ay = p.response_rate_per_sec[1] * (reference[1] - measured[1]);
  const double ar = p.response_rate_per_sec[2] * (reference[2] - measured[2]);
  return {p.mass_kg * (ax - measured[2] * measured[1]) + p.linear_damping[0] * measured[0],
    p.mass_kg * (ay + measured[2] * measured[0]) + p.linear_damping[1] * measured[1],
    p.yaw_inertia_kg_m2 * ar + p.linear_damping[2] * measured[2]};
}

// Black-box body model: velocity_dot = A*velocity + B*duty + bias.
// Row-major B maps the three signed wheel duties to body acceleration.
inline std::array<double, 3> identifiedDynamicsDuty(
  const std::array<double, 9> & a, const std::array<double, 9> & b,
  const std::array<double, 3> & bias, const std::array<double, 3> & rate,
  const std::array<double, 3> & reference, const std::array<double, 3> & measured)
{
  double matrix[3][4]{};
  double scale = 0.0;
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(rate[i]) || rate[i] <= 0.0 || !std::isfinite(bias[i]) ||
      !std::isfinite(reference[i]) || !std::isfinite(measured[i])) {
      throw std::invalid_argument("invalid identified dynamics input");
    }
    matrix[i][3] = rate[i] * (reference[i] - measured[i]) - bias[i];
    for (size_t j = 0; j < 3; ++j) {
      if (!std::isfinite(a[i * 3 + j]) || !std::isfinite(b[i * 3 + j])) {
        throw std::invalid_argument("invalid identified dynamics matrix");
      }
      matrix[i][j] = b[i * 3 + j];
      scale = std::max(scale, std::abs(matrix[i][j]));
      matrix[i][3] -= a[i * 3 + j] * measured[j];
    }
  }
  if (!(scale > 0.0)) throw std::invalid_argument("unidentified input matrix");
  for (size_t col = 0; col < 3; ++col) {
    size_t pivot = col;
    for (size_t row = col + 1; row < 3; ++row) {
      if (std::abs(matrix[row][col]) > std::abs(matrix[pivot][col])) pivot = row;
    }
    if (std::abs(matrix[pivot][col]) <= scale * 1e-6) {
      throw std::invalid_argument("input matrix is singular or ill-conditioned");
    }
    if (pivot != col) for (size_t j = col; j < 4; ++j) std::swap(matrix[col][j], matrix[pivot][j]);
    const double divisor = matrix[col][col];
    for (size_t j = col; j < 4; ++j) matrix[col][j] /= divisor;
    for (size_t row = 0; row < 3; ++row) {
      if (row == col) continue;
      const double multiplier = matrix[row][col];
      for (size_t j = col; j < 4; ++j) matrix[row][j] -= multiplier * matrix[col][j];
    }
  }
  std::array<double, 3> duty{matrix[0][3], matrix[1][3], matrix[2][3]};
  for (double value : duty) if (!std::isfinite(value)) throw std::invalid_argument("invalid model output");
  return duty;
}
}  // namespace njord::thruster_controller
#endif
