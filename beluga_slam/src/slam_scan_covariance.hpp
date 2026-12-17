// Copyright 2026 Ekumen, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cmath>
#include <optional>
#include <vector>

#include <Eigen/Cholesky>

#include <beluga_estimation/common/probability.hpp>
#include <beluga_slam/slam_frontend.hpp>

namespace beluga_slam::detail {

using namespace beluga_estimation;

using BeamJacobian = Matrix<double, 2, 2>;
using BeamSensitivity = Matrix<double, 3, 2>;

/// Differentiate a body-frame Cartesian point with respect to range and bearing.
inline BeamJacobian DifferentiateBeam(const SlamBeam& beam, const SO2d& body_R_sensor) {
  const Vector2d radial{std::cos(beam.bearing_rad), std::sin(beam.bearing_rad)};
  BeamJacobian result;
  result.col(0) = body_R_sensor * radial;
  result.col(1) = body_R_sensor * (beam.range_m * Vector2d{-radial.y(), radial.x()});
  return result;
}

/// Differentiate n^T (Z p - q) for the right perturbation Z Exp(d).
inline Vector3d DifferentiateResidual(const Vector2d& target_point, const Vector2d& normal_in_target) {
  return {
      normal_in_target.x(), normal_in_target.y(),
      normal_in_target.y() * target_point.x() - normal_in_target.x() * target_point.y()};
}

inline std::optional<Matrix3d> SolveMeasurementCovariance(const Matrix3d& normal, const Matrix3d& sensitivity) {
  const Eigen::LLT<Matrix3d> factor(normal);
  if (factor.info() != Eigen::Success || !sensitivity.allFinite()) {
    return std::nullopt;
  }
  const Matrix3d left = factor.solve(sensitivity);
  const Matrix3d covariance = factor.solve(left.transpose()).transpose();
  const Matrix3d symmetric = 0.5 * (covariance + covariance.transpose());
  if (!symmetric.allFinite() || !IsCovarianceMatrix(symmetric)) {
    return std::nullopt;
  }
  return symmetric;
}

/// Fixed associations, PCA normals and IRLS weights. Reused reference beams share noise.
inline std::optional<Matrix3d> ScanMeasurementCovariance(
    const SlamScan& reference,
    const SlamScan& target,
    const std::vector<Vector2d>& target_points,
    const experimental::PointToLineScanMatch_<double>& candidate,
    const SlamFrontend::RangeModel& noise) {
  const auto target_R_reference = candidate.match.reference_T_target->so2().inverse();
  const Vector2d standard_deviation{noise.range_stddev_m, noise.bearing_stddev_rad.value_or(0.0)};
  std::vector<BeamSensitivity> reference_sensitivity(reference.beams.size(), BeamSensitivity::Zero());
  Matrix3d sensitivity = Matrix3d::Zero();
  for (std::size_t i = 0; i < candidate.correspondences.size(); ++i) {
    const auto& point = candidate.correspondences[i];
    if (point.status != experimental::PointToLineAssociation::kUsed) {
      continue;
    }
    const auto ref_index = *point.reference_index;
    const auto& normal = *point.reference_normal;
    const Vector2d local_normal = target_R_reference * normal;
    const Vector3d weighted_jacobian = *point.weight * DifferentiateResidual(target_points[i], local_normal);
    const BeamSensitivity target_sensitivity = weighted_jacobian * local_normal.transpose() *
                                               DifferentiateBeam(target.beams[i], target.body_T_sensor->so2()) *
                                               standard_deviation.asDiagonal();
    sensitivity.noalias() += target_sensitivity * target_sensitivity.transpose();
    reference_sensitivity[ref_index].noalias() -=
        weighted_jacobian * normal.transpose() *
        DifferentiateBeam(reference.beams[ref_index], reference.body_T_sensor->so2()) * standard_deviation.asDiagonal();
  }
  for (const auto& beam : reference_sensitivity) {
    sensitivity.noalias() += beam * beam.transpose();
  }
  return SolveMeasurementCovariance(candidate.geometry->normal_matrix, sensitivity);
}

}  // namespace beluga_slam::detail
