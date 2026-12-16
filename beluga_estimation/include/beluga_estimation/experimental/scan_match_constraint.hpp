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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_SCAN_MATCH_CONSTRAINT_HPP
#define BELUGA_ESTIMATION_EXPERIMENTAL_SCAN_MATCH_CONSTRAINT_HPP

#include <memory>
#include <utility>

#include <beluga_estimation/common/probability.hpp>
#include <beluga_estimation/common/result.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>

namespace beluga_estimation::experimental {

/// @brief A relative pose that the caller's acceptance policy has admitted.
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
struct AcceptedScanMeasurement_ {
  SE2<T> reference_T_target;  ///< Transform from target pose frame to reference pose frame.
  Matrix3<T> covariance;      ///< SPD covariance of Z * Exp([dx, dy, dtheta]) in the target pose frame, in m and rad.
};

using AcceptedScanMeasurement = AcceptedScanMeasurement_<DefaultScalar>;

/**
 * @brief Construct a relative-pose factor from an explicitly accepted measurement.
 *
 * Both IDs must identify poses expressed in the frames used by the measurement.
 * The caller owns pairing, timestamps, duplicate prevention and DBN insertion.
 * The caller also owns the uncertainty model and must reject a match when no
 * valid model is available; this adapter never invents fallback covariance.
 * Invalid transforms, coincident IDs, and non-finite or non-SPD covariances
 * return an error.
 */
template <typename T>
Result_<std::shared_ptr<SE2NormalPoseConstraint_<T>>> MakeScanMatchConstraint(
    const AcceptedScanMeasurement_<T>& measurement,
    Identifier id,
    Identifier reference_id,
    Identifier target_id) {
  if (!IsValidSE2(measurement.reference_T_target) || reference_id == target_id || !measurement.covariance.allFinite() ||
      !IsCovarianceMatrix(measurement.covariance)) {
    return Err(Error::kFailure, "Invalid accepted scan measurement, pose IDs or covariance");
  }
  return std::make_shared<SE2NormalPoseConstraint_<T>>(
      std::move(id), std::move(reference_id), std::move(target_id),
      SE2NormalDistribution_<T>(measurement.reference_T_target, measurement.covariance));
}

}  // namespace beluga_estimation::experimental

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_SCAN_MATCH_CONSTRAINT_HPP
