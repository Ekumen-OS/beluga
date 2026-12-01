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

#include <memory>
#include <utility>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/common/probability.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>
#include <beluga_estimation/experimental/planar_scan_matcher.hpp>

namespace beluga_estimation::experimental {

/**
 * @brief Convert a converged match to a relative-pose factor; otherwise return null.
 *
 * Reference/target IDs identify the two scan timestamps' pose variables. The caller
 * owns pairing, duplicate prevention and insertion into the DBN. Both scans must
 * use those variable frames; apply sensor extrinsics before matching if necessary.
 * Configured covariance is NOT estimated by ICP: it describes right-multiplicative
 * noise, z * exp([dx,dy,dtheta]), in the target frame, with meters/radians units.
 * It is provisional integration noise, requiring calibration before deployment.
 *
 * @param result Matcher output, whose convergence is not an accuracy guarantee.
 * @param covariance Caller-supplied symmetric positive-definite 3x3 noise covariance.
 * @param id Unique factor identifier.
 * @param reference_id Conditioning (earlier) pose identifier.
 * @param target_id Dependent (later) pose identifier.
 * @throws std::runtime_error For invalid covariance, identical pose IDs or a malformed converged result.
 */
template <typename T>
std::shared_ptr<SE2NormalPoseConstraint_<T>> MakeScanMatchConstraint(
    const PlanarScanMatchResult_<T>& result,
    const Matrix3<T>& covariance,
    Identifier id,
    Identifier reference_id,
    Identifier target_id) {
  if (result.outcome != PlanarScanMatchOutcome::kConverged) {
    return nullptr;
  }
  BELUGA_ESTIMATION_DEMAND(
      result.reference_T_target && result.reference_T_target->matrix().allFinite() && reference_id != target_id &&
          covariance.allFinite() && IsCovarianceMatrix(covariance),
      "Invalid scan-match measurement, pose IDs or covariance");
  return std::make_shared<SE2NormalPoseConstraint_<T>>(
      std::move(id), std::move(reference_id), std::move(target_id),
      SE2NormalDistribution_<T>(*result.reference_T_target, covariance));
}

}  // namespace beluga_estimation::experimental
