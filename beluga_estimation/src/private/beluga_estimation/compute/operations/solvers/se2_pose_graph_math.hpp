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

#ifndef BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_MATH_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
#define BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_MATH_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)

#include <array>

#include <Eigen/Cholesky>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/result.hpp>

namespace beluga_estimation::pose_graph_detail {

/**
 * @brief Converts a Ceres parameter block to an SE(2) pose.
 * @tparam T Scalar type, including Ceres automatic differentiation scalars.
 * @param values Parameter block containing `[x, y, yaw]`.
 * @return The SE(2) pose represented by the block.
 */
template <typename T>
SE2<T> Pose(const T* values) {
  return SE2<T>(Sophus::SO2<T>::exp(values[2]), Eigen::Matrix<T, 2, 1>(values[0], values[1]));
}

/**
 * @brief Converts an SE(2) pose to a Ceres parameter block.
 * @param pose Pose to convert.
 * @return The parameter block in `[x, y, yaw]` order.
 */
inline std::array<double, 3> Parameters(const SE2d& pose) {
  return {pose.translation().x(), pose.translation().y(), pose.so2().log()};
}

/**
 * @brief Computes the matrix that whitens a right tangent residual.
 *
 * For covariance @f$ \Sigma = LL^T @f$, the returned matrix is @f$ L^{-1} @f$.
 *
 * @param covariance Right tangent covariance of the factor.
 * @return A finite whitening matrix, or an error if the covariance is invalid
 *   or the whitening matrix is nonfinite.
 */
inline Result_<Matrix3d> Whitening(const Matrix3d& covariance) {
  if (!covariance.allFinite() || !covariance.isApprox(covariance.transpose())) {
    return Err("pose graph covariance must be finite and symmetric");
  }
  const Eigen::LLT<Matrix3d> llt(covariance);
  if (llt.info() != Eigen::Success) {
    return Err("pose graph covariance must be positive definite");
  }
  Matrix3d whitening = llt.matrixL().solve(Matrix3d::Identity());
  if (!whitening.allFinite()) {
    return Err("pose graph covariance produced nonfinite whitening");
  }
  return whitening;
}

/**
 * @brief Evaluates a relative pose residual in right tangent coordinates.
 *
 * For source @f$ X_i @f$, target @f$ X_j @f$, measurement @f$ Z_{ij} @f$ and
 * whitening matrix @f$ W @f$, the residual is
 * @f$ W \log((X_i Z_{ij})^{-1} X_j) @f$.
 */
struct RelativeResidual {
  SE2d measurement;
  Matrix3d whitening;
  template <typename T>
  bool operator()(const T* source, const T* target, T* residual) const {
    Eigen::Map<Eigen::Matrix<T, 3, 1>> result(residual);
    result = whitening.cast<T>() * ((Pose(source) * measurement.cast<T>()).inverse() * Pose(target)).log();
    return true;
  }
};

/**
 * @brief Evaluates an absolute pose prior in right tangent coordinates.
 *
 * For prior mean @f$ P @f$, pose @f$ X @f$ and whitening matrix @f$ W @f$,
 * the residual is @f$ W \log(P^{-1} X) @f$.
 */
struct PriorResidual {
  SE2d measurement;
  Matrix3d whitening;
  template <typename T>
  bool operator()(const T* target, T* residual) const {
    Eigen::Map<Eigen::Matrix<T, 3, 1>> result(residual);
    result = whitening.cast<T>() * (measurement.cast<T>().inverse() * Pose(target)).log();
    return true;
  }
};

}  // namespace beluga_estimation::pose_graph_detail

#endif  // BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_MATH_HPP
