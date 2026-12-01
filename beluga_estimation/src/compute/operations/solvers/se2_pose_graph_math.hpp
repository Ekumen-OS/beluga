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

#include <array>

#include <Eigen/Cholesky>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/result.hpp>

namespace beluga_estimation::pose_graph_detail {

template <typename T>
SE2<T> Pose(const T* values) {
  return SE2<T>(Sophus::SO2<T>::exp(values[2]), Eigen::Matrix<T, 2, 1>(values[0], values[1]));
}

inline std::array<double, 3> Parameters(const SE2d& pose) {
  return {pose.translation().x(), pose.translation().y(), pose.so2().log()};
}

inline Result_<Matrix3d> Whitening(const Matrix3d& covariance) {
  if (!covariance.allFinite() || !covariance.isApprox(covariance.transpose())) {
    return Err("pose graph covariance must be finite and symmetric");
  }
  Eigen::LLT<Matrix3d> llt(covariance);
  if (llt.info() != Eigen::Success) {
    return Err("pose graph covariance must be positive definite");
  }
  Matrix3d whitening = llt.matrixL().solve(Matrix3d::Identity());
  if (!whitening.allFinite()) {
    return Err("pose graph covariance produced nonfinite whitening");
  }
  return whitening;
}

// Residuals use right-tangent coordinates and whitening W where W^T W = Sigma^-1.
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
