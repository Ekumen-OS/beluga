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

#ifndef BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_MANIFOLD_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
#define BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_MANIFOLD_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)

#include <algorithm>
#include <cmath>

#include <ceres/ceres.h>

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_math.hpp>

namespace beluga_estimation::pose_graph_detail {

/**
 * @brief Implements right multiplication for SE(2) updates in Ceres.
 *
 * Both parameter blocks and tangent increments have three components. Parameter
 * blocks store `[x, y, yaw]`. The increment is a local twist applied as
 * @f$ X \operatorname{Exp}(\delta) @f$. Jacobians use Ceres' row major layout.
 */
class RightSE2Manifold final : public ceres::Manifold {
 public:
  [[nodiscard]] int AmbientSize() const override { return 3; }
  [[nodiscard]] int TangentSize() const override { return 3; }
  bool Plus(const double* x, const double* delta, double* output) const override {
    const auto pose = Pose(x) * SE2d::exp(Eigen::Map<const Vector3d>(delta));
    const auto params = Parameters(pose);
    std::copy(params.begin(), params.end(), output);
    return true;
  }
  bool PlusJacobian(const double* x, double* output) const override {
    const double c = std::cos(x[2]);
    const double s = std::sin(x[2]);
    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> jacobian(output);
    jacobian << c, -s, 0, s, c, 0, 0, 0, 1;
    return true;
  }
  bool Minus(const double* y, const double* x, double* output) const override {
    Eigen::Map<Vector3d> result(output);
    result = (Pose(x).inverse() * Pose(y)).log();
    return true;
  }
  bool MinusJacobian(const double* x, double* output) const override {
    const double c = std::cos(x[2]);
    const double s = std::sin(x[2]);
    Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> jacobian(output);
    jacobian << c, s, 0, -s, c, 0, 0, 0, 1;
    return true;
  }
};

}  // namespace beluga_estimation::pose_graph_detail

#endif  // BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_MANIFOLD_HPP
