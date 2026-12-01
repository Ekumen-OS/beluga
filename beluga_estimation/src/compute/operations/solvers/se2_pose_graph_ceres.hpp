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

#include <cstddef>
#include <string>
#include <vector>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/result.hpp>
#include <beluga_estimation/compute/budget.hpp>

namespace beluga_estimation {

class ClockInterface;

namespace pose_graph_detail {

struct RelativeFactor {
  std::size_t source;
  std::size_t target;
  SE2d measurement;
  Matrix3d whitening;
};

struct PriorFactor {
  std::size_t target;
  SE2d measurement;
  Matrix3d whitening;
};

struct CeresProblem {
  std::vector<SE2d> initial_poses;
  std::vector<RelativeFactor> relative;
  std::vector<PriorFactor> priors;
};

struct CeresSolution {
  std::vector<SE2d> poses;
  /// Dense joint covariance in right tangent coordinates. The 3-by-3 blocks
  /// follow the order of poses and include cross-covariances.
  MatrixXd covariance;
  double initial_cost;
  double final_cost;
  int iterations;
  std::string termination;
  double solve_seconds;
  double covariance_seconds;
};

/// Solve an initialized, connected graph with whitened factors and return a
/// joint right-tangent covariance. Whitening must come from positive definite
/// factor covariances. A deadline requires a clock; covariance computation is
/// not internally interruptible.
Result_<CeresSolution> SolveCeres(
    const CeresProblem& input,
    int max_iterations,
    const ComputeBudget& budget,
    ClockInterface* clock,
    const std::string& covariance_algorithm = "sparse_qr",
    std::size_t max_covariance_poses = 300);

}  // namespace pose_graph_detail
}  // namespace beluga_estimation
