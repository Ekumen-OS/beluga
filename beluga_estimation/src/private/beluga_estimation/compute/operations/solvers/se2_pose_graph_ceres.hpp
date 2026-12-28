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

#ifndef BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
#define BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)

#include <cstddef>
#include <cstdint>
#include <vector>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/result.hpp>
#include <beluga_estimation/compute/budget.hpp>

namespace beluga_estimation {

class ClockInterface;

namespace pose_graph_detail {

/// Algorithm used by Ceres to extract the joint covariance.
enum class CovarianceAlgorithm : std::uint8_t {
  kSparseQR,
  kDenseSVD,
};

/// Linear solver used inside Ceres nonlinear least squares.
enum class LinearSolverType : std::uint8_t {
  kSparseNormalCholesky,
  kDenseNormalCholesky,
  kDenseQR,
};

/// Solver and covariance parameters for @ref SolveCeres.
struct CeresSolverConfiguration {
  /// Maximum number of Ceres solver iterations.
  int max_iterations = 100;
  /// Linear solver used by Ceres at each Gauss-Newton / Levenberg-Marquardt step.
  LinearSolverType linear_solver = LinearSolverType::kSparseNormalCholesky;
  /// Relative objective change tolerance for Ceres termination.
  double function_tolerance = 1e-12;
  /// Gradient norm tolerance for Ceres termination.
  double gradient_tolerance = 1e-12;
  /// Step norm tolerance for Ceres termination.
  double parameter_tolerance = 1e-12;
  /// Algorithm used to compute the joint covariance.
  CovarianceAlgorithm covariance_algorithm = CovarianceAlgorithm::kSparseQR;
  /// Maximum pose count allowed for the dense joint covariance.
  std::size_t max_covariance_poses = 300;
  /// Minimum reciprocal condition number accepted for the joint covariance.
  double min_covariance_rcond = 1e-14;
};

/// Relative pose measurement from source to target.
struct RelativeFactor {
  /// Index of the conditioning pose in CeresProblem::initial_poses.
  std::size_t source;
  /// Index of the dependent pose in CeresProblem::initial_poses.
  std::size_t target;
  /// Measured transform corresponding to source inverse times target.
  SE2d measurement;
  /// Inverse lower Cholesky factor of the right tangent measurement covariance.
  Matrix3d whitening;
};

/// Absolute pose measurement anchoring a pose in the graph.
struct PriorFactor {
  /// Index of the anchored pose in CeresProblem::initial_poses.
  std::size_t target;
  SE2d measurement;
  /// Inverse lower Cholesky factor of the right tangent measurement covariance.
  Matrix3d whitening;
};

/// Initialized graph with factor endpoints indexed into the pose vector.
struct CeresProblem {
  std::vector<SE2d> initial_poses;
  std::vector<RelativeFactor> relative;
  std::vector<PriorFactor> priors;
};

/// Result of a converged solve with a valid joint covariance.
struct CeresSolution {
  /// Optimized poses in the same order as CeresProblem::initial_poses.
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

/**
 * @brief Solves an initialized, connected SE(2) pose graph.
 *
 * At least one absolute prior is required to anchor the graph. The caller
 * supplies the graph connectivity and whitening matrices.
 *
 * @param input Initial poses and factors whitened using positive definite covariances.
 * @param budget Deadline and stop token. Covariance computation cannot be interrupted internally.
 * @param clock Clock used for deadline checks. Required when the budget has a deadline.
 * @param config Solver tolerances, linear solver, and covariance guard settings.
 * @return Optimized poses and their joint covariance in right tangent coordinates,
 *   or an error if validation, optimization, covariance computation, or a budget check fails.
 */
Result_<CeresSolution> SolveCeres(
    const CeresProblem& input,
    const ComputeBudget& budget,
    ClockInterface* clock,
    const CeresSolverConfiguration& config = {});

}  // namespace pose_graph_detail
}  // namespace beluga_estimation

#endif  // BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_CERES_HPP
