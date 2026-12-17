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

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_ceres.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <Eigen/Cholesky>

#include <beluga_estimation/middleware/clock_interface.hpp>

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_ceres_manifold.hpp>

namespace beluga_estimation::pose_graph_detail {
namespace {

class BudgetCallback final : public ceres::IterationCallback {
 public:
  BudgetCallback(const ComputeBudget& budget, ClockInterface* clock) : budget_(budget), clock_(clock) {}
  [[nodiscard]] Result Check() const { return budget_.Check(clock_ ? clock_->Now() : TimePoint{}); }
  ceres::CallbackReturnType operator()(const ceres::IterationSummary&) override {
    return Check() ? ceres::SOLVER_CONTINUE : ceres::SOLVER_ABORT;
  }

 private:
  const ComputeBudget& budget_;
  ClockInterface* clock_;
};

ceres::LinearSolverType ToCeresLinearSolver(LinearSolverType solver) {
  switch (solver) {
    case LinearSolverType::kSparseNormalCholesky:
      return ceres::SPARSE_NORMAL_CHOLESKY;
    case LinearSolverType::kDenseNormalCholesky:
      return ceres::DENSE_NORMAL_CHOLESKY;
    case LinearSolverType::kDenseQR:
      return ceres::DENSE_QR;
  }
  return ceres::SPARSE_NORMAL_CHOLESKY;
}

ceres::CovarianceAlgorithmType ToCeresCovarianceAlgorithm(CovarianceAlgorithm algorithm) {
  switch (algorithm) {
    case CovarianceAlgorithm::kSparseQR:
      return ceres::SPARSE_QR;
    case CovarianceAlgorithm::kDenseSVD:
      return ceres::DENSE_SVD;
  }
  return ceres::SPARSE_QR;
}

Result ValidateConfiguration(const CeresSolverConfiguration& config, std::size_t pose_count) {
  if (config.max_iterations <= 0 || config.max_covariance_poses == 0 || pose_count > config.max_covariance_poses ||
      !std::isfinite(config.function_tolerance) || config.function_tolerance <= 0.0 ||
      !std::isfinite(config.gradient_tolerance) || config.gradient_tolerance <= 0.0 ||
      !std::isfinite(config.parameter_tolerance) || config.parameter_tolerance <= 0.0 ||
      !std::isfinite(config.min_covariance_rcond) || config.min_covariance_rcond <= 0.0) {
    return Err("invalid solver or covariance configuration or pose limit exceeded");
  }
  const auto max_matrix_elements = static_cast<std::size_t>(std::numeric_limits<Eigen::Index>::max()) / sizeof(double);
  if (pose_count > max_matrix_elements / 3 || 3 * pose_count > max_matrix_elements / (3 * pose_count)) {
    return Err("joint covariance dimensions exceed the supported allocation size");
  }
  return Ok();
}

Result CheckConnectivity(std::size_t pose_count, const std::vector<RelativeFactor>& relative) {
  std::vector<std::vector<std::size_t>> adjacency(pose_count);
  for (const auto& edge : relative) {
    adjacency[edge.source].push_back(edge.target);
    adjacency[edge.target].push_back(edge.source);
  }
  std::vector<bool> visited(pose_count, false);
  std::vector<std::size_t> pending{0};
  visited[0] = true;
  while (!pending.empty()) {
    const auto current = pending.back();
    pending.pop_back();
    for (const auto next : adjacency[current]) {
      if (!visited[next]) {
        visited[next] = true;
        pending.push_back(next);
      }
    }
  }
  if (std::find(visited.begin(), visited.end(), false) != visited.end()) {
    return Err("Ceres pose graph is disconnected");
  }
  return Ok();
}

Result_<std::vector<std::array<double, 3>>> ValidateAndPackProblem(const CeresProblem& input) {
  if (input.initial_poses.empty() || input.priors.empty()) {
    return Err("Ceres pose graph requires initial poses and an absolute prior");
  }
  std::vector<std::array<double, 3>> parameters;
  parameters.reserve(input.initial_poses.size());
  for (const auto& pose : input.initial_poses) {
    if (!pose.params().allFinite()) {
      return Err("Ceres pose graph initial pose is not finite");
    }
    parameters.push_back(Parameters(pose));
  }
  for (const auto& edge : input.relative) {
    if (edge.source >= parameters.size() || edge.target >= parameters.size() || edge.source == edge.target ||
        !edge.measurement.params().allFinite() || !edge.whitening.allFinite()) {
      return Err("Ceres pose graph relative factor is invalid");
    }
  }
  for (const auto& prior : input.priors) {
    if (prior.target >= parameters.size() || !prior.measurement.params().allFinite() || !prior.whitening.allFinite()) {
      return Err("Ceres pose graph prior factor is invalid");
    }
  }
  if (auto connected = CheckConnectivity(parameters.size(), input.relative); !connected) {
    return Err(CollectError(connected));
  }
  return parameters;
}

void BuildCeresProblem(
    const CeresProblem& input,
    std::vector<std::array<double, 3>>& parameters,
    ceres::Problem& problem) {
  auto* manifold = new RightSE2Manifold;
  for (auto& pose : parameters) {
    problem.AddParameterBlock(pose.data(), 3, manifold);
  }
  for (const auto& edge : input.relative) {
    auto* cost = new ceres::AutoDiffCostFunction<RelativeResidual, 3, 3, 3>(
        new RelativeResidual{edge.measurement, edge.whitening});
    problem.AddResidualBlock(cost, nullptr, parameters[edge.source].data(), parameters[edge.target].data());
  }
  for (const auto& prior : input.priors) {
    auto* cost =
        new ceres::AutoDiffCostFunction<PriorResidual, 3, 3>(new PriorResidual{prior.measurement, prior.whitening});
    problem.AddResidualBlock(cost, nullptr, parameters[prior.target].data());
  }
}

Result_<ceres::Solver::Summary> RunCeresSolve(
    ceres::Problem& problem,
    const CeresSolverConfiguration& config,
    BudgetCallback& callback,
    const std::vector<std::array<double, 3>>& parameters,
    double& solve_seconds) {
  ceres::Solver::Options options;
  options.max_num_iterations = config.max_iterations;
  options.linear_solver_type = ToCeresLinearSolver(config.linear_solver);
  options.function_tolerance = config.function_tolerance;
  options.gradient_tolerance = config.gradient_tolerance;
  options.parameter_tolerance = config.parameter_tolerance;
  options.callbacks.push_back(&callback);
  ceres::Solver::Summary summary;
  const auto solve_start = std::chrono::steady_clock::now();
  ceres::Solve(options, &problem, &summary);
  const auto solve_end = std::chrono::steady_clock::now();
  solve_seconds = std::chrono::duration<double>(solve_end - solve_start).count();
  if (auto check = callback.Check(); !check) {
    return Err(CollectError(check));
  }
  if (summary.termination_type != ceres::CONVERGENCE || !summary.IsSolutionUsable() ||
      !std::isfinite(summary.initial_cost) || !std::isfinite(summary.final_cost)) {
    return Err(Error::kBusy, "Ceres pose graph optimization failed or did not converge: " + summary.BriefReport());
  }
  for (const auto& pose : parameters) {
    if (!std::isfinite(pose[0]) || !std::isfinite(pose[1]) || !std::isfinite(pose[2])) {
      return Err(Error::kBusy, "Ceres returned a nonfinite pose");
    }
  }
  return summary;
}

Result_<MatrixXd> ComputeJointCovariance(
    ceres::Problem& problem,
    const std::vector<std::array<double, 3>>& parameters,
    const CeresSolverConfiguration& config,
    const BudgetCallback& callback,
    double& covariance_seconds) {
  const auto dimension = static_cast<Eigen::Index>(3 * parameters.size());
  const auto covariance_start = std::chrono::steady_clock::now();
  MatrixXd covariance = MatrixXd::Zero(dimension, dimension);
  std::vector<std::pair<const double*, const double*>> blocks;
  blocks.reserve((parameters.size() * (parameters.size() + 1)) / 2);
  for (std::size_t i = 0; i < parameters.size(); ++i) {
    for (std::size_t j = i; j < parameters.size(); ++j) {
      blocks.emplace_back(parameters[i].data(), parameters[j].data());
    }
  }
  ceres::Covariance::Options covariance_options;
  covariance_options.algorithm_type = ToCeresCovarianceAlgorithm(config.covariance_algorithm);
  ceres::Covariance estimator(covariance_options);
  const bool covariance_computed = estimator.Compute(blocks, &problem);
  if (auto check = callback.Check(); !check) {
    return Err(CollectError(check));
  }
  if (!covariance_computed) {
    return Err(Error::kBusy, "Ceres failed to compute the joint covariance");
  }
  for (std::size_t i = 0; i < parameters.size(); ++i) {
    for (std::size_t j = i; j < parameters.size(); ++j) {
      Eigen::Matrix<double, 3, 3, Eigen::RowMajor> block;
      if (!estimator.GetCovarianceBlockInTangentSpace(parameters[i].data(), parameters[j].data(), block.data())) {
        return Err(Error::kBusy, "Ceres failed to retrieve a joint covariance block");
      }
      covariance.block<3, 3>(static_cast<Eigen::Index>(3 * i), static_cast<Eigen::Index>(3 * j)) = block;
      covariance.block<3, 3>(static_cast<Eigen::Index>(3 * j), static_cast<Eigen::Index>(3 * i)) = block.transpose();
    }
  }
  if (!covariance.allFinite()) {
    return Err(Error::kBusy, "joint covariance is not finite");
  }
  if (!covariance.isApprox(covariance.transpose())) {
    return Err(Error::kBusy, "joint covariance is not symmetric");
  }
  const Eigen::LLT<MatrixXd> covariance_llt(covariance);
  if (covariance_llt.info() != Eigen::Success || covariance_llt.rcond() < config.min_covariance_rcond) {
    return Err(Error::kBusy, "joint covariance is not positive definite or is ill-conditioned");
  }
  const auto covariance_end = std::chrono::steady_clock::now();
  covariance_seconds = std::chrono::duration<double>(covariance_end - covariance_start).count();
  return covariance;
}

}  // namespace

Result_<CeresSolution> SolveCeres(
    const CeresProblem& input,
    const ComputeBudget& budget,
    ClockInterface* clock,
    const CeresSolverConfiguration& config) {
  if (budget.GetDeadline() && !clock) {
    return Err("Ceres pose graph requires a clock for a deadline");
  }
  if (auto status = ValidateConfiguration(config, input.initial_poses.size()); !status) {
    return Err(CollectError(status));
  }
  BudgetCallback callback(budget, clock);
  if (auto check = callback.Check(); !check) {
    return Err(CollectError(check));
  }
  auto packed = ValidateAndPackProblem(input);
  if (!packed) {
    return Err(CollectError(packed));
  }
  auto parameters = Unwrap(packed);

  ceres::Problem problem;
  BuildCeresProblem(input, parameters, problem);
  if (auto check = callback.Check(); !check) {
    return Err(CollectError(check));
  }

  double solve_seconds = 0.0;
  auto summary = RunCeresSolve(problem, config, callback, parameters, solve_seconds);
  if (!summary) {
    return Err(CollectError(summary));
  }

  double covariance_seconds = 0.0;
  auto covariance = ComputeJointCovariance(problem, parameters, config, callback, covariance_seconds);
  if (!covariance) {
    return Err(CollectError(covariance));
  }

  CeresSolution result;
  result.poses.reserve(parameters.size());
  for (const auto& pose : parameters) {
    result.poses.push_back(Pose(pose.data()));
  }
  result.covariance = Unwrap(covariance);
  result.initial_cost = summary->initial_cost;
  result.final_cost = summary->final_cost;
  result.iterations = static_cast<int>(summary->iterations.size());
  result.termination = summary->BriefReport();
  result.solve_seconds = solve_seconds;
  result.covariance_seconds = covariance_seconds;
  if (auto check = callback.Check(); !check) {
    return Err(CollectError(check));
  }
  return result;
}

}  // namespace beluga_estimation::pose_graph_detail
