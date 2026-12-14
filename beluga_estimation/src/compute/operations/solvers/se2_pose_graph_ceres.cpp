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

#include "se2_pose_graph_ceres.hpp"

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

#include "se2_pose_graph_ceres_manifold.hpp"

namespace beluga_estimation::pose_graph_detail {
namespace {

class BudgetCallback final : public ceres::IterationCallback {
 public:
  BudgetCallback(const ComputeBudget& budget, ClockInterface* clock) : budget_(budget), clock_(clock) {}
  Result Check() const { return budget_.Check(clock_ ? clock_->Now() : TimePoint{}); }
  ceres::CallbackReturnType operator()(const ceres::IterationSummary&) override {
    return Check() ? ceres::SOLVER_CONTINUE : ceres::SOLVER_ABORT;
  }

 private:
  const ComputeBudget& budget_;
  ClockInterface* clock_;
};

}  // namespace

Result_<CeresSolution> SolveCeres(
    const CeresProblem& input,
    int max_iterations,
    const ComputeBudget& budget,
    ClockInterface* clock,
    const std::string& covariance_algorithm,
    std::size_t max_covariance_poses) {
  if (input.initial_poses.empty() || input.priors.empty() || max_iterations <= 0) {
    return Err("Ceres pose graph requires initial poses, an absolute prior and positive iterations");
  }
  if (max_covariance_poses == 0 || input.initial_poses.size() > max_covariance_poses ||
      (covariance_algorithm != "sparse_qr" && covariance_algorithm != "dense_svd")) {
    return Err("invalid covariance configuration or pose limit exceeded");
  }
  const auto pose_count = input.initial_poses.size();
  const auto max_matrix_elements = static_cast<std::size_t>(std::numeric_limits<Eigen::Index>::max()) / sizeof(double);
  if (pose_count > max_matrix_elements / 3 || 3 * pose_count > max_matrix_elements / (3 * pose_count)) {
    return Err("joint covariance dimensions exceed the supported allocation size");
  }
  if (budget.GetDeadline() && !clock) {
    return Err("Ceres pose graph requires a clock for a deadline");
  }
  BudgetCallback callback(budget, clock);
  auto check = callback.Check();
  if (!check) {
    return Err(CollectError(check));
  }
  std::vector<std::array<double, 3>> parameters;
  parameters.reserve(input.initial_poses.size());
  for (const auto& pose : input.initial_poses) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    if (!pose.params().allFinite()) {
      return Err("Ceres pose graph initial pose is not finite");
    }
    parameters.push_back(Parameters(pose));
  }
  std::vector<std::vector<std::size_t>> adjacency(parameters.size());
  for (const auto& edge : input.relative) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    if (edge.source >= parameters.size() || edge.target >= parameters.size() || edge.source == edge.target ||
        !edge.measurement.params().allFinite() || !edge.whitening.allFinite()) {
      return Err("Ceres pose graph relative factor is invalid");
    }
    adjacency[edge.source].push_back(edge.target);
    adjacency[edge.target].push_back(edge.source);
  }
  for (const auto& prior : input.priors) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    if (prior.target >= parameters.size() || !prior.measurement.params().allFinite() || !prior.whitening.allFinite()) {
      return Err("Ceres pose graph prior factor is invalid");
    }
  }
  std::vector<bool> visited(parameters.size(), false);
  std::vector<std::size_t> pending{0};
  visited[0] = true;
  while (!pending.empty()) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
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

  ceres::Problem problem;
  auto* manifold = new RightSE2Manifold;
  problem.AddParameterBlock(parameters.front().data(), 3, manifold);
  for (std::size_t i = 1; i < parameters.size(); ++i) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    problem.AddParameterBlock(parameters[i].data(), 3, manifold);
  }
  for (const auto& edge : input.relative) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    auto* cost = new ceres::AutoDiffCostFunction<RelativeResidual, 3, 3, 3>(
        new RelativeResidual{edge.measurement, edge.whitening});
    problem.AddResidualBlock(cost, nullptr, parameters[edge.source].data(), parameters[edge.target].data());
  }
  for (const auto& prior : input.priors) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    auto* cost =
        new ceres::AutoDiffCostFunction<PriorResidual, 3, 3>(new PriorResidual{prior.measurement, prior.whitening});
    problem.AddResidualBlock(cost, nullptr, parameters[prior.target].data());
  }
  ceres::Solver::Options options;
  options.max_num_iterations = max_iterations;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.function_tolerance = 1e-12;
  options.gradient_tolerance = 1e-12;
  options.parameter_tolerance = 1e-12;
  options.callbacks.push_back(&callback);
  ceres::Solver::Summary summary;
  const auto solve_start = std::chrono::steady_clock::now();
  ceres::Solve(options, &problem, &summary);
  const auto solve_end = std::chrono::steady_clock::now();
  check = callback.Check();
  if (!check) {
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

  const auto dimension = static_cast<Eigen::Index>(3 * parameters.size());
  const auto covariance_start = std::chrono::steady_clock::now();
  MatrixXd covariance = MatrixXd::Zero(dimension, dimension);
  std::vector<std::pair<const double*, const double*>> blocks;
  for (std::size_t i = 0; i < parameters.size(); ++i) {
    check = callback.Check();
    if (!check) {
      return Err(CollectError(check));
    }
    for (std::size_t j = i; j < parameters.size(); ++j) {
      blocks.emplace_back(parameters[i].data(), parameters[j].data());
    }
  }
  ceres::Covariance::Options covariance_options;
  covariance_options.algorithm_type = covariance_algorithm == "sparse_qr" ? ceres::SPARSE_QR : ceres::DENSE_SVD;
  ceres::Covariance estimator(covariance_options);
  const bool covariance_computed = estimator.Compute(blocks, &problem);
  check = callback.Check();
  if (!check) {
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
  check = callback.Check();
  if (!check) {
    return Err(CollectError(check));
  }
  if (!covariance.allFinite()) {
    return Err(Error::kBusy, "joint covariance is not finite");
  }
  if (!covariance.isApprox(covariance.transpose())) {
    return Err(Error::kBusy, "joint covariance is not symmetric");
  }
  Eigen::LLT<MatrixXd> covariance_llt(covariance);
  if (covariance_llt.info() != Eigen::Success || covariance_llt.rcond() < 1e-14) {
    return Err(Error::kBusy, "joint covariance is not positive definite or is ill-conditioned");
  }
  const auto covariance_end = std::chrono::steady_clock::now();

  CeresSolution result;
  result.poses.reserve(parameters.size());
  for (const auto& pose : parameters) {
    result.poses.push_back(Pose(pose.data()));
  }
  result.covariance = std::move(covariance);
  result.initial_cost = summary.initial_cost;
  result.final_cost = summary.final_cost;
  result.iterations = static_cast<int>(summary.iterations.size());
  result.termination = summary.BriefReport();
  result.solve_seconds = std::chrono::duration<double>(solve_end - solve_start).count();
  result.covariance_seconds = std::chrono::duration<double>(covariance_end - covariance_start).count();
  check = callback.Check();
  if (!check) {
    return Err(CollectError(check));
  }
  return result;
}

}  // namespace beluga_estimation::pose_graph_detail
