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

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_optimizer.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <tuple>
#include <typeinfo>
#include <unordered_set>
#include <utility>

#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_prior_constraint.hpp>
#include <beluga_estimation/core/on_manifold_estimate.hpp>
#include <beluga_estimation/distributions/generic_tangent_distribution.hpp>
#include <beluga_estimation/distributions/normal_distribution.hpp>
#include <beluga_estimation/manifolds/product_manifold.hpp>
#include <beluga_estimation/middleware/clock_interface.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_ceres.hpp>
#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_math.hpp>

namespace beluga_estimation {
namespace {

bool IdLess(const Identifier& lhs, const Identifier& rhs) {
  return std::tie(lhs.timestamp, lhs.name) < std::tie(rhs.timestamp, rhs.name);
}

struct RelativeFactor {
  Identifier id;
  pose_graph_detail::RelativeFactor factor;
};

struct PriorFactor {
  Identifier id;
  pose_graph_detail::PriorFactor factor;
};

struct Graph {
  std::vector<std::shared_ptr<const Variable>> variables;
  std::vector<RelativeFactor> relative;
  std::vector<PriorFactor> priors;
};

Result CheckBudget(const ComputeBudget& budget, ClockInterface* clock) {
  return budget.Check(clock ? clock->Now() : TimePoint{});
}

std::string GraphIdentity(const Graph& graph) {
  std::ostringstream data;
  data.imbue(std::locale::classic());
  data << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (const auto& variable : graph.variables) {
    data << 'v' << variable->Id().name.size() << ':' << variable->Id() << '\n';
  }
  for (const auto& factor : graph.relative) {
    data << 'r' << factor.id.name.size() << ':' << factor.id << ' ' << factor.factor.source << ' '
         << factor.factor.target << ' ' << factor.factor.measurement.params().transpose() << ' '
         << factor.factor.whitening << '\n';
  }
  for (const auto& factor : graph.priors) {
    data << 'p' << factor.id.name.size() << ':' << factor.id << ' ' << factor.factor.target << ' '
         << factor.factor.measurement.params().transpose() << ' ' << factor.factor.whitening << '\n';
  }
  std::uint64_t hash = 14695981039346656037ULL;
  for (const char character : data.str()) {
    const auto byte = static_cast<unsigned char>(character);
    hash ^= byte;
    hash *= 1099511628211ULL;
  }
  std::ostringstream output;
  output << std::hex << std::setfill('0') << std::setw(16) << hash;
  return output.str();
}

bool IsFinite(const SE2d& pose) {
  return pose.params().allFinite();
}

/**
 * @brief Extracts and validates the selected pose graph for one solve.
 *
 * The caller must prevent DBN writes throughout the read. Variables and factors
 * are read through separate queries rather than a single atomic operation.
 *
 * @param context Context containing the DBN to read.
 * @param config Settings that select the pose variables by name.
 * @param budget Deadline and stop token checked during extraction.
 * @param clock Clock used for deadline checks. Required when the budget has a deadline.
 * @return The selected poses and whitened factors, or an error if validation
 *   or a budget check fails.
 */
Result_<Graph> Snapshot(
    const Context& context,
    const SE2PoseGraphOptimizer::Configuration& config,
    const ComputeBudget& budget,
    ClockInterface* clock) {
  Graph graph;
  std::unordered_set<std::string> names;
  for (const auto& name : config.pose_variable_names) {
    if (name.empty() || !names.insert(name).second) {
      return Err("pose variable names must be nonempty and unique");
    }
    bool found = false;
    for (const auto& variable : context.dbn.GetVariables(name)) {
      auto check = CheckBudget(budget, clock);
      if (!check) {
        return Err(CollectError(check));
      }
      found = true;
      if (!std::dynamic_pointer_cast<const SE2Variable>(variable)) {
        return Err("selected variable is not an SE(2) pose");
      }
      graph.variables.push_back(variable);
    }
    if (!found) {
      return Err("configured pose variable name is absent from the graph");
    }
  }
  if (graph.variables.empty()) {
    return Err("pose graph is empty");
  }
  std::sort(graph.variables.begin(), graph.variables.end(), [](const auto& a, const auto& b) {
    return IdLess(a->Id(), b->Id());
  });
  std::unordered_map<Identifier, std::size_t> indices;
  for (std::size_t i = 0; i < graph.variables.size(); ++i) {
    indices.emplace(graph.variables[i]->Id(), i);
  }
  for (const auto& constraint : context.dbn.GetConstraints()) {
    auto check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    bool incident = false;
    for (const auto& id : constraint->ConditioningVariables()) {
      incident |= indices.count(id) != 0;
    }
    for (const auto& id : constraint->DependentVariables()) {
      incident |= indices.count(id) != 0;
    }
    if (!incident) {
      continue;
    }
    if (const auto relative = std::dynamic_pointer_cast<const SE2NormalPoseConstraint>(constraint)) {
      const auto* const raw_constraint = constraint.get();
      if (typeid(*raw_constraint) != typeid(SE2NormalPoseConstraint)) {
        return Err("unsupported relative factor subtype incident on selected pose graph");
      }
      const auto source = indices.find(relative->ConditioningVariables()[0]);
      const auto target = indices.find(relative->DependentVariables()[0]);
      if (source == indices.end() || target == indices.end() || source->second == target->second) {
        return Err("relative factor must connect two distinct selected poses");
      }
      SE2d measurement;
      relative->CalcMean(SE2d{}, measurement);
      Matrix3d covariance;
      relative->CalcCovariance(covariance);
      auto whitening = pose_graph_detail::Whitening(covariance);
      if (!whitening) {
        return Err(CollectError(whitening));
      }
      if (!IsFinite(measurement)) {
        return Err("relative factor measurement is not finite");
      }
      graph.relative.push_back({constraint->Id(), {source->second, target->second, measurement, *whitening}});
    } else if (const auto prior = std::dynamic_pointer_cast<const SE2NormalPosePriorConstraint>(constraint)) {
      const auto* const raw_constraint = constraint.get();
      if (typeid(*raw_constraint) != typeid(SE2NormalPosePriorConstraint)) {
        return Err("unsupported prior factor subtype incident on selected pose graph");
      }
      const auto target = indices.find(prior->DependentVariables()[0]);
      if (target == indices.end()) {
        return Err("prior factor references an unselected pose");
      }
      SE2d measurement;
      prior->CalcMean(measurement);
      Matrix3d covariance;
      prior->CalcCovariance(covariance);
      auto whitening = pose_graph_detail::Whitening(covariance);
      if (!whitening) {
        return Err(CollectError(whitening));
      }
      if (!IsFinite(measurement)) {
        return Err("prior factor measurement is not finite");
      }
      graph.priors.push_back({constraint->Id(), {target->second, measurement, *whitening}});
    } else {
      return Err("unsupported factor incident on selected pose graph");
    }
  }
  std::sort(
      graph.relative.begin(), graph.relative.end(), [](const auto& a, const auto& b) { return IdLess(a.id, b.id); });
  std::sort(graph.priors.begin(), graph.priors.end(), [](const auto& a, const auto& b) { return IdLess(a.id, b.id); });
  if (graph.priors.empty()) {
    return Err("pose graph requires at least one absolute pose prior");
  }
  std::vector<std::vector<std::size_t>> adjacency(graph.variables.size());
  for (const auto& factor : graph.relative) {
    adjacency[factor.factor.source].push_back(factor.factor.target);
    adjacency[factor.factor.target].push_back(factor.factor.source);
  }
  std::vector<bool> visited(graph.variables.size(), false);
  std::deque<std::size_t> pending{0};
  visited[0] = true;
  while (!pending.empty()) {
    auto check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    const auto current = pending.front();
    pending.pop_front();
    for (const auto next : adjacency[current]) {
      if (!visited[next]) {
        visited[next] = true;
        pending.push_back(next);
      }
    }
  }
  if (std::find(visited.begin(), visited.end(), false) != visited.end()) {
    return Err("pose graph is disconnected");
  }
  return graph;
}

}  // namespace

SE2PoseGraphOptimizer::Configuration SE2PoseGraphOptimizer::Configuration::LoadFromParams(
    std::shared_ptr<MiddlewareInterface> middleware,
    const std::string& prefix) {
  Configuration config;
  config.pose_variable_names = middleware->DeclareParameter<std::vector<std::string>>(prefix + "tracked.variables", {});
  config.estimate_name = middleware->DeclareParameter<std::string>(prefix + "estimate.name", "main");
  const auto iterations = middleware->DeclareParameter<std::int64_t>(prefix + "max_iterations", 100);
  config.max_iterations =
      iterations > 0 && iterations <= std::numeric_limits<int>::max() ? static_cast<int>(iterations) : 0;
  config.covariance_algorithm = middleware->DeclareParameter<std::string>(prefix + "covariance.algorithm", "sparse_qr");
  const auto limit = middleware->DeclareParameter<std::int64_t>(prefix + "covariance.max_poses", 300);
  config.max_covariance_poses = limit > 0 ? static_cast<std::size_t>(limit) : 0;
  return config;
}

Result_<std::unique_ptr<SE2PoseGraphOptimizer>> SE2PoseGraphOptimizer::Make(
    std::shared_ptr<MiddlewareInterface> middleware,
    std::string_view prefix) {
  return std::make_unique<SE2PoseGraphOptimizer>(std::move(middleware), prefix);
}

SE2PoseGraphOptimizer::SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, std::string_view prefix)
    : SE2PoseGraphOptimizer(middleware, Configuration::LoadFromParams(middleware, std::string(prefix))) {}

SE2PoseGraphOptimizer::SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, Configuration config)
    : middleware_(std::move(middleware)), config_(std::move(config)) {}

Result SE2PoseGraphOptimizer::Initialize(const ComputeBudget& /*budget*/) {
  last_poses_.clear();
  diagnostics_.reset();
  last_failure_.clear();
  return Ok();
}

Result SE2PoseGraphOptimizer::Finalize(const ComputeBudget& /*budget*/) {
  last_poses_.clear();
  return Ok();
}

Result SE2PoseGraphOptimizer::Execute(Context& context, const ComputeBudget& budget) {
  if (!middleware_ || config_.estimate_name.empty() || config_.max_iterations <= 0 ||
      config_.max_covariance_poses == 0 ||
      (config_.covariance_algorithm != "sparse_qr" && config_.covariance_algorithm != "dense_svd")) {
    return Err("pose graph optimizer configuration is invalid");
  }
  auto* clock = budget.GetDeadline() ? middleware_->GetClockInterface() : nullptr;
  if (budget.GetDeadline() && !clock) {
    return Err("pose graph optimizer requires a middleware clock for a deadline");
  }
  auto check = CheckBudget(budget, clock);
  if (!check) {
    return Err(CollectError(check));
  }
  auto snapshot = Snapshot(context, config_, budget, clock);
  if (!snapshot) {
    return Err(CollectError(snapshot));
  }
  auto graph = Unwrap(snapshot);
  check = CheckBudget(budget, clock);
  if (!check) {
    return Err(CollectError(check));
  }

  std::vector<std::optional<SE2d>> initial(graph.variables.size());
  for (std::size_t i = 0; i < graph.variables.size(); ++i) {
    const auto previous = last_poses_.find(graph.variables[i]->Id());
    if (previous != last_poses_.end()) {
      initial[i] = previous->second;
    }
  }
  for (const auto& prior : graph.priors) {
    if (!initial[prior.factor.target]) {
      initial[prior.factor.target] = prior.factor.measurement;
    }
  }
  bool changed = true;
  while (changed) {
    check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    changed = false;
    for (const auto& entry : graph.relative) {
      const auto& edge = entry.factor;
      if (initial[edge.source] && !initial[edge.target]) {
        initial[edge.target] = *initial[edge.source] * edge.measurement;
        changed = true;
      } else if (!initial[edge.source] && initial[edge.target]) {
        initial[edge.source] = *initial[edge.target] * edge.measurement.inverse();
        changed = true;
      }
    }
  }
  pose_graph_detail::CeresProblem problem;
  problem.initial_poses.reserve(initial.size());
  for (const auto& pose : initial) {
    check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    if (!pose || !IsFinite(*pose)) {
      return Err("could not initialize pose graph");
    }
    problem.initial_poses.push_back(*pose);
  }
  problem.relative.reserve(graph.relative.size());
  for (const auto& edge : graph.relative) {
    check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    problem.relative.push_back(edge.factor);
  }
  problem.priors.reserve(graph.priors.size());
  for (const auto& prior : graph.priors) {
    check = CheckBudget(budget, clock);
    if (!check) {
      return Err(CollectError(check));
    }
    problem.priors.push_back(prior.factor);
  }
  pose_graph_detail::CeresSolverConfiguration ceres_config;
  ceres_config.max_iterations = config_.max_iterations;
  ceres_config.covariance_algorithm = config_.covariance_algorithm == "dense_svd"
                                          ? pose_graph_detail::CovarianceAlgorithm::kDenseSVD
                                          : pose_graph_detail::CovarianceAlgorithm::kSparseQR;
  ceres_config.max_covariance_poses = config_.max_covariance_poses;
  auto solution = pose_graph_detail::SolveCeres(problem, budget, clock, ceres_config);
  if (!solution) {
    if (solution.error() == Error::kBusy && solution.error().GetDescription() != last_failure_) {
      middleware_->Warn("SE2PoseGraphOptimizer: {}", solution.error().GetDescription());
    }
    last_failure_ = solution.error().GetDescription();
    return Err(CollectError(solution));
  }

  ProductManifoldBuilder_<double> manifold_builder;
  VectorXd origin(static_cast<Eigen::Index>(4 * solution->poses.size()));
  std::unordered_map<Identifier, SE2d> next_poses;
  for (std::size_t i = 0; i < solution->poses.size(); ++i) {
    const auto& pose = solution->poses[i];
    origin.segment<4>(static_cast<Eigen::Index>(4 * i)) = pose.params();
    manifold_builder.Add(graph.variables[i]->Manifold());
    next_poses.emplace(graph.variables[i]->Id(), pose);
  }
  auto manifold_product = manifold_builder.Build();
  auto embedded = std::make_shared<NormalDistribution_<double>>(
      VectorXd::Zero(static_cast<Eigen::Index>(3 * solution->poses.size())), std::move(solution->covariance));
  auto distribution =
      std::make_shared<GenericTangentDistribution_<double>>(manifold_product, std::move(embedded), std::move(origin));
  auto estimate = std::make_shared<OnManifoldEstimate>(graph.variables, std::move(distribution));
  Diagnostics diagnostics;
  diagnostics.pose_count = graph.variables.size();
  diagnostics.relative_factor_count = graph.relative.size();
  diagnostics.prior_count = graph.priors.size();
  diagnostics.graph_identity = GraphIdentity(graph);
  diagnostics.initial_cost = solution->initial_cost;
  diagnostics.final_cost = solution->final_cost;
  diagnostics.iterations = solution->iterations;
  diagnostics.termination = std::move(solution->termination);
  diagnostics.solve_seconds = solution->solve_seconds;
  diagnostics.covariance_seconds = solution->covariance_seconds;
  diagnostics.covariance_computed = true;
  check = CheckBudget(budget, clock);
  if (!check) {
    return Err(CollectError(check));
  }
  context.estimates.Add(
      Identifier{config_.estimate_name, graph.variables.back()->Id().timestamp}, estimate, MatchScope::kSemantic);
  last_poses_ = std::move(next_poses);
  diagnostics_ = std::move(diagnostics);
  last_failure_.clear();
  return Ok();
}

}  // namespace beluga_estimation
