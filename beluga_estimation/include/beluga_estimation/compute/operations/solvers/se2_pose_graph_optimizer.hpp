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
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/compute/operation.hpp>
#include <beluga_estimation/core/identifier.hpp>

namespace beluga_estimation {

/// Batch SE(2) pose-graph optimizer. The selected graph must be connected and
/// contain only SE2NormalPoseConstraint and SE2NormalPosePriorConstraint factors.
///
/// At least one prior provides an uncertain absolute reference. The last
/// successful estimate is reused as initialization and is not changed by
/// failed executions. Calls must be serialized with graph and estimate-store
/// mutations.
class SE2PoseGraphOptimizer : public BayesianOperation {
 public:
  struct Configuration {
    std::vector<std::string> pose_variable_names;
    std::string estimate_name = "main";
    int max_iterations = 100;
    std::string covariance_algorithm = "sparse_qr";
    std::size_t max_covariance_poses = 300;

    static Configuration LoadFromParams(std::shared_ptr<MiddlewareInterface> middleware, const std::string& prefix);
  };

  struct Diagnostics {
    std::size_t pose_count = 0;
    std::size_t relative_factor_count = 0;
    std::size_t prior_count = 0;
    std::string graph_identity;
    double initial_cost = 0;
    double final_cost = 0;
    int iterations = 0;
    std::string termination;
    double solve_seconds = 0;
    double covariance_seconds = 0;
    bool covariance_computed = false;
    std::string certificate = "unavailable";
  };

  static Result_<std::unique_ptr<SE2PoseGraphOptimizer>> Make(
      std::shared_ptr<MiddlewareInterface> middleware,
      std::string_view prefix);

  SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, std::string_view prefix);
  SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, Configuration config);

  Result Execute(Context& context, const ComputeBudget& budget) override;

  /// Diagnostics for the last successful execution, if any.
  const std::optional<Diagnostics>& GetDiagnostics() const noexcept { return diagnostics_; }

  /// Description of the latest unsuccessful solve, cleared after a successful solve.
  const std::string& GetLastFailure() const noexcept { return last_failure_; }

 private:
  std::shared_ptr<MiddlewareInterface> middleware_;
  Configuration config_;
  std::unordered_map<Identifier, SE2d> last_poses_;
  std::optional<Diagnostics> diagnostics_;
  std::string last_failure_;
};

}  // namespace beluga_estimation

BELUGA_ESTIMATION_REGISTER_TYPE(beluga_estimation::SE2PoseGraphOptimizer, beluga_estimation::BayesianOperation);
