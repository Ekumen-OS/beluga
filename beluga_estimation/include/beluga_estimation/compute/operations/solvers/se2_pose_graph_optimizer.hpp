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

#ifndef BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_OPTIMIZER_HPP
#define BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_OPTIMIZER_HPP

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

/**
 * @brief Optimizes a batch SE(2) pose graph from the DBN.
 *
 * The selected graph must be connected and contain only @ref SE2NormalPoseConstraint_
 * and @ref SE2NormalPosePriorConstraint_ factors. At least one prior provides an
 * uncertain absolute reference. Successful poses provide initial guesses for
 * subsequent solves. The configured pose namespaces are owned by one graph
 * frontend and must not receive factors belonging to another estimation pipeline.
 * The caller must serialize execution with DBN and estimate-store mutations.
 */
class SE2PoseGraphOptimizer : public BayesianOperation {
 public:
  /// Parameters controlling graph selection, optimization, and publication.
  struct Configuration {
    /// DBN variable names to track. Each name must be nonempty, unique, and present in the DBN.
    std::vector<std::string> pose_variable_names;
    /// Name under which the joint estimate is published, replacing previous estimates of that name.
    std::string estimate_name = "main";
    /// Maximum number of iterations allowed by the Ceres solver.
    int max_iterations = 100;
    /// Algorithm used to compute the joint covariance. Supported values are `sparse_qr` and `dense_svd`.
    std::string covariance_algorithm = "sparse_qr";
    /// Maximum number of poses allowed for dense joint covariance allocation. Larger graphs fail execution.
    std::size_t max_covariance_poses = 300;

    /**
     * @brief Declares and loads the solver parameters.
     *
     * The keys are `tracked.variables`, `estimate.name`, `max_iterations`,
     * `covariance.algorithm`, and `covariance.max_poses`. The prefix is concatenated
     * directly with each key. Include a trailing separator if required by the parameter hierarchy.
     *
     * @param middleware Parameter provider used to declare and retrieve values.
     * @param prefix Namespace prefix for this operation's parameters.
     * @return Configuration populated with the declared parameters and defaults.
     */
    static Configuration LoadFromParams(std::shared_ptr<MiddlewareInterface> middleware, const std::string& prefix);
  };

  /// Statistics recorded after a successful solve and publication.
  struct Diagnostics {
    /// Number of selected pose variables.
    std::size_t pose_count = 0;
    /// Number of relative pose factors, including any loop closures.
    std::size_t relative_factor_count = 0;
    /// Number of absolute pose priors.
    std::size_t prior_count = 0;
    /// Fingerprint of the selected variable IDs and factor IDs, endpoints, measurements, and whitening matrices.
    std::string graph_identity;
    /// Ceres objective before optimization, using residuals whitened by the factor covariances.
    double initial_cost = 0;
    /// Ceres objective after optimization, using the same weighting as the initial cost.
    double final_cost = 0;
    /// Number of iteration summaries recorded by Ceres, including the initial state.
    int iterations = 0;
    /// Brief Ceres solve report, including the termination status.
    std::string termination;
    /// Wall time spent inside the Ceres solve, in seconds.
    double solve_seconds = 0;
    /// Wall time for covariance allocation, computation, extraction, and validation, in seconds.
    double covariance_seconds = 0;
    /// Whether the solve produced a valid joint covariance. True for published Ceres results.
    bool covariance_computed = false;
    /// Global optimality certification status. The Ceres backend reports `unavailable`.
    std::string certificate = "unavailable";
  };

  /**
   * @brief Creates the optimizer from middleware parameters.
   * @param middleware Parameter provider and logging sink.
   * @param prefix Prefix passed to @ref Configuration::LoadFromParams.
   * @return A result containing the optimizer instance.
   */
  static Result_<std::unique_ptr<SE2PoseGraphOptimizer>> Make(
      std::shared_ptr<MiddlewareInterface> middleware,
      std::string_view prefix);

  /**
   * @brief Constructs the optimizer from middleware parameters.
   * @param middleware Parameter provider and logging sink.
   * @param prefix Prefix passed to @ref Configuration::LoadFromParams.
   */
  SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, std::string_view prefix);

  /**
   * @brief Constructs the optimizer with an explicit configuration.
   * @param middleware Middleware for diagnostics and deadline checks.
   * @param config Settings for graph selection, optimization, and publication.
   */
  SE2PoseGraphOptimizer(std::shared_ptr<MiddlewareInterface> middleware, Configuration config);

  /**
   * @brief Starts a new lifecycle, clearing warm-start poses and previous diagnostics.
   * @param budget Unused.
   * @return Success.
   */
  Result Initialize(const ComputeBudget& budget) override;

  /**
   * @brief Solves the selected pose graph and publishes a joint estimate.
   *
   * Publishes the optimized poses and their dense joint covariance in right tangent
   * coordinates. A failed execution preserves the previous estimate and successful
   * initialization state.
   *
   * @param context Provides the DBN input and estimate store output.
   * @param budget Deadline and stop token checked cooperatively. A deadline requires a middleware clock.
   * @return Success after publication, `Error::kBusy` for a retryable solver or covariance
   *   failure, `Error::kFailure` for invalid configuration or unsupported input, or
   *   `Error::kTimeout` or `Error::kInterrupted` if the budget is exhausted.
   */
  Result Execute(Context& context, const ComputeBudget& budget) override;

  /**
   * @brief Clears warm-start poses while retaining diagnostics for inspection.
   * @param budget Unused.
   * @return Success.
   */
  Result Finalize(const ComputeBudget& budget) override;

  /**
   * @brief Retrieves diagnostics for the last successful publication.
   * @return Diagnostics, or an empty optional before the first successful publication in the current lifecycle.
   */
  const std::optional<Diagnostics>& GetDiagnostics() const noexcept { return diagnostics_; }

  /**
   * @brief Retrieves the most recent error message from the Ceres backend.
   *
   * Failures outside the backend leave this value unchanged. Initialization and successful publication clear it.
   *
   * @return The recorded backend error message, or an empty string if none is recorded.
   */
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

#endif  // BELUGA_ESTIMATION_COMPUTE_OPERATIONS_SOLVERS_SE2_POSE_GRAPH_OPTIMIZER_HPP
