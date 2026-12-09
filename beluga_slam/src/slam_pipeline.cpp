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

#include <beluga_slam/slam_pipeline.hpp>

#include <chrono>
#include <functional>
#include <utility>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/core/on_manifold_estimate.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace beluga_slam {

using namespace beluga_estimation;

namespace {

using Clock = std::chrono::steady_clock;
using Decision = SlamFrontend::Decision;
using Role = SlamFrontend::Role;

double MillisecondsSince(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

class Stage final : public BayesianOperation {
 public:
  explicit Stage(
      std::function<Result(Context&, const ComputeBudget&)> execute, std::shared_ptr<BayesianOperation> lifecycle = {})
      : execute_(std::move(execute)), lifecycle_(std::move(lifecycle)) {}

  Result Initialize(const ComputeBudget& budget) override {
    return lifecycle_ ? lifecycle_->Initialize(budget) : Ok();
  }

  Result Execute(Context& context, const ComputeBudget& budget) override { return execute_(context, budget); }

  Result Finalize(const ComputeBudget& budget) override {
    return lifecycle_ ? lifecycle_->Finalize(budget) : Ok();
  }

 private:
  std::function<Result(Context&, const ComputeBudget&)> execute_;
  std::shared_ptr<BayesianOperation> lifecycle_;
};

}  // namespace

class SlamPipeline {
 public:
  SlamPipeline(
      std::shared_ptr<SlamFrontend> frontend,
      SlamPipelineConfiguration config)
      : frontend_(std::move(frontend)), middleware_(frontend_->GetMiddleware()), config_(std::move(config)) {}

  Result ProcessInput(Context& context, const ComputeBudget& budget) {
    auto result = frontend_->Execute(context, budget);
    if (!result && result.error() == Error::kBusy && NeedsSolve(frontend_->GetGraphState())) {
      return Ok();
    }
    return result;
  }

  Result Solve(BayesianOperation& solver, Context& context, const ComputeBudget& budget) {
    const auto graph = frontend_->GetGraphState();
    if (!NeedsSolve(graph)) {
      return Err(Error::kBusy);
    }
    if (attempted_revision_ != graph.revision) {
      attempted_revision_ = graph.revision;
      attempts_ = 0;
    }
    ++attempts_;

    const auto started = Clock::now();
    const auto previous = context.estimates.GetLatest(config_.estimate_name);
    auto result = solver.Execute(context, budget);
    if (result) {
      auto estimate = context.estimates.GetLatest<OnManifoldEstimate>(config_.estimate_name);
      if (estimate && *estimate && *estimate != previous) {
        solved_estimate_ = *estimate;
        solved_revision_ = graph.revision;
      } else {
        result = Err("SLAM solver did not publish a new named pose estimate");
      }
    }
    const auto decision = result ? Decision::kSolved
                                 : (result.error() == Error::kBusy ? Decision::kSolverBusy : Decision::kSolverFailed);
    frontend_->RecordPipelineEvent(Role::kSolver, decision, MillisecondsSince(started), std::nullopt);
    return result;
  }

  Result Publish(Context& context, const ComputeBudget& budget) {
    const auto graph = frontend_->GetGraphState();
    if (!solved_estimate_ || solved_revision_ != graph.revision || published_revision_ == graph.revision) {
      return Err(Error::kBusy);
    }
    const auto now = middleware_->GetClockInterface()->Now();
    const auto age = now - graph.stamp;
    const auto age_s = std::chrono::duration<double>(age).count();
    const auto& frontend_config = frontend_->GetConfiguration();
    if (age < TimePoint::duration::zero() || age > frontend_config.max_scan_age) {
      frontend_->RecordPipelineEvent(Role::kOutput, Decision::kOutputStale, 0.0, age_s);
      return Err(Error::kBusy);
    }
    if (auto remaining = budget.Check(now); !remaining) {
      return remaining;
    }
    const auto started = Clock::now();
    const auto variable = context.dbn.GetVariable<SE2Variable>({frontend_config.pose_name, graph.stamp});
    if (!variable || !*variable) {
      return Err("SLAM solved scan pose is missing from the graph");
    }
    const auto distribution = (*variable)->GetDistribution(*solved_estimate_);
    if (!distribution) {
      return Err("SLAM estimate does not contain the solved scan pose");
    }
    SE2d pose;
    distribution->ComputeMean(pose);
    middleware_->GetTransformInterface()->BroadcastTransform(config_.map_frame, frontend_config.body_frame, graph.stamp, pose);
    published_revision_ = graph.revision;
    frontend_->RecordPipelineEvent(Role::kOutput, Decision::kPublished, MillisecondsSince(started), age_s);
    return Ok();
  }

 private:
  bool NeedsSolve(const SlamFrontend::GraphState& graph) const {
    return graph.poses >= 2 && solved_revision_ != graph.revision &&
           (attempted_revision_ != graph.revision || attempts_ <= config_.solver_retries);
  }

  std::shared_ptr<SlamFrontend> frontend_;
  std::shared_ptr<MiddlewareInterface> middleware_;
  const SlamPipelineConfiguration config_;
  std::shared_ptr<const OnManifoldEstimate> solved_estimate_;
  std::size_t attempted_revision_ = 0;
  std::size_t attempts_ = 0;
  std::size_t solved_revision_ = 0;
  std::size_t published_revision_ = 0;
};

void AttachSlamPipeline(
    RecursiveFilter::Configuration& pipeline,
    std::shared_ptr<SlamFrontend> frontend,
    std::shared_ptr<BayesianOperation> solver,
    SlamPipelineConfiguration configuration) {
  BELUGA_ESTIMATION_DEMAND(frontend && solver && !pipeline.solver_stage &&
                              !configuration.map_frame.empty() && !configuration.estimate_name.empty(),
                          "SLAM requires a frontend, solver, and named output");
  BELUGA_ESTIMATION_DEMAND(frontend->GetConfiguration().keyframe_capacity <= configuration.solver_pose_capacity,
                          "SLAM keyframe capacity exceeds the solver covariance cap");

  auto state = std::make_shared<SlamPipeline>(std::move(frontend), std::move(configuration));
  pipeline.input_stages.push_back(
      std::make_shared<Stage>([state](auto& context, const auto& budget) { return state->ProcessInput(context, budget); }));
  pipeline.solver_stage = std::make_shared<Stage>(
      [state, solver](auto& context, const auto& budget) { return state->Solve(*solver, context, budget); }, solver);
  pipeline.output_stages.push_back(
      std::make_shared<Stage>([state](auto& context, const auto& budget) { return state->Publish(context, budget); }));
}

}  // namespace beluga_slam
