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
#include <memory>
#include <string>

#include <beluga_estimation/compute/programs/recursive_filter.hpp>
#include <beluga_slam/slam_frontend.hpp>

namespace beluga_slam {

struct SlamPipelineConfiguration {
  std::string map_frame;
  std::string estimate_name = "slam_estimate";
  std::size_t solver_pose_capacity = 300;
  std::size_t solver_retries = 1;
};

/// Compose SLAM stages on the serialized filter thread.
/// The solver must select the frontend's pose name, respect the supplied
/// capacity, and publish a new named OnManifoldEstimate when it succeeds.
void AttachSlamPipeline(
    beluga_estimation::RecursiveFilter::Configuration& pipeline,
    std::shared_ptr<SlamFrontend> frontend,
    std::shared_ptr<beluga_estimation::BayesianOperation> solver,
    SlamPipelineConfiguration configuration);

}  // namespace beluga_slam
