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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_PLANAR_PROJECTION_HPP_
#define BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_PLANAR_PROJECTION_HPP_

#include <beluga_estimation/experimental/types.hpp>

namespace beluga_estimation::experimental {

class PlanarProjector final {
 public:
  explicit PlanarProjector(const VisualOdometryConfig& config) : config_(config) {}
  Vector3d Project(const SE3d& relative_pose) const;
  bool ProjectCovariance(const SE3d&, const Matrix6d&, Matrix3d&) const;

 private:
  const VisualOdometryConfig& config_;
};

}  // namespace beluga_estimation::experimental

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_PLANAR_PROJECTION_HPP_
