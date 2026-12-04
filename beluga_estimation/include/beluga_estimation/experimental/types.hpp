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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_TYPES_HPP_
#define BELUGA_ESTIMATION_EXPERIMENTAL_TYPES_HPP_

#include <cstddef>
#include <limits>
#include <string>

#include <opencv2/core.hpp>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/result.hpp>
#include <beluga_estimation/common/types.hpp>

namespace beluga_estimation::experimental {

enum class TrackingStatus {
  kInitializing,
  kTracking,
  kInsufficientFeatures,
  kInsufficientInliers,
  kDegenerate,
  kInvalidInput,
};

struct StereoCalibration {
  cv::Size image_size;
  cv::Mat left_camera_matrix;
  cv::Mat left_distortion;
  cv::Mat right_camera_matrix;
  cv::Mat right_distortion;
  cv::Mat rotation_right_left;
  cv::Mat translation_right_left;

  static Result_<StereoCalibration> LoadFromFile(const std::string& path);
};

struct VisualOdometryConfig {
  StereoCalibration calibration;
  int orb_features{1200};
  float orb_scale_factor{1.2F};
  int orb_levels{8};
  int orb_fast_threshold{20};
  double descriptor_ratio{0.75};
  double max_vertical_error_pixels{2.0};
  double min_disparity_pixels{1.0};
  double min_depth_meters{0.2};
  double max_depth_meters{50.0};
  double pnp_reprojection_error_pixels{3.0};
  int pnp_iterations{100};
  double pnp_confidence{0.999};
  int min_inliers{12};
  double pixel_noise_sigma{1.0};
  double minimum_tracking_ratio{0.0};
  SE3d T_base_camera{SE3d()};
  std::string base_frame{"base_link"};
};

struct RelativePlanarMotion {
  TimePoint start_time{};
  TimePoint end_time{};
  std::string base_frame;
  Vector3d delta{Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
  Matrix3d covariance{Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN())};
  std::size_t inlier_count{0};
  TrackingStatus status{TrackingStatus::kInvalidInput};
  std::string failure_reason;
};

Result ValidateConfiguration(const VisualOdometryConfig& config);

}  // namespace beluga_estimation::experimental

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_TYPES_HPP_
