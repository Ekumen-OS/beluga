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

/**
 * @brief Configuration for the stereo ORB visual-odometry pipeline.
 *
 * The algorithm defaults are preserved from the RnD reference configuration
 * at `projects/vo_orb_stereo/config/vo_orb_stereo.yaml`. They are tuned
 * implementation defaults, not values derived from a separate bibliography.
 * The caller must provide the stereo calibration and the camera-to-base
 * extrinsic transform for the target robot.
 */
struct VisualOdometryConfig {
  /// Stereo image size, camera matrices, distortion, and right-camera pose.
  StereoCalibration calibration;

  /// Maximum number of ORB keypoints extracted from each image.
  int orb_features{1200};

  /// Pyramid scale between consecutive ORB levels.
  float orb_scale_factor{1.2F};

  /// Number of levels in the ORB image pyramid.
  int orb_levels{8};

  /// FAST detector response threshold used by ORB.
  int orb_fast_threshold{20};

  /// Descriptor matching ratio threshold used to reject ambiguous matches.
  double descriptor_ratio{0.75};

  /// Maximum absolute left-right keypoint vertical error, in pixels.
  double max_vertical_error_pixels{2.0};

  /// Minimum accepted left-right stereo disparity, in pixels.
  double min_disparity_pixels{1.0};

  /// Minimum accepted triangulated landmark depth, in meters.
  double min_depth_meters{0.2};

  /// Maximum accepted triangulated landmark depth, in meters.
  double max_depth_meters{50.0};

  /// PnP/RANSAC reprojection-error threshold, in pixels.
  double pnp_reprojection_error_pixels{3.0};

  /// Maximum number of PnP/RANSAC iterations.
  int pnp_iterations{100};

  /// Required confidence for the PnP/RANSAC estimate.
  double pnp_confidence{0.999};

  /// Minimum number of PnP inliers required to accept a motion estimate.
  int min_inliers{12};

  /// Assumed image-coordinate standard deviation used for covariance estimation, in pixels.
  double pixel_noise_sigma{1.0};

  /// Minimum tracking fraction retained from the RnD evaluation configuration.
  /// The Beluga VO core validates this range but does not enforce the threshold.
  double minimum_tracking_ratio{0.0};

  /// Extrinsic transform used to express camera motion in the configured base frame.
  SE3d T_base_camera{SE3d()};

  /// Frame label attached to the projected output; `base_link` is the Beluga default.
  /// The RnD runner used `camera_left` as its sensor-frame label instead.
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
