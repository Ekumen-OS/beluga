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

#include <cmath>
#include <exception>
#include <utility>

#include <opencv2/core.hpp>

#include <beluga_estimation/experimental/stereo_visual_odometry.hpp>

#include "motion_estimator.hpp"
#include "planar_projection.hpp"
#include "stereo_frontend.hpp"

namespace beluga_estimation::experimental {

Result ValidateConfiguration(const VisualOdometryConfig& config) {
  const auto& calibration = config.calibration;
  if (config.base_frame.empty()) {
    return Err(Error::kFailure, "base_frame must not be empty");
  }
  if (config.orb_features <= 0 || config.orb_scale_factor <= 1.0F || config.orb_levels <= 0 ||
      config.orb_fast_threshold < 0) {
    return Err(Error::kFailure, "invalid ORB configuration");
  }
  if (!std::isfinite(config.descriptor_ratio) || config.descriptor_ratio <= 0.0) {
    return Err(Error::kFailure, "descriptor_ratio must be finite and positive");
  }
  if (!std::isfinite(config.max_vertical_error_pixels) || config.max_vertical_error_pixels < 0.0 ||
      !std::isfinite(config.min_disparity_pixels) || config.min_disparity_pixels < 0.0 ||
      !std::isfinite(config.min_depth_meters) || config.min_depth_meters <= 0.0 ||
      !std::isfinite(config.max_depth_meters) || config.max_depth_meters <= config.min_depth_meters) {
    return Err(Error::kFailure, "invalid stereo geometry configuration");
  }
  if (config.min_inliers < 4 || config.pnp_iterations <= 0 || !std::isfinite(config.pnp_reprojection_error_pixels) ||
      config.pnp_reprojection_error_pixels <= 0.0 || !std::isfinite(config.pnp_confidence) ||
      config.pnp_confidence <= 0.0 || config.pnp_confidence >= 1.0 || !std::isfinite(config.pixel_noise_sigma) ||
      config.pixel_noise_sigma <= 0.0 || !std::isfinite(config.minimum_tracking_ratio) ||
      config.minimum_tracking_ratio < 0.0 || config.minimum_tracking_ratio > 1.0) {
    return Err(Error::kFailure, "invalid motion-estimator configuration");
  }
  if (calibration.image_size.width <= 0 || calibration.image_size.height <= 0 ||
      calibration.left_camera_matrix.rows != 3 || calibration.left_camera_matrix.cols != 3 ||
      calibration.right_camera_matrix.rows != 3 || calibration.right_camera_matrix.cols != 3 ||
      calibration.rotation_right_left.rows != 3 || calibration.rotation_right_left.cols != 3 ||
      calibration.translation_right_left.total() != 3 || calibration.left_camera_matrix.empty() ||
      calibration.right_camera_matrix.empty() || calibration.rotation_right_left.empty() ||
      calibration.translation_right_left.empty() || cv::norm(calibration.translation_right_left) <= 0.0) {
    return Err(Error::kFailure, "invalid stereo calibration");
  }
  if (!cv::checkRange(calibration.left_camera_matrix) || !cv::checkRange(calibration.right_camera_matrix) ||
      !cv::checkRange(calibration.rotation_right_left) || !cv::checkRange(calibration.translation_right_left) ||
      (!calibration.left_distortion.empty() && !cv::checkRange(calibration.left_distortion)) ||
      (!calibration.right_distortion.empty() && !cv::checkRange(calibration.right_distortion))) {
    return Err(Error::kFailure, "stereo calibration contains non-finite values");
  }
  if (!config.T_base_camera.translation().allFinite() || !config.T_base_camera.so3().matrix().allFinite()) {
    return Err(Error::kFailure, "t_base_camera contains non-finite values");
  }
  return Ok();
}

struct StereoVisualOdometry::Impl {
  explicit Impl(const VisualOdometryConfig& config_value)
      : config(config_value),
        frontend(config),
        motion_estimator(config, frontend.ProjectionLeft()),
        planar_projector(config) {}

  VisualOdometryConfig config;
  StereoFrontend frontend;
  MotionEstimator motion_estimator;
  PlanarProjector planar_projector;
  std::unique_ptr<StereoFrame> previous_frame;
};

StereoVisualOdometry::StereoVisualOdometry(const VisualOdometryConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

Result_<std::unique_ptr<StereoVisualOdometry>> StereoVisualOdometry::Make(const VisualOdometryConfig& config) {
  Result validation = ValidateConfiguration(config);
  if (!validation) {
    return Err(CollectError(validation));
  }
  try {
    return std::unique_ptr<StereoVisualOdometry>(new StereoVisualOdometry(config));
  } catch (const std::exception& exception) {
    return Err(Error::kFailure, exception.what());
  }
}

StereoVisualOdometry::~StereoVisualOdometry() = default;

StereoVisualOdometry::StereoVisualOdometry(StereoVisualOdometry&&) noexcept = default;

StereoVisualOdometry& StereoVisualOdometry::operator=(StereoVisualOdometry&&) noexcept = default;

RelativePlanarMotion
StereoVisualOdometry::Process(const cv::Mat& left_image, const cv::Mat& right_image, TimePoint timestamp) {
  RelativePlanarMotion result;
  result.end_time = timestamp;
  result.base_frame = impl_->config.base_frame;
  if (impl_->previous_frame && timestamp <= impl_->previous_frame->timestamp) {
    result.start_time = impl_->previous_frame->timestamp;
    result.failure_reason = "timestamp is not strictly increasing";
    return result;
  }

  StereoFrame current;
  try {
    current = impl_->frontend.Process(left_image, right_image, timestamp);
  } catch (const std::exception& exception) {
    result.start_time = impl_->previous_frame ? impl_->previous_frame->timestamp : timestamp;
    result.failure_reason = exception.what();
    return result;
  }
  if (!impl_->previous_frame) {
    result.start_time = timestamp;
    result.status = TrackingStatus::kInitializing;
    impl_->previous_frame = std::make_unique<StereoFrame>(std::move(current));
    return result;
  }

  result.start_time = impl_->previous_frame->timestamp;
  auto estimate_result = impl_->motion_estimator.Estimate(*impl_->previous_frame, current);
  if (!estimate_result) {
    result.status = TrackingStatus::kInvalidInput;
    result.failure_reason = estimate_result.error().GetDescription();
    if (result.failure_reason.empty()) {
      result.failure_reason = "motion estimation failed";
    }
    impl_->previous_frame = std::make_unique<StereoFrame>(std::move(current));
    return result;
  }
  const MotionEstimate estimate = Unwrap(estimate_result);
  result.inlier_count = estimate.inlier_count;
  result.failure_reason = estimate.failure_reason;
  if (!estimate.motion_valid) {
    result.status = estimate.status;
    impl_->previous_frame = std::make_unique<StereoFrame>(std::move(current));
    return result;
  }

  result.delta = impl_->planar_projector.Project(estimate.relative_pose);
  result.status = estimate.status;
  if (!estimate.covariance_valid ||
      !impl_->planar_projector.ProjectCovariance(estimate.relative_pose, estimate.covariance, result.covariance)) {
    result.status = TrackingStatus::kDegenerate;
    result.failure_reason = "invalid planar covariance";
  }
  impl_->previous_frame = std::make_unique<StereoFrame>(std::move(current));
  return result;
}

void StereoVisualOdometry::Reset() {
  impl_->previous_frame.reset();
}

}  // namespace beluga_estimation::experimental
