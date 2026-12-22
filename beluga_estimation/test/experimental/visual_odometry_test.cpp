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

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <beluga_estimation/experimental/stereo_visual_odometry.hpp>

#include "matching.hpp"
#include "motion_estimator.hpp"
#include "planar_projection.hpp"
#include "stereo_frontend.hpp"

namespace beluga_estimation::experimental {
namespace {

VisualOdometryConfig MakeConfig() {
  VisualOdometryConfig config;
  config.calibration.image_size = cv::Size(320, 240);
  config.calibration.left_camera_matrix =
      (cv::Mat_<double>(3, 3) << 200.0, 0.0, 160.0, 0.0, 200.0, 120.0, 0.0, 0.0, 1.0);
  config.calibration.right_camera_matrix = config.calibration.left_camera_matrix.clone();
  config.calibration.left_distortion = cv::Mat::zeros(1, 5, CV_64F);
  config.calibration.right_distortion = cv::Mat::zeros(1, 5, CV_64F);
  config.calibration.rotation_right_left = cv::Mat::eye(3, 3, CV_64F);
  config.calibration.translation_right_left = (cv::Mat_<double>(3, 1) << -0.1, 0.0, 0.0);
  return config;
}

void AddCalibrationNodes(cv::FileStorage& storage) {
  const auto config = MakeConfig();
  storage << "image_width" << config.calibration.image_size.width;
  storage << "image_height" << config.calibration.image_size.height;
  storage << "K_left" << config.calibration.left_camera_matrix;
  storage << "D_left" << config.calibration.left_distortion;
  storage << "K_right" << config.calibration.right_camera_matrix;
  storage << "D_right" << config.calibration.right_distortion;
  storage << "R_right_left" << config.calibration.rotation_right_left;
  storage << "t_right_left" << config.calibration.translation_right_left;
}

std::filesystem::path TestPath(const std::string& suffix) {
  return std::filesystem::temp_directory_path() / ("beluga_visual_odometry_test_" + suffix + ".yml");
}

void SetDescriptors(cv::Mat& descriptors) {
  descriptors = cv::Mat(12, 32, CV_8U);
  for (int row = 0; row < descriptors.rows; ++row) {
    for (int column = 0; column < descriptors.cols; ++column) {
      descriptors.at<unsigned char>(row, column) = static_cast<unsigned char>(row * 17 + column);
    }
  }
}

StereoFrame MakeFrame(const cv::Mat& descriptors) {
  StereoFrame frame;
  frame.descriptors = descriptors.clone();
  frame.keypoints.reserve(static_cast<std::size_t>(descriptors.rows));
  frame.points.reserve(static_cast<std::size_t>(descriptors.rows));
  frame.has_point.assign(static_cast<std::size_t>(descriptors.rows), true);
  for (int row = 0; row < descriptors.rows; ++row) {
    const float x = static_cast<float>(row % 4 - 1) * 0.25F;
    const float y = static_cast<float>(row / 4 - 1) * 0.2F;
    const float z = 3.0F + static_cast<float>(row % 3) * 0.4F;
    frame.points.emplace_back(x, y, z);
    frame.keypoints.emplace_back(200.0F * x / z + 160.0F, 200.0F * y / z + 120.0F, 8.0F);
  }
  return frame;
}

TEST(StereoCalibrationTest, LoadsCalibrationFile) {
  const auto calibration_path = TestPath("calibration");
  {
    cv::FileStorage storage(calibration_path.string(), cv::FileStorage::WRITE);
    ASSERT_TRUE(storage.isOpened());
    AddCalibrationNodes(storage);
  }
  auto calibration_result = StereoCalibration::LoadFromFile(calibration_path.string());
  ASSERT_TRUE(calibration_result);
  const auto calibration = Unwrap(calibration_result);
  EXPECT_EQ(calibration.image_size, cv::Size(320, 240));
  EXPECT_EQ(calibration.left_camera_matrix.rows, 3);
  EXPECT_EQ(calibration.left_camera_matrix.cols, 3);
  std::filesystem::remove(calibration_path);
}

TEST(StereoCalibrationTest, ReportsMissingCalibrationAsFailure) {
  const auto path = TestPath("missing_calibration");
  std::filesystem::remove(path);
  const auto result = StereoCalibration::LoadFromFile(path.string());
  ASSERT_FALSE(result);
  EXPECT_EQ(result.error(), Error::kFailure);
}

TEST(VisualOdometryConfigTest, RejectsInvalidConfiguration) {
  auto config = MakeConfig();
  config.min_inliers = 3;

  const auto validation = ValidateConfiguration(config);
  ASSERT_FALSE(validation);
  EXPECT_EQ(validation.error(), Error::kFailure);

  const auto vo_result = StereoVisualOdometry::Make(config);
  ASSERT_FALSE(vo_result);
  EXPECT_EQ(vo_result.error(), Error::kFailure);
}

TEST(StereoFrontendTest, BuildsRectifiedProjectionsFromCalibration) {
  const auto config = MakeConfig();
  StereoFrontend frontend(config);
  EXPECT_EQ(frontend.ProjectionLeft().rows, 3);
  EXPECT_EQ(frontend.ProjectionLeft().cols, 4);
  EXPECT_EQ(frontend.ProjectionRight().rows, 3);
  EXPECT_EQ(frontend.ProjectionRight().cols, 4);
  EXPECT_LT(frontend.ProjectionRight().at<double>(0, 3), 0.0);
}

TEST(MatchingTest, UsesForwardRatioCorrespondences) {
  cv::Mat query(3, 32, CV_8U, cv::Scalar(0));
  cv::Mat train(2, 32, CV_8U, cv::Scalar(0));
  train.row(1).setTo(255);
  query.row(2).setTo(255);

  const auto matches = MatchDescriptors(query, train, 0.75);
  ASSERT_EQ(matches.size(), 3U);
  EXPECT_EQ(matches[0].trainIdx, 0);
  EXPECT_EQ(matches[1].trainIdx, 0);
  EXPECT_EQ(matches[2].trainIdx, 1);
}

TEST(PlanarProjectionTest, UsesBaseFrameXYAndYaw) {
  auto config = MakeConfig();
  config.T_base_camera = SE3d(SO3d::exp(Vector3d(0.0, 0.0, 0.2)), Vector3d(0.2, -0.1, 0.3));
  const SE3d camera_motion(SO3d::exp(Vector3d(0.0, 0.0, 0.03)), Vector3d(0.05, 0.02, 0.1));
  const SE3d expected = config.T_base_camera * camera_motion * config.T_base_camera.inverse();

  const PlanarProjector projector(config);
  const Vector3d projected = projector.Project(camera_motion);
  EXPECT_NEAR(projected.x(), expected.translation().x(), 1.0e-12);
  EXPECT_NEAR(projected.y(), expected.translation().y(), 1.0e-12);
  EXPECT_NEAR(projected.z(), std::atan2(expected.so3().matrix()(1, 0), expected.so3().matrix()(0, 0)), 1.0e-12);

  Matrix6d covariance = Matrix6d::Identity();
  covariance(0, 5) = covariance(5, 0) = 0.1;
  Matrix3d projected_covariance;
  ASSERT_TRUE(projector.ProjectCovariance(camera_motion, covariance, projected_covariance));
  EXPECT_TRUE(projected_covariance.allFinite());
  EXPECT_TRUE(projected_covariance.isApprox(projected_covariance.transpose(), 1.0e-12));
}

TEST(MotionEstimatorTest, PropagatesTrackingInliersAndCovariance) {
  const auto config = MakeConfig();
  cv::Mat descriptors;
  SetDescriptors(descriptors);
  const StereoFrame previous = MakeFrame(descriptors);
  const StereoFrame current = MakeFrame(descriptors);
  StereoFrontend frontend(config);
  MotionEstimator estimator(config, frontend.ProjectionLeft());

  auto estimate_result = estimator.Estimate(previous, current);
  ASSERT_TRUE(estimate_result);
  const MotionEstimate estimate = Unwrap(estimate_result);
  EXPECT_EQ(estimate.status, TrackingStatus::kTracking);
  EXPECT_TRUE(estimate.motion_valid);
  EXPECT_TRUE(estimate.covariance_valid);
  EXPECT_EQ(estimate.inlier_count, 12U);
  EXPECT_TRUE(estimate.covariance.allFinite());
}

TEST(MotionEstimatorTest, DistinguishesInsufficientInliers) {
  auto config = MakeConfig();
  config.min_inliers = 12;
  cv::Mat descriptors(6, 32, CV_8U);
  for (int row = 0; row < descriptors.rows; ++row) {
    descriptors.row(row).setTo(static_cast<unsigned char>(row * 31));
  }
  const StereoFrame previous = MakeFrame(descriptors);
  const StereoFrame current = MakeFrame(descriptors);
  StereoFrontend frontend(config);
  MotionEstimator estimator(config, frontend.ProjectionLeft());

  auto estimate_result = estimator.Estimate(previous, current);
  ASSERT_TRUE(estimate_result);
  const MotionEstimate estimate = Unwrap(estimate_result);
  EXPECT_EQ(estimate.status, TrackingStatus::kInsufficientInliers);
  EXPECT_FALSE(estimate.motion_valid);
}

TEST(MotionEstimatorTest, PropagatesUnexpectedFailuresAsResults) {
  const auto config = MakeConfig();
  cv::Mat descriptors;
  SetDescriptors(descriptors);
  const StereoFrame previous = MakeFrame(descriptors);
  const StereoFrame current = MakeFrame(descriptors);
  MotionEstimator estimator(config, cv::Mat());

  const auto estimate_result = estimator.Estimate(previous, current);
  ASSERT_FALSE(estimate_result);
  EXPECT_EQ(estimate_result.error(), Error::kFailure);
  EXPECT_FALSE(estimate_result.error().GetDescription().empty());
}

TEST(StereoVisualOdometryTest, PropagatesTimestampsAndFailureStatuses) {
  auto config = MakeConfig();
  config.base_frame = "robot_base";
  auto vo_result = StereoVisualOdometry::Make(config);
  ASSERT_TRUE(vo_result);
  auto vo = Unwrap(vo_result);
  const cv::Mat blank(config.calibration.image_size, CV_8U, cv::Scalar(0));
  const TimePoint first_time{std::chrono::seconds{1}};
  const TimePoint second_time{std::chrono::seconds{2}};
  const TimePoint out_of_order_time{std::chrono::milliseconds{1500}};
  const TimePoint third_time{std::chrono::seconds{3}};

  const auto invalid_image = vo->Process(cv::Mat(), blank, first_time);
  EXPECT_EQ(invalid_image.status, TrackingStatus::kInvalidInput);
  EXPECT_EQ(invalid_image.base_frame, "robot_base");
  EXPECT_EQ(invalid_image.start_time, first_time);
  EXPECT_EQ(invalid_image.end_time, first_time);
  EXPECT_FALSE(invalid_image.delta.allFinite());
  EXPECT_FALSE(invalid_image.covariance.allFinite());

  const auto initializing = vo->Process(blank, blank, second_time);
  EXPECT_EQ(initializing.status, TrackingStatus::kInitializing);
  EXPECT_EQ(initializing.base_frame, "robot_base");
  EXPECT_EQ(initializing.start_time, second_time);
  EXPECT_EQ(initializing.end_time, second_time);

  const auto out_of_order = vo->Process(blank, blank, out_of_order_time);
  EXPECT_EQ(out_of_order.status, TrackingStatus::kInvalidInput);
  EXPECT_EQ(out_of_order.start_time, second_time);
  EXPECT_EQ(out_of_order.end_time, out_of_order_time);

  const auto insufficient = vo->Process(blank, blank, third_time);
  EXPECT_EQ(insufficient.status, TrackingStatus::kInsufficientFeatures);
  EXPECT_EQ(insufficient.start_time, second_time);
  EXPECT_EQ(insufficient.end_time, third_time);
  EXPECT_FALSE(insufficient.delta.allFinite());
  EXPECT_FALSE(insufficient.covariance.allFinite());
}

TEST(StereoVisualOdometryTest, ResetStartsNewSequence) {
  const auto config = MakeConfig();
  auto vo_result = StereoVisualOdometry::Make(config);
  ASSERT_TRUE(vo_result);
  auto vo = Unwrap(vo_result);
  const cv::Mat blank(config.calibration.image_size, CV_8U, cv::Scalar(0));
  const TimePoint first_time{std::chrono::seconds{1}};
  const TimePoint second_time{std::chrono::seconds{2}};

  const auto first = vo->Process(blank, blank, first_time);
  EXPECT_EQ(first.status, TrackingStatus::kInitializing);

  vo->Reset();

  const auto after_reset = vo->Process(blank, blank, second_time);
  EXPECT_EQ(after_reset.status, TrackingStatus::kInitializing);
  EXPECT_EQ(after_reset.start_time, second_time);
  EXPECT_EQ(after_reset.end_time, second_time);
  EXPECT_FALSE(after_reset.delta.allFinite());
  EXPECT_FALSE(after_reset.covariance.allFinite());
}

}  // namespace
}  // namespace beluga_estimation::experimental
