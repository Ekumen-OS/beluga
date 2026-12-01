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
#include <filesystem>
#include <string>
#include <vector>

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

TEST(StereoCalibrationTest, LoadsCalibrationAndRelativeConfigurationPaths) {
  const auto calibration_path = TestPath("calibration");
  const auto config_path = TestPath("config");
  {
    cv::FileStorage storage(calibration_path.string(), cv::FileStorage::WRITE);
    ASSERT_TRUE(storage.isOpened());
    AddCalibrationNodes(storage);
  }
  {
    cv::FileStorage storage(config_path.string(), cv::FileStorage::WRITE);
    ASSERT_TRUE(storage.isOpened());
    storage << "calibration_file" << calibration_path.filename().string();
    storage << "base_frame"
            << "base_link";
    storage << "features"
            << "{"
            << "nfeatures" << 640 << "}";
    const std::vector<double> translation{0.1, 0.2, 0.3};
    const std::vector<double> quaternion{0.0, 0.0, 0.0, 1.0};
    storage << "projection"
            << "{"
            << "t_base_camera"
            << "{"
            << "translation" << translation << "quaternion_xyzw" << quaternion << "}"
            << "}";
  }

  const auto config = LoadConfiguration(config_path.string());
  EXPECT_EQ(config.calibration.image_size, cv::Size(320, 240));
  EXPECT_EQ(config.base_frame, "base_link");
  EXPECT_EQ(config.orb_features, 640);
  EXPECT_TRUE(config.T_base_camera.translation().isApprox(Eigen::Vector3d(0.1, 0.2, 0.3)));

  std::filesystem::remove(config_path);
  std::filesystem::remove(calibration_path);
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
  config.T_base_camera =
      Sophus::SE3d(Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, 0.2)), Eigen::Vector3d(0.2, -0.1, 0.3));
  const Sophus::SE3d camera_motion(
      Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, 0.03)), Eigen::Vector3d(0.05, 0.02, 0.1));
  const Sophus::SE3d expected = config.T_base_camera * camera_motion * config.T_base_camera.inverse();

  const PlanarProjector projector(config);
  const Eigen::Vector3d projected = projector.Project(camera_motion);
  EXPECT_NEAR(projected.x(), expected.translation().x(), 1.0e-12);
  EXPECT_NEAR(projected.y(), expected.translation().y(), 1.0e-12);
  EXPECT_NEAR(projected.z(), std::atan2(expected.so3().matrix()(1, 0), expected.so3().matrix()(0, 0)), 1.0e-12);

  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Identity();
  covariance(0, 5) = covariance(5, 0) = 0.1;
  Eigen::Matrix3d projected_covariance;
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

  const MotionEstimate estimate = estimator.Estimate(previous, current);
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

  const MotionEstimate estimate = estimator.Estimate(previous, current);
  EXPECT_EQ(estimate.status, TrackingStatus::kInsufficientInliers);
  EXPECT_FALSE(estimate.motion_valid);
}

TEST(StereoVisualOdometryTest, PropagatesTimestampsAndFailureStatuses) {
  auto config = MakeConfig();
  config.base_frame = "robot_base";
  StereoVisualOdometry vo(config);
  const cv::Mat blank(config.calibration.image_size, CV_8U, cv::Scalar(0));

  const auto invalid_image = vo.Process(cv::Mat(), blank, 1.0);
  EXPECT_EQ(invalid_image.status, TrackingStatus::kInvalidInput);
  EXPECT_EQ(invalid_image.base_frame, "robot_base");
  EXPECT_EQ(invalid_image.start_time, 1.0);
  EXPECT_EQ(invalid_image.end_time, 1.0);
  EXPECT_FALSE(invalid_image.delta.allFinite());
  EXPECT_FALSE(invalid_image.covariance.allFinite());

  const auto initializing = vo.Process(blank, blank, 2.0);
  EXPECT_EQ(initializing.status, TrackingStatus::kInitializing);
  EXPECT_EQ(initializing.base_frame, "robot_base");
  EXPECT_EQ(initializing.start_time, 2.0);
  EXPECT_EQ(initializing.end_time, 2.0);

  const auto out_of_order = vo.Process(blank, blank, 1.5);
  EXPECT_EQ(out_of_order.status, TrackingStatus::kInvalidInput);
  EXPECT_EQ(out_of_order.start_time, 2.0);
  EXPECT_EQ(out_of_order.end_time, 1.5);

  const auto insufficient = vo.Process(blank, blank, 3.0);
  EXPECT_EQ(insufficient.status, TrackingStatus::kInsufficientFeatures);
  EXPECT_EQ(insufficient.start_time, 2.0);
  EXPECT_EQ(insufficient.end_time, 3.0);
  EXPECT_FALSE(insufficient.delta.allFinite());
  EXPECT_FALSE(insufficient.covariance.allFinite());
}

}  // namespace
}  // namespace beluga_estimation::experimental
