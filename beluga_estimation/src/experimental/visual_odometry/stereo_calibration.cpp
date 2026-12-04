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
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include <beluga_estimation/experimental/types.hpp>

namespace beluga_estimation::experimental {
namespace {

template <typename T>
void ReadIfPresent(const cv::FileNode& node, const char* name, T& value) {
  if (!node[name].empty()) {
    node[name] >> value;
  }
}

cv::Mat ReadMatrix(cv::FileStorage& storage, const char* name) {
  cv::Mat value;
  storage[name] >> value;
  if (value.empty()) {
    throw std::invalid_argument(std::string("Missing calibration field: ") + name);
  }
  value.convertTo(value, CV_64F);
  return value;
}

SE3d ReadBaseFromCamera(const cv::FileNode& projection) {
  const auto transform = projection["t_base_camera"];
  std::vector<double> translation{0.0, 0.0, 0.0};
  std::vector<double> quaternion{0.0, 0.0, 0.0, 1.0};
  ReadIfPresent(transform, "translation", translation);
  ReadIfPresent(transform, "quaternion_xyzw", quaternion);
  if (translation.size() != 3 || quaternion.size() != 4) {
    throw std::invalid_argument("Invalid t_base_camera transform");
  }
  Quaterniond rotation(quaternion[3], quaternion[0], quaternion[1], quaternion[2]);
  if (rotation.norm() <= 1.0e-12) {
    throw std::invalid_argument("Invalid t_base_camera quaternion");
  }
  rotation.normalize();
  return SE3d(SO3d(rotation.toRotationMatrix()), Vector3d(translation[0], translation[1], translation[2]));
}

}  // namespace

Result_<StereoCalibration> StereoCalibration::LoadFromFile(const std::string& path) {
  try {
    cv::FileStorage storage(path, cv::FileStorage::READ);
    if (!storage.isOpened()) {
      return Err(Error::kFailure, "Could not open stereo calibration file: " + path);
    }
    StereoCalibration calibration;
    calibration.image_size =
        cv::Size(static_cast<int>(storage["image_width"]), static_cast<int>(storage["image_height"]));
    calibration.left_camera_matrix = ReadMatrix(storage, "K_left");
    calibration.left_distortion = ReadMatrix(storage, "D_left");
    calibration.right_camera_matrix = ReadMatrix(storage, "K_right");
    calibration.right_distortion = ReadMatrix(storage, "D_right");
    calibration.rotation_right_left = ReadMatrix(storage, "R_right_left");
    calibration.translation_right_left = ReadMatrix(storage, "t_right_left").reshape(1, 3).clone();
    if (calibration.image_size.width <= 0 || calibration.image_size.height <= 0 ||
        calibration.left_camera_matrix.rows != 3 || calibration.left_camera_matrix.cols != 3 ||
        calibration.right_camera_matrix.rows != 3 || calibration.right_camera_matrix.cols != 3 ||
        calibration.rotation_right_left.rows != 3 || calibration.rotation_right_left.cols != 3 ||
        cv::norm(calibration.translation_right_left) <= 0.0) {
      return Err(Error::kFailure, "Invalid stereo calibration");
    }
    if (!cv::checkRange(calibration.left_camera_matrix) || !cv::checkRange(calibration.right_camera_matrix) ||
        !cv::checkRange(calibration.rotation_right_left) || !cv::checkRange(calibration.translation_right_left) ||
        (!calibration.left_distortion.empty() && !cv::checkRange(calibration.left_distortion)) ||
        (!calibration.right_distortion.empty() && !cv::checkRange(calibration.right_distortion))) {
      return Err(Error::kFailure, "Stereo calibration contains non-finite values");
    }
    return calibration;
  } catch (const std::exception& exception) {
    return Err(Error::kFailure, exception.what());
  }
}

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

Result_<VisualOdometryConfig> LoadConfiguration(const std::string& path) {
  try {
    cv::FileStorage storage(path, cv::FileStorage::READ);
    if (!storage.isOpened()) {
      return Err(Error::kFailure, "Could not open VO configuration file: " + path);
    }
    const cv::FileNode root = storage.root();
    std::string calibration_path;
    ReadIfPresent(root, "calibration_file", calibration_path);
    if (calibration_path.empty()) {
      return Err(Error::kFailure, "Configuration must define calibration_file");
    }
    std::filesystem::path calibration_file(calibration_path);
    if (calibration_file.is_relative()) {
      calibration_file = std::filesystem::path(path).parent_path() / calibration_file;
    }

    VisualOdometryConfig config;
    auto calibration_result = StereoCalibration::LoadFromFile(calibration_file.string());
    if (!calibration_result) {
      return Err(CollectError(calibration_result));
    }
    config.calibration = Unwrap(calibration_result);
    ReadIfPresent(root, "base_frame", config.base_frame);
    const auto features = root["features"];
    ReadIfPresent(features, "nfeatures", config.orb_features);
    ReadIfPresent(features, "scale_factor", config.orb_scale_factor);
    ReadIfPresent(features, "nlevels", config.orb_levels);
    ReadIfPresent(features, "fast_threshold", config.orb_fast_threshold);
    const auto matching = root["matching"];
    ReadIfPresent(matching, "ratio_threshold", config.descriptor_ratio);
    const auto geometry = root["geometry"];
    ReadIfPresent(geometry, "max_vertical_error", config.max_vertical_error_pixels);
    ReadIfPresent(geometry, "min_disparity", config.min_disparity_pixels);
    ReadIfPresent(geometry, "min_inliers", config.min_inliers);
    const auto triangulation = root["triangulation"];
    ReadIfPresent(triangulation, "min_depth", config.min_depth_meters);
    ReadIfPresent(triangulation, "max_depth", config.max_depth_meters);
    const auto motion = root["motion"];
    ReadIfPresent(motion, "pnp_reprojection_error", config.pnp_reprojection_error_pixels);
    ReadIfPresent(motion, "pnp_iterations", config.pnp_iterations);
    ReadIfPresent(motion, "pnp_confidence", config.pnp_confidence);
    ReadIfPresent(root["uncertainty"], "pixel_noise_sigma", config.pixel_noise_sigma);
    ReadIfPresent(root["evaluation"], "minimum_tracking_ratio", config.minimum_tracking_ratio);
    config.T_base_camera = ReadBaseFromCamera(root["projection"]);

    Result validation = ValidateConfiguration(config);
    if (!validation) {
      return Err(CollectError(validation));
    }
    return config;
  } catch (const std::exception& exception) {
    return Err(Error::kFailure, exception.what());
  }
}

}  // namespace beluga_estimation::experimental
