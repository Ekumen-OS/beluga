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

#include <stdexcept>
#include <string>

#include <beluga_estimation/experimental/types.hpp>

namespace beluga_estimation::experimental {
namespace {

cv::Mat ReadMatrix(cv::FileStorage& storage, const char* name) {
  cv::Mat value;
  storage[name] >> value;
  if (value.empty()) {
    throw std::invalid_argument(std::string("Missing calibration field: ") + name);
  }
  value.convertTo(value, CV_64F);
  return value;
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

}  // namespace beluga_estimation::experimental
