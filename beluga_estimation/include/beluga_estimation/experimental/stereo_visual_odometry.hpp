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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_STEREO_VISUAL_ODOMETRY_HPP_
#define BELUGA_ESTIMATION_EXPERIMENTAL_STEREO_VISUAL_ODOMETRY_HPP_

#include <memory>

#include <opencv2/core.hpp>

#include <beluga_estimation/experimental/types.hpp>

namespace beluga_estimation::experimental {

// Owns temporal tracking state, so copying would create two histories for the same stream.
class StereoVisualOdometry final {
 public:
  ~StereoVisualOdometry();

  static Result_<std::unique_ptr<StereoVisualOdometry>> Make(const VisualOdometryConfig& config);

  StereoVisualOdometry(StereoVisualOdometry&&) noexcept;
  StereoVisualOdometry& operator=(StereoVisualOdometry&&) noexcept;
  StereoVisualOdometry(const StereoVisualOdometry&) = delete;
  StereoVisualOdometry& operator=(const StereoVisualOdometry&) = delete;

  RelativePlanarMotion Process(const cv::Mat& left_image, const cv::Mat& right_image, TimePoint timestamp);

  // Discards the previous frame so the next Process call starts a new sequence.
  void Reset();

 private:
  explicit StereoVisualOdometry(const VisualOdometryConfig& config);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace beluga_estimation::experimental

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_STEREO_VISUAL_ODOMETRY_HPP_
