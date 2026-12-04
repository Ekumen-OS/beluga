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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_MATCHING_HPP_
#define BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_MATCHING_HPP_

#include <vector>

#include <opencv2/features2d.hpp>

namespace beluga_estimation::experimental {

std::vector<cv::DMatch> MatchDescriptors(const cv::Mat& query, const cv::Mat& train, double ratio);

}  // namespace beluga_estimation::experimental

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_VISUAL_ODOMETRY_MATCHING_HPP_
