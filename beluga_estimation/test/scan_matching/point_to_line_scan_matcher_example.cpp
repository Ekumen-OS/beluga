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

#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>

/// Recorded-pair smoke runner: file plus explicit initial x, y and yaw (radians).
int main(int argc, char** argv) {
  try {
    if (argc != 5) {
      throw std::invalid_argument("Usage: point_to_line_scan_matcher_example PAIR X Y YAW");
    }
    std::ifstream stream(argv[1]);
    std::string token;
    double x, y, yaw;
    if (!(stream >> token) || token != "BELUGA_SCAN_PAIR_V1" || !(stream >> token >> x >> y >> yaw) ||
        token != "ground_truth" || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
      throw std::invalid_argument("Invalid recorded-pair header");
    }
    const beluga_estimation::SE2d truth(beluga_estimation::SO2d(yaw), beluga_estimation::Vector2d(x, y));
    const auto read = [&](const std::string& label) {
      std::size_t count;
      if (!(stream >> token >> count) || token != label || count == 0 || count > 4096) {
        throw std::invalid_argument("Invalid scan label/count");
      }
      std::vector<beluga_estimation::Vector2d> points(count);
      for (auto& point : points) {
        if (!(stream >> point.x() >> point.y())) {
          throw std::invalid_argument("Invalid point");
        }
      }
      return points;
    };
    const auto reference = read("reference");
    const auto target = read("target");
    if (stream >> token) {
      throw std::invalid_argument("Unexpected trailing data");
    }
    const auto number = [](const char* text) {
      const std::string value(text);
      std::size_t used;
      const double parsed = std::stod(value, &used);
      if (used != value.size() || !std::isfinite(parsed)) {
        throw std::invalid_argument("Invalid initial guess");
      }
      return parsed;
    };
    const beluga_estimation::SE2d guess(
        beluga_estimation::SO2d(number(argv[4])), beluga_estimation::Vector2d(number(argv[2]), number(argv[3])));
    const auto result = beluga_estimation::experimental::PointToLineScanMatcher{}.Match(reference, target, guess);
    const char* outcomes[] = {"converged",      "rejected",      "degenerate",
                              "no_convergence", "invalid_input", "numerical_failure"};
    std::cout << std::setprecision(17) << "{\"outcome\":\"" << outcomes[static_cast<int>(result.outcome)]
              << "\",\"iterations\":" << result.diagnostics.iteration_count;
    if (result.diagnostics.correspondence_count) {
      std::cout << ",\"correspondence_count\":" << *result.diagnostics.correspondence_count
                << ",\"inlier_fraction\":" << *result.diagnostics.inlier_fraction;
    }
    if (result.diagnostics.score) {
      std::cout << ",\"rmse\":" << *result.diagnostics.score;
    }
    if (result.reference_T_target) {
      const auto& pose = *result.reference_T_target;
      std::cout << ",\"estimate\":[" << pose.translation().x() << ',' << pose.translation().y() << ','
                << pose.so2().log() << "],\"translation_error\":" << (pose.translation() - truth.translation()).norm()
                << ",\"rotation_error\":" << std::abs((truth.so2().inverse() * pose.so2()).log());
    }
    std::cout << "}\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
