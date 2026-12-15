// Copyright 2022-2023 Ekumen, Inc.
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

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <random>
#include <tuple>
#include <vector>

#include "beluga/algorithm/distance_map.hpp"

namespace {

auto array_distance(std::size_t first, std::size_t second) {
  return std::abs(static_cast<intmax_t>(first) - static_cast<intmax_t>(second));
}

auto make_neighbors_function(std::size_t size) {
  return [=](std::size_t index) {
    auto result = std::vector<std::size_t>{};
    if (index > 0) {
      result.push_back(index - 1);
    }
    if (index < size - 1) {
      result.push_back(index + 1);
    }
    return result;
  };
}

TEST(DistanceMap, None) {
  auto map = std::vector<bool>{};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 1);
  ASSERT_EQ(distance_map.size(), 0);
}

TEST(DistanceMap, EmptyNonZeroDistanceMin) {
  auto map = std::array<bool, 6>{false, false, false, false, false, false};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 10);
  ASSERT_THAT(distance_map, testing::ElementsAre(10, 10, 10, 10, 10, 10));
}

TEST(DistanceMap, Full) {
  auto map = std::array<bool, 6>{true, true, true, true, true, true};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 10);
  ASSERT_THAT(distance_map, testing::ElementsAre(0, 0, 0, 0, 0, 0));
}

TEST(DistanceMap, Case1) {
  auto map = std::array<bool, 6>{false, true, false, false, false, true};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 10);
  ASSERT_THAT(distance_map, testing::ElementsAre(1, 0, 1, 2, 1, 0));
}

TEST(DistanceMap, Case2) {
  auto map = std::array<bool, 6>{true, true, false, false, false, false};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 10);
  ASSERT_THAT(distance_map, testing::ElementsAre(0, 0, 1, 2, 3, 4));
}

TEST(DistanceMap, Case3) {
  auto map = std::array<bool, 6>{false, false, false, false, false, true};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 10);
  ASSERT_THAT(distance_map, testing::ElementsAre(5, 4, 3, 2, 1, 0));
}

TEST(DistanceMap, MapWithTruncatedDistances) {
  auto map = std::array<bool, 6>{false, false, false, false, false, true};
  auto distance_map = beluga::nearest_obstacle_distance_map(map, array_distance, make_neighbors_function(6), 3);
  ASSERT_THAT(distance_map, testing::ElementsAre(3, 3, 3, 2, 1, 0));
}

std::vector<float> brute_force_squared_distances(const std::vector<bool>& mask, std::size_t width) {
  auto result = std::vector<float>(mask.size(), std::numeric_limits<float>::infinity());
  for (std::size_t i = 0; i < mask.size(); ++i) {
    for (std::size_t j = 0; j < mask.size(); ++j) {
      if (mask[j]) {
        const auto dx = static_cast<float>(i % width) - static_cast<float>(j % width);
        const std::size_t yi = i / width;
        const std::size_t yj = j / width;
        const auto dy = static_cast<float>(yi) - static_cast<float>(yj);
        result[i] = std::min(result[i], dx * dx + dy * dy);
      }
    }
  }
  return result;
}

TEST(SquaredDistanceTransform, MatchesBruteForce) {
  auto generator = std::mt19937{42};
  for (const auto& [width, height, density] :
       {std::tuple{1UL, 1UL, 1.0}, std::tuple{1UL, 17UL, 0.1}, std::tuple{23UL, 1UL, 0.1}, std::tuple{31UL, 19UL, 0.02},
        std::tuple{40UL, 40UL, 0.2}, std::tuple{64UL, 7UL, 0.5}}) {
    auto mask = std::vector<bool>(width * height);
    auto obstacle = std::bernoulli_distribution{density};
    std::generate(mask.begin(), mask.end(), [&] { return obstacle(generator); });
    mask[mask.size() / 2] = true;
    ASSERT_THAT(
        beluga::squared_distance_transform(mask, width, height),
        testing::ElementsAreArray(brute_force_squared_distances(mask, width)));
  }
}

TEST(SquaredDistanceTransform, WideRow) {
  constexpr std::size_t kWidth = 40000;
  auto mask = std::vector<bool>(kWidth);
  mask[5] = mask[kWidth - 10] = mask[kWidth - 1] = true;
  ASSERT_THAT(
      beluga::squared_distance_transform(mask, kWidth, 1),
      testing::ElementsAreArray(brute_force_squared_distances(mask, kWidth)));
}

TEST(SquaredDistanceTransform, NoObstacles) {
  const auto mask = std::vector<bool>(12, false);
  for (const float distance : beluga::squared_distance_transform(mask, 4, 3)) {
    ASSERT_GT(distance, 3 * 3 + 2 * 2);
  }
}

}  // namespace
