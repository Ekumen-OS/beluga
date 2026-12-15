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

#ifndef BELUGA_ALGORITHM_DISTANCE_MAP_HPP
#define BELUGA_ALGORITHM_DISTANCE_MAP_HPP

#include <algorithm>
#include <cstddef>
#include <limits>
#include <queue>
#include <vector>

#include <range/v3/range/access.hpp>
#include <range/v3/range/primitives.hpp>
#include <range/v3/view/enumerate.hpp>

/**
 * \file
 * \brief Implementation of algorithm to calculate distance from obstacles.
 */

namespace beluga {

/// Returns a map where the value of each cell is the distance to the nearest obstacle.
/**
 * The algorithm uses O(N) time and memory, where `N=ranges::size(obstacle_map)`.
 *
 * \tparam Range A [sized range](https://en.cppreference.com/w/cpp/ranges/sized_range).
 *  Its value type must be bool.
 * \tparam DistanceFunction A callable type, its prototype must be
 *  (std::size_t, std::size_t) -> DistanceType. DistanceType must be an scalar type.
 * \tparam NeighborsFunction A callabe type, its prototype must be
 *  (std::size_t) -> NeighborsT, where NeighborsT is a
 *    [Range](https://en.cppreference.com/w/cpp/ranges/range)
 *    with value type std::size_t.
 * \param obstacle_mask A mask that represents obstacles in an environment.
 *  If the value of a cell is True, the cell has an obstacle.
 * \param distance_function Given the indexes of two cells in the map i and j,
 *  obstacle_map(i, j) must return the distance between the two cells.
 * \param neighbors_function Given the index i of one cell in the map,
 *  neighbors_function(i) returns the cell indexes of neighbor cells in the
 *  obstacle map.
 * \param max_distance_value The maximum distance anywhere in the map. Values over this will be truncated to this value.
 * \return A map where each cell value is the distance to the nearest object.
 */
template <class Range, class DistanceFunction, class NeighborsFunction>
auto nearest_obstacle_distance_map(
    Range&& obstacle_mask,
    DistanceFunction&& distance_function,
    NeighborsFunction&& neighbors_function,
    std::invoke_result_t<DistanceFunction, std::size_t, std::size_t> max_distance_value) {
  struct IndexPair {
    std::size_t nearest_obstacle_index;
    std::size_t index;
  };

  using DistanceType = std::invoke_result_t<DistanceFunction, std::size_t, std::size_t>;
  auto distance_map = std::vector<DistanceType>(ranges::size(obstacle_mask), max_distance_value);
  auto visited = std::vector<bool>(ranges::size(obstacle_mask), false);

  auto compare = [&distance_map](const IndexPair& first, const IndexPair& second) {
    return distance_map[first.index] > distance_map[second.index];
  };
  auto queue = std::priority_queue<IndexPair, std::vector<IndexPair>, decltype(compare)>{compare};

  for (auto [index, is_obstacle] : ranges::views::enumerate(obstacle_mask)) {
    if (is_obstacle) {
      visited[index] = true;
      distance_map[index] = 0;
      queue.push(IndexPair{index, index});  // The nearest obstacle is itself
    }
  }

  while (!queue.empty()) {
    auto parent = queue.top();
    queue.pop();
    for (const std::size_t index : neighbors_function(parent.index)) {
      if (!visited[index]) {
        visited[index] = true;
        const auto distance = distance_function(parent.nearest_obstacle_index, index);
        if (distance < max_distance_value) {
          distance_map[index] = distance;
          queue.push(IndexPair{parent.nearest_obstacle_index, index});
        }
      }
    }
  }

  return distance_map;
}

/// Squared Euclidean distance from each cell to the nearest obstacle, in cell units.
/**
 * Exact distance transform by Felzenszwalb and Huttenlocher, linear in the number of cells.
 *
 * \tparam Range A [sized range](https://en.cppreference.com/w/cpp/ranges/sized_range).
 *  Its value type must be bool.
 * \param obstacle_mask A row-major mask of `width * height` cells, true where the cell has an obstacle.
 * \param width Number of columns in the grid.
 * \param height Number of rows in the grid.
 * \return A map with the squared distance for each cell. If there are no obstacles, all values
 *  are larger than any squared distance in the grid.
 */
template <class Range>
std::vector<float> squared_distance_transform(Range&& obstacle_mask, std::size_t width, std::size_t height) {
  const auto unreachable = static_cast<float>(width + height);
  auto result = std::vector<float>(width * height);
  for (auto [index, is_obstacle] : ranges::views::enumerate(obstacle_mask)) {
    result[index] = is_obstacle ? 0.0F : unreachable;
  }

  // Distance along each column, sweeping down and then up, one row at a time.
  for (std::size_t i = width; i < result.size(); ++i) {
    result[i] = std::min(result[i], result[i - width] + 1.0F);
  }
  for (std::size_t i = result.size() - width; i-- > 0;) {
    result[i] = std::min(result[i], result[i + width] + 1.0F);
  }

  // Along each row, take the lower envelope of the parabolas (x - q)^2 + column_distance(q)^2.
  // Intersections are computed in double: in float they lose whole cells on wide maps.
  auto f = std::vector<double>(width);
  auto v = std::vector<std::size_t>(width);
  auto z = std::vector<double>(width + 1);
  const auto intersection = [&f](std::size_t p, std::size_t q) {
    const auto pd = static_cast<double>(p);
    const auto qd = static_cast<double>(q);
    return ((f[q] + qd * qd) - (f[p] + pd * pd)) / (2.0 * (qd - pd));
  };
  for (auto row = result.begin(); row != result.end(); row += static_cast<std::ptrdiff_t>(width)) {
    std::transform(row, row + static_cast<std::ptrdiff_t>(width), f.begin(), [](float d) { return double{d} * d; });
    std::size_t k = 0;
    v[0] = 0;
    z[0] = -std::numeric_limits<double>::infinity();
    z[1] = std::numeric_limits<double>::infinity();
    for (std::size_t q = 1; q < width; ++q) {
      double s = intersection(v[k], q);
      while (k > 0 && s <= z[k]) {
        --k;
        s = intersection(v[k], q);
      }
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = std::numeric_limits<double>::infinity();
    }
    k = 0;
    for (std::size_t q = 0; q < width; ++q) {
      while (z[k + 1] < static_cast<double>(q)) {
        ++k;
      }
      const auto dx = static_cast<double>(q) - static_cast<double>(v[k]);
      row[static_cast<std::ptrdiff_t>(q)] = static_cast<float>(dx * dx + f[v[k]]);
    }
  }
  return result;
}

}  // namespace beluga

#endif
