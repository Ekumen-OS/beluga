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

#ifndef BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_CORE_IDENTIFIER_COMPARE_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
#define BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_CORE_IDENTIFIER_COMPARE_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)

/**
 * @file
 * @brief Identifier orderings of the DBN and the estimate store. Private: shared
 * by their sources and the snapshot benchmark, not installed.
 */

#include <string_view>
#include <tuple>

#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/core/identifier.hpp>

namespace beluga_estimation {

/// @brief Orders Identifier by (timestamp, name) with transparent TimePoint lookup.
///
/// Used by DBN indices and the topological-sort ready queue where chronological
/// traversal is the primary access pattern. Entries are clustered by timestamp
/// first, so all elements at the same time point are contiguous, and
/// lower_bound/upper_bound with a TimePoint argument finds the correct
/// chronological position regardless of name.
struct TimeAwareIdentifierCompare {
  using is_transparent = void;

  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.timestamp, a.name) < std::tie(b.timestamp, b.name);
  }

  bool operator()(const Identifier& a, const TimePoint& b) const { return a.timestamp < b; }

  bool operator()(const TimePoint& a, const Identifier& b) const { return a < b.timestamp; }
};

/// @brief Orders Identifier by (name, timestamp) with transparent string_view lookup.
///
/// Used by EstimateStore where semantic (name-based) operations need all
/// entries with the same name to be contiguous. The name-first ordering
/// clusters all timestamps for a given name together, enabling O(log n)
/// find(name).
struct NameAwareIdentifierCompare {
  using is_transparent = void;

  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.name, a.timestamp) < std::tie(b.name, b.timestamp);
  }

  bool operator()(const Identifier& a, std::string_view b) const { return a.name < b; }

  bool operator()(std::string_view a, const Identifier& b) const { return a < b.name; }
};

}  // namespace beluga_estimation

#endif  // BELUGA_ESTIMATION_SRC_PRIVATE_BELUGA_ESTIMATION_CORE_IDENTIFIER_COMPARE_HPP
