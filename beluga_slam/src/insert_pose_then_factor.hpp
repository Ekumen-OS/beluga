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

#pragma once

#include <memory>

#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace beluga_slam::detail {

/// The caller serializes graph writes and checks both identifiers before inserting.
template <typename InsertFactor>
beluga_estimation::Result InsertPoseThenFactor(
    beluga_estimation::DynamicBayesianNetwork& dbn,
    const std::shared_ptr<const beluga_estimation::SE2Variable>& variable,
    InsertFactor insert_factor) {
  auto added = dbn.Add(variable);
  if (!added) {
    return added;
  }
  auto inserted = insert_factor();
  if (!inserted) {
    auto rollback = dbn.Remove(variable);
    if (!rollback) {
      return beluga_estimation::Err(
          beluga_estimation::Error("SLAM keyframe rollback failed", beluga_estimation::CollectError(inserted)),
          beluga_estimation::CollectErrors(rollback));
    }
    return inserted;
  }
  return beluga_estimation::Ok();
}

}  // namespace beluga_slam::detail
