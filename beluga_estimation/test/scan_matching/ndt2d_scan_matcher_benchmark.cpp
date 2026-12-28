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

#include <cstddef>
#include <vector>

#include <benchmark/benchmark.h>

#include <beluga_estimation/experimental/ndt2d_scan_matcher.hpp>
#include <beluga_estimation/synthetic_scan_pair.hpp>

namespace {

void Ndt2dMatch(benchmark::State& state) {
  using namespace beluga_estimation;
  using namespace beluga_estimation::experimental;
  const auto count = static_cast<std::size_t>(state.range(0));
  const SE2d truth(SO2d(0.08), Vector2d(0.14, -0.08));
  const SE2d guess = truth * SE2d(SO2d(0.018), Vector2d(0.04, -0.05));
  const auto target_T_reference = truth.inverse();
  const auto room = testing::MakeSyntheticScene<double>(testing::SyntheticScene::kDenseRoom);
  std::vector<Vector2d> reference;
  std::vector<Vector2d> target;
  reference.reserve(count);
  target.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double position = static_cast<double>(index * room.size()) / static_cast<double>(count);
    const auto segment = static_cast<std::size_t>(position);
    const Vector2d point =
        room[segment] + (position - static_cast<double>(segment)) * (room[(segment + 1) % room.size()] - room[segment]);
    reference.push_back(point);
    target.push_back(target_T_reference * point);
  }

  const Ndt2dScanMatcher matcher;
  const auto probe = matcher.MatchWithDiagnostics(reference, target, guess);
  if (probe.match.outcome != PlanarScanMatchOutcome::kConverged || !probe.match.reference_T_target ||
      (truth.inverse() * *probe.match.reference_T_target).log().norm() > 0.035) {
    state.SkipWithError("The benchmark fixture failed to recover its known transform");
    return;
  }
  state.counters["updates"] = static_cast<double>(probe.match.diagnostics.iteration_count);
  for (auto _ : state) {
    auto candidate = matcher.MatchWithDiagnostics(reference, target, guess);
    benchmark::DoNotOptimize(candidate);
  }
}

BENCHMARK(Ndt2dMatch)->Arg(256)->Arg(720)->Arg(1080)->Arg(4096)->Unit(benchmark::kMillisecond)->UseRealTime();

}  // namespace
