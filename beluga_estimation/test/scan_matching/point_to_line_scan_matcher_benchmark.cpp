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

#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>

namespace {

void PointToLineMatch(benchmark::State& state) {
  using beluga_estimation::SE2d;
  using beluga_estimation::SO2d;
  using beluga_estimation::Vector2d;
  namespace experimental = beluga_estimation::experimental;
  const auto count = static_cast<std::size_t>(state.range(0));
  const SE2d truth(SO2d(0.08), Vector2d(0.14, -0.08));
  const auto target_t_reference = truth.inverse();
  const std::vector<Vector2d> corners{{-4, -3}, {3, -3}, {3, 2}, {1, 2}, {1, 1}, {-4, 1}};
  std::vector<Vector2d> reference;
  std::vector<Vector2d> target;
  reference.reserve(count);
  target.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double position =
        static_cast<double>(index) * static_cast<double>(corners.size()) / static_cast<double>(count);
    const auto edge = static_cast<std::size_t>(position);
    const Vector2d point =
        corners[edge] + (position - static_cast<double>(edge)) * (corners[(edge + 1) % corners.size()] - corners[edge]);
    reference.push_back(point);
    target.push_back(target_t_reference * point);
  }

  const experimental::PointToLineScanMatcher matcher;
  const auto probe = matcher.MatchWithDiagnostics(reference, target, SE2d{});
  if (probe.match.outcome != experimental::PlanarScanMatchOutcome::kConverged || !probe.match.reference_T_target ||
      (truth.inverse() * *probe.match.reference_T_target).log().norm() > 1e-3) {
    state.SkipWithError("The benchmark fixture failed to recover its known transform");
    return;
  }
  state.counters["updates"] = static_cast<double>(probe.match.diagnostics.iteration_count);
  for (auto _ : state) {
    auto candidate = matcher.MatchWithDiagnostics(reference, target, SE2d{});
    benchmark::DoNotOptimize(candidate);
  }
}

BENCHMARK(PointToLineMatch)->Arg(256)->Arg(720)->Arg(1080)->Arg(4096)->Unit(benchmark::kMillisecond)->UseRealTime();

}  // namespace
