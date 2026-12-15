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

#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <beluga_estimation/experimental/ndt2d_scan_matcher.hpp>
#include <beluga_estimation/synthetic_scan_pair.hpp>

namespace {

using namespace beluga_estimation;
using namespace beluga_estimation::experimental;
using beluga_estimation::testing::MakeSyntheticScanPair;
using beluga_estimation::testing::MakeSyntheticScene;
using beluga_estimation::testing::SyntheticScene;
using Outcome = PlanarScanMatchOutcome;
using Termination = Ndt2dTermination;

TEST(Ndt2dScanMatcher, ImprovesAlignmentFromNearbyGuessAndIsRepeatable) {
  const Ndt2dScanMatcher matcher;
  RandomNumberGenerator generator(42);
  for (const double yaw : {0.12, 3.15}) {
    const SE2d truth(SO2d(yaw), Vector2d(0.2, -0.1));
    const auto scans = MakeSyntheticScanPair(SyntheticScene::kDenseRoom, truth, generator);
    const SE2d guess = truth * SE2d(SO2d(0.018), Vector2d(0.04, -0.05));
    const auto result = matcher.MatchWithDiagnostics(scans.reference, scans.target, guess);
    ASSERT_TRUE(result.match.reference_T_target);
    const auto error = (truth.inverse() * *result.match.reference_T_target).log();
    EXPECT_EQ(result.match.outcome, Outcome::kConverged) << error.transpose();
    EXPECT_LT(error.head<2>().norm(), 0.035);
    EXPECT_LT(std::abs(error.z()), 0.01);
    EXPECT_GT(result.match.diagnostics.iteration_count, 0U);
    ASSERT_TRUE(result.translation_geometry_ratio);
    EXPECT_GT(*result.translation_geometry_ratio, 0.1);

    const auto repeated = matcher.Match(scans.reference, scans.target, guess);
    ASSERT_TRUE(repeated.reference_T_target);
    EXPECT_TRUE(repeated.reference_T_target->matrix().isApprox(result.match.reference_T_target->matrix(), 1e-12));
    EXPECT_EQ(repeated.diagnostics.score, result.match.diagnostics.score);
    EXPECT_EQ(repeated.outcome, result.match.outcome);
  }
}

TEST(Ndt2dScanMatcher, CountsTargetPointsOnceAcrossOverlappingCells) {
  const std::vector<Vector2d> reference{{1.19, 0.43}, {1.24, 0.50}, {1.26, 0.40}, {1.31, 0.46}};
  auto target = reference;
  target.resize(2 * reference.size(), Vector2d(30.0, 0.0));
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = 3;
  config.min_supported_fraction = 0.75;
  const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(reference, target, SE2d{});
  EXPECT_EQ(result.populated_cell_count, 2U);
  EXPECT_EQ(result.match.outcome, Outcome::kRejected);
  EXPECT_EQ(result.termination, Termination::kInsufficientSupport);
  EXPECT_EQ(result.match.diagnostics.correspondence_count, reference.size());
  EXPECT_EQ(result.match.diagnostics.inlier_fraction, 0.5);
  ASSERT_TRUE(result.match.diagnostics.score);
  EXPECT_GT(*result.match.diagnostics.score, 0.0);
  EXPECT_LT(*result.match.diagnostics.score, 0.25);
}

TEST(Ndt2dScanMatcher, RejectsWeakDirectionOfCleanAndNoisyCorridors) {
  const Ndt2dScanMatcher matcher;
  const auto walls = MakeSyntheticScene<double>(SyntheticScene::kDenseCorridor);
  const auto clean = matcher.MatchWithDiagnostics(walls, walls, SE2d{});
  EXPECT_EQ(clean.match.outcome, Outcome::kDegenerate);
  ASSERT_TRUE(clean.translation_geometry_ratio);
  EXPECT_NEAR(*clean.translation_geometry_ratio, 0.0, 1e-12);

  const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";
  const auto read_scan = [&fixtures](const char* name) {
    const auto path = fixtures / name;
    std::ifstream input(path);
    EXPECT_TRUE(input.is_open()) << path;
    std::vector<Vector2d> points;
    for (double x, y; input >> x >> y;) {
      points.emplace_back(x, y);
    }
    return points;
  };
  const auto reference = read_scan("range-101-corridor-ref.xy");
  const auto target = read_scan("range-101-corridor-target.xy");
  ASSERT_EQ(reference.size(), 322U);
  ASSERT_EQ(target.size(), 322U);

  const SE2d guess(SO2d{}, Vector2d(0.1, 0.0));
  const auto noisy = matcher.MatchWithDiagnostics(reference, target, guess);
  EXPECT_EQ(noisy.match.outcome, Outcome::kDegenerate);
  EXPECT_EQ(noisy.termination, Termination::kConverged);
  ASSERT_TRUE(noisy.translation_geometry_ratio);
  ASSERT_TRUE(noisy.match.diagnostics.inlier_fraction);
  EXPECT_LT(*noisy.translation_geometry_ratio, 0.06);
  EXPECT_GT(*noisy.match.diagnostics.inlier_fraction, 0.4);
}

TEST(Ndt2dScanMatcher, RetainsBestCandidateAtIterationLimit) {
  const auto room = MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  const SE2d guess(SO2d(0.02), Vector2d(0.04, -0.04));
  Ndt2dScanMatcherConfiguration config;
  config.max_iterations = 1;
  const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(room, room, guess);
  EXPECT_EQ(result.match.outcome, Outcome::kNoConvergence);
  EXPECT_EQ(result.termination, Termination::kIterationLimit);
  EXPECT_EQ(result.match.diagnostics.iteration_count, 1U);
  ASSERT_TRUE(result.match.reference_T_target);
  EXPECT_LT(result.match.reference_T_target->log().norm(), guess.log().norm());
}

TEST(Ndt2dScanMatcher, RejectsSparseAndCollapsedReferenceModels) {
  const auto sparse = MakeSyntheticScene<double>(SyntheticScene::kSparseNonCollinear);
  const auto collapsed = std::vector<Vector2d>(12, Vector2d::Zero());
  const Ndt2dScanMatcher matcher;
  for (const auto* reference : {&sparse, &collapsed}) {
    const auto result = matcher.MatchWithDiagnostics(*reference, *reference, SE2d{});
    EXPECT_EQ(result.match.outcome, Outcome::kRejected);
    EXPECT_EQ(result.termination, Termination::kEmptyReferenceModel);
    EXPECT_EQ(result.populated_cell_count, 0U);
    EXPECT_FALSE(result.match.reference_T_target);
  }
}

TEST(Ndt2dScanMatcher, ValidatesScansGuessAndConfiguration) {
  const auto room = MakeSyntheticScene<float>(SyntheticScene::kDenseRoom);
  const Ndt2dScanMatcher_<float> matcher;
  EXPECT_EQ(matcher.MatchWithDiagnostics({}, room, SE2f{}).termination, Termination::kEmptyScan);
  const auto bad_guess = SE2f(SO2f{}, Vector2<float>(std::numeric_limits<float>::infinity(), 0.0F));
  EXPECT_EQ(matcher.MatchWithDiagnostics(room, room, bad_guess).termination, Termination::kInvalidInitialGuess);

  auto invalid = room;
  invalid.front().x() = std::numeric_limits<float>::quiet_NaN();
  for (const bool invalid_reference : {true, false}) {
    const auto result = invalid_reference ? matcher.MatchWithDiagnostics(invalid, room, SE2f{})
                                          : matcher.MatchWithDiagnostics(room, invalid, SE2f{});
    EXPECT_EQ(result.match.outcome, Outcome::kInvalidInput);
    EXPECT_EQ(result.termination, Termination::kInvalidCoordinates);
    EXPECT_FALSE(result.match.reference_T_target);
  }

  Ndt2dScanMatcherConfiguration_<float> config;
  config.max_points = 6;
  EXPECT_EQ(
      Ndt2dScanMatcher_<float>(config).MatchWithDiagnostics(room, room, SE2f{}).termination, Termination::kPointLimit);
  config.cell_size_m = 0.0F;
  EXPECT_THROW((Ndt2dScanMatcher_<float>{config}), std::runtime_error);
}

}  // namespace
