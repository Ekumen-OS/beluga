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

#include <limits>

#include <gtest/gtest.h>

#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>
#include <beluga_estimation/experimental/scan_match_constraint.hpp>
#include <beluga_estimation/synthetic_scan_pair.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace {
using namespace beluga_estimation;
using namespace beluga_estimation::experimental;
using beluga_estimation::testing::SyntheticScene;
using Outcome = PlanarScanMatchOutcome;

TEST(PointToLineScanMatcher, KnownTransformsAndRepeatability) {
  RandomNumberGenerator generator(42);
  for (const auto angle : {0.0, 0.15, 3.13, -3.13}) {
    const SE2d truth(SO2d(angle), Vector2d(0.2, -0.1));
    const auto scans =
        beluga_estimation::testing::MakeSyntheticScanPair<double>(SyntheticScene::kDenseRoom, truth, generator);
    const SE2d guess = truth * SE2d(SO2d(0.05), Vector2d(0.1, -0.05));
    const auto result = PointToLineScanMatcher{}.Match(scans.reference, scans.target, guess);
    ASSERT_EQ(result.outcome, Outcome::kConverged);
    ASSERT_TRUE(result.reference_T_target);
    EXPECT_LT((truth.inverse() * *result.reference_T_target).log().norm(), 1e-5);
    const auto repeated = PointToLineScanMatcher{}.Match(scans.reference, scans.target, guess);
    EXPECT_TRUE(repeated.reference_T_target->matrix().isApprox(result.reference_T_target->matrix(), 1e-12));
  }
}

TEST(PointToLineScanMatcher, NoiseMissingReturnsAndOutliers) {
  RandomNumberGenerator generator(42);
  const SE2d truth(SO2d(0.1), Vector2d(0.2, -0.1));
  const auto scans = beluga_estimation::testing::MakeSyntheticScanPair<double>(
      SyntheticScene::kDenseRoom, truth, generator, {0.8, 0.005, 2, 2});
  const auto result = PointToLineScanMatcher{}.Match(scans.reference, scans.target, SE2d{});
  ASSERT_EQ(result.outcome, Outcome::kConverged);
  EXPECT_LT((truth.inverse() * *result.reference_T_target).log().norm(), 0.03);
}

TEST(PointToLineScanMatcher, RejectsCorridorAndUnsupportedGeometry) {
  RandomNumberGenerator generator(42);
  const auto corridor =
      beluga_estimation::testing::MakeSyntheticScanPair<double>(SyntheticScene::kDenseCorridor, SE2d{}, generator);
  EXPECT_EQ(PointToLineScanMatcher{}.Match(corridor.reference, corridor.target, SE2d{}).outcome, Outcome::kDegenerate);
  const std::vector<Vector2d> collapsed(8, Vector2d::Zero());
  EXPECT_EQ(PointToLineScanMatcher{}.Match(collapsed, collapsed, SE2d{}).outcome, Outcome::kRejected);
  const std::vector<Vector2d> sparse{{0, 0}, {1, 0}, {0, 1}};
  EXPECT_EQ(PointToLineScanMatcher{}.Match(sparse, sparse, SE2d{}).outcome, Outcome::kRejected);
  const auto room = beluga_estimation::testing::MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  EXPECT_EQ(PointToLineScanMatcher{}.Match(room, room, SE2d(SO2d{}, Vector2d(50, 0))).outcome, Outcome::kRejected);
}

TEST(PointToLineScanMatcher, InvalidInputAndConfiguration) {
  auto room = beluga_estimation::testing::MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  EXPECT_EQ(PointToLineScanMatcher{}.Match({}, room, SE2d{}).outcome, Outcome::kInvalidInput);
  PointToLineScanMatcherConfiguration config;
  config.max_points = 6;
  EXPECT_EQ(PointToLineScanMatcher{config}.Match(room, room, SE2d{}).outcome, Outcome::kInvalidInput);
  SE2d invalid;
  invalid.translation().x() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(PointToLineScanMatcher{}.Match(room, room, invalid).reference_T_target);
  room[0].x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(PointToLineScanMatcher{}.Match(room, room, SE2d{}).reference_T_target);
  config.max_iterations = 0;
  EXPECT_THROW(PointToLineScanMatcher{config}, std::runtime_error);
  config.max_iterations = 1;
  config.normal_radius = -1;
  EXPECT_THROW(PointToLineScanMatcher{config}, std::runtime_error);
  config.normal_radius = 0.4;
  config.min_inlier_fraction = 1.1;
  EXPECT_THROW(PointToLineScanMatcher{config}, std::runtime_error);
}

TEST(PointToLineScanMatcher, IterationLimitAndFinalResidualGate) {
  RandomNumberGenerator generator(42);
  const SE2d truth(SO2d(0.15), Vector2d(0.2, -0.1));
  const auto scans =
      beluga_estimation::testing::MakeSyntheticScanPair<double>(SyntheticScene::kDenseRoom, truth, generator);
  PointToLineScanMatcherConfiguration config;
  config.max_iterations = 1;
  const auto limited = PointToLineScanMatcher{config}.Match(scans.reference, scans.target, SE2d{});
  EXPECT_EQ(limited.outcome, Outcome::kNoConvergence);
  EXPECT_EQ(limited.diagnostics.iteration_count, 1U);
  config.max_iterations = 40;
  config.translation_tolerance = 1e-4;
  config.rotation_tolerance = 1e-4;
  config.max_rmse = 1e-6;
  const auto noisy = beluga_estimation::testing::MakeSyntheticScanPair<double>(
      SyntheticScene::kDenseRoom, truth, generator, {1.0, 0.01});
  EXPECT_EQ(PointToLineScanMatcher{config}.Match(noisy.reference, noisy.target, truth).outcome, Outcome::kRejected);
}

TEST(PointToLineScanMatcher, FloatAndNumericalOverflow) {
  auto room = beluga_estimation::testing::MakeSyntheticScene<float>(SyntheticScene::kDenseRoom);
  std::rotate(room.begin(), room.begin() + 10, room.end());
  const auto result = PointToLineScanMatcher_<float>{}.Match(room, room, SE2<float>{});
  EXPECT_EQ(result.outcome, Outcome::kConverged);
  PointToLineScanMatcherConfiguration_<float> config;
  config.max_correspondence_distance = 1e20F;
  const SE2<float> huge(SO2<float>{}, Vector2<float>(1e19F, 1e19F));
  const auto failed = PointToLineScanMatcher_<float>{config}.Match(room, room, huge);
  EXPECT_EQ(failed.outcome, Outcome::kNumericalFailure);
  EXPECT_FALSE(failed.reference_T_target);
}

TEST(ScanMatchConstraint, DbTopologyExtrinsicsAndResidual) {
  RandomNumberGenerator generator(42);
  const SE2d world_T_i(SO2d(0.7), Vector2d(2, -1));
  const SE2d i_T_j(SO2d(0.12), Vector2d(0.2, -0.1));
  const SE2d body_T_sensor(SO2d(0.4), Vector2d(0.3, 0.1));
  const auto sensor_scans = beluga_estimation::testing::MakeSyntheticScanPair<double>(
      SyntheticScene::kDenseRoom, body_T_sensor.inverse() * i_T_j * body_T_sensor, generator);
  auto scans = sensor_scans;
  for (auto& point : scans.reference) {
    point = body_T_sensor * point;
  }
  for (auto& point : scans.target) {
    point = body_T_sensor * point;
  }
  const auto result = PointToLineScanMatcher{}.Match(scans.reference, scans.target, i_T_j);
  ASSERT_EQ(result.outcome, Outcome::kConverged);
  const Identifier first{"pose", TimePoint(std::chrono::seconds(1))};
  const Identifier second{"pose", TimePoint(std::chrono::seconds(2))};
  const Identifier factor{"scan_match", second.timestamp};
  Matrix3d covariance = Matrix3d::Identity() * 0.01;
  covariance(0, 1) = covariance(1, 0) = 0.002;
  const auto constraint = MakeScanMatchConstraint(result, covariance, factor, first, second);
  ASSERT_TRUE(constraint);
  EXPECT_EQ(constraint->ConditioningVariables()[0], first);
  EXPECT_EQ(constraint->DependentVariables()[0], second);
  Vector3d residual;
  const SE2d world_T_j = world_T_i * i_T_j;
  constraint->CalcResidual(world_T_j, world_T_i, residual);
  EXPECT_LT(residual.norm(), 1e-5);
  Matrix3d actual;
  constraint->CalcCovariance(actual);
  EXPECT_TRUE(actual.isApprox(covariance));
  DynamicBayesianNetwork network;
  ASSERT_TRUE(network.Add(std::make_shared<SE2Variable>(first)));
  ASSERT_TRUE(network.Add(std::make_shared<SE2Variable>(second)));
  EXPECT_TRUE(network.Add(constraint));
  EXPECT_FALSE(network.Add(constraint));
}

TEST(ScanMatchConstraint, RejectsFailedResultsAndInvalidMeasurements) {
  const Identifier first{"first"}, second{"second"}, factor{"match"};
  const Matrix3d covariance = Matrix3d::Identity();
  PlanarScanMatchResult result;
  for (const auto outcome :
       {Outcome::kInvalidInput, Outcome::kNoConvergence, Outcome::kRejected, Outcome::kDegenerate,
        Outcome::kNumericalFailure}) {
    result.outcome = outcome;
    EXPECT_FALSE(MakeScanMatchConstraint(result, covariance, factor, first, second));
  }
  result.outcome = Outcome::kConverged;
  EXPECT_THROW(MakeScanMatchConstraint(result, covariance, factor, first, second), std::runtime_error);
  result.reference_T_target = SE2d{};
  EXPECT_THROW(MakeScanMatchConstraint(result, covariance, factor, first, first), std::runtime_error);
  Matrix3d bad = covariance;
  bad(0, 0) = -1;
  EXPECT_THROW(MakeScanMatchConstraint(result, bad, factor, first, second), std::runtime_error);
  bad.setZero();
  EXPECT_THROW(MakeScanMatchConstraint(result, bad, factor, first, second), std::runtime_error);
  bad(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(MakeScanMatchConstraint(result, bad, factor, first, second), std::runtime_error);
  bad = covariance;
  bad(0, 1) = 0.1;
  EXPECT_THROW(MakeScanMatchConstraint(result, bad, factor, first, second), std::runtime_error);
}
}  // namespace
