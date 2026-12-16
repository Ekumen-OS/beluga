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

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <limits>

#include <gtest/gtest.h>

#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>
#include <beluga_estimation/experimental/scan_match_constraint.hpp>
#include <beluga_estimation/synthetic_scan_pair.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace {
// NOLINTBEGIN(bugprone-unchecked-optional-access)
// NOLINTNEXTLINE(google-build-using-namespace)
using namespace beluga_estimation;
// NOLINTNEXTLINE(google-build-using-namespace)
using namespace beluga_estimation::experimental;
using beluga_estimation::testing::SyntheticScene;
using Outcome = PlanarScanMatchOutcome;

TEST(PointToLineScanMatcher, KnownTransformsAndRepeatability) {
  PointToLineScanMatcherConfiguration config;
  config.translation_tolerance = 1e-7;
  config.rotation_tolerance = 1e-7;
  const PointToLineScanMatcher matcher{config};
  RandomNumberGenerator generator(42);
  for (const auto angle : {0.0, 0.15, 3.13, -3.13}) {
    const SE2d truth(SO2d(angle), Vector2d(0.2, -0.1));
    const auto scans =
        beluga_estimation::testing::MakeSyntheticScanPair<double>(SyntheticScene::kDenseRoom, truth, generator);
    const SE2d guess = truth * SE2d(SO2d(0.05), Vector2d(0.1, -0.05));
    const auto result = matcher.Match(scans.reference, scans.target, guess);
    ASSERT_EQ(result.outcome, Outcome::kConverged);
    ASSERT_TRUE(result.reference_T_target);
    EXPECT_LT((truth.inverse() * *result.reference_T_target).log().norm(), 1e-5);
    const auto repeated = matcher.Match(scans.reference, scans.target, guess);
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
  const auto alignment = PointToLineScanMatcher{}.MatchWithDiagnostics(corridor.reference, corridor.target, SE2d{});
  EXPECT_EQ(alignment.match.outcome, Outcome::kDegenerate);
  EXPECT_EQ(alignment.termination, PointToLineTermination::kDegenerate);
  ASSERT_TRUE(alignment.geometry);
  EXPECT_NEAR(alignment.geometry->eigenvalue_ratio, 0.0, 1e-10);
  EXPECT_NEAR(std::abs(alignment.geometry->eigenvectors(0, 0)), 1.0, 1e-10);
  const std::vector<Vector2d> collapsed(8, Vector2d::Zero());
  EXPECT_EQ(PointToLineScanMatcher{}.Match(collapsed, collapsed, SE2d{}).outcome, Outcome::kRejected);
  const std::vector<Vector2d> sparse{{0, 0}, {1, 0}, {0, 1}};
  EXPECT_EQ(PointToLineScanMatcher{}.Match(sparse, sparse, SE2d{}).outcome, Outcome::kRejected);
  const auto room = beluga_estimation::testing::MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  EXPECT_EQ(PointToLineScanMatcher{}.Match(room, room, SE2d(SO2d{}, Vector2d(50, 0))).outcome, Outcome::kRejected);
}

TEST(PointToLineScanMatcher, RejectsNoisyCorridorWithoutVisibleEnds) {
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

  // Seed 101, with 15 mm standard deviation in range and no visible end walls.
  const auto reference = read_scan("range-101-corridor-ref.xy");
  const auto target = read_scan("range-101-corridor-target.xy");
  ASSERT_EQ(reference.size(), 322U);
  ASSERT_EQ(target.size(), 322U);

  const SE2d guess(SO2d{}, Vector2d(0.1, 0.0));
  const auto candidate = PointToLineScanMatcher{}.MatchWithDiagnostics(reference, target, guess);
  ASSERT_TRUE(candidate.match.reference_T_target);
  const Vector2d truth_translation(0.18, 0.04);
  const auto& pose = *candidate.match.reference_T_target;
  EXPECT_EQ(candidate.match.outcome, Outcome::kDegenerate)
      << "Noisy corridor match has translation error " << (pose.translation() - truth_translation).norm() << " m";
}

TEST(PointToLineScanMatcher, AcceptsDistributedSupportFromCleanAngledWalls) {
  std::vector<Vector2d> walls;
  constexpr std::size_t points_per_wall = 81;
  const double angle = 45.0 * M_PI / 180.0;
  for (std::size_t index = 0; index < points_per_wall; ++index) {
    const double radius = 0.5 + 4.0 * static_cast<double>(index) / (points_per_wall - 1);
    walls.emplace_back(radius, 0.0);
    walls.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
  }

  const auto candidate = PointToLineScanMatcher{}.MatchWithDiagnostics(walls, walls, SE2d{});
  ASSERT_TRUE(candidate.geometry);
  ASSERT_EQ(candidate.match.outcome, Outcome::kConverged);
  ASSERT_TRUE(candidate.geometry->weak_translation_reference_count);
  ASSERT_TRUE(candidate.geometry->weak_translation_support);
  ASSERT_TRUE(candidate.geometry->weak_translation_information_ratio);
  EXPECT_EQ(*candidate.geometry->weak_translation_reference_count, 0U);
  EXPECT_GT(*candidate.geometry->weak_translation_support, 3.0);
  EXPECT_GT(*candidate.geometry->weak_translation_information_ratio, 0.06);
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
  invalid.translation().x() = 0.0;
  invalid.data()[0] = 0.5;
  invalid.data()[1] = 0.0;
  const auto malformed_rotation = PointToLineScanMatcher{}.MatchWithDiagnostics(room, room, invalid);
  EXPECT_EQ(malformed_rotation.match.outcome, Outcome::kInvalidInput);
  EXPECT_EQ(malformed_rotation.termination, PointToLineTermination::kInvalidInitialGuess);
  room[0].x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(PointToLineScanMatcher{}.Match(room, room, SE2d{}).reference_T_target);
  config.max_iterations = 0;
  EXPECT_THROW(PointToLineScanMatcher{config}, std::runtime_error);
  config.max_iterations = 1;
  config.normal_radius = -1;
  EXPECT_THROW(PointToLineScanMatcher{config}, std::runtime_error);
  config.normal_radius = 0.4;
  config.rotation_scale_m = 0;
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
  const auto candidate = PointToLineScanMatcher{config}.MatchWithDiagnostics(noisy.reference, noisy.target, truth);
  EXPECT_EQ(candidate.match.outcome, Outcome::kRejected);
  EXPECT_EQ(candidate.termination, PointToLineTermination::kHighResidual);
}

TEST(PointToLineScanMatcher, FloatAndOverflowingGate) {
  auto room = beluga_estimation::testing::MakeSyntheticScene<float>(SyntheticScene::kDenseRoom);
  std::rotate(room.begin(), room.begin() + 10, room.end());
  const auto result = PointToLineScanMatcher_<float>{}.Match(room, room, SE2<float>{});
  EXPECT_EQ(result.outcome, Outcome::kConverged);
  PointToLineScanMatcherConfiguration_<float> config;
  config.max_correspondence_distance = 1e20F;
  EXPECT_THROW(PointToLineScanMatcher_<float>{config}, std::runtime_error);
}

TEST(ScanMatchConstraint, DbTopologyExtrinsicsAndResidual) {
  RandomNumberGenerator generator(42);
  const SE2d world_t_i(SO2d(0.7), Vector2d(2, -1));
  const SE2d i_t_j(SO2d(0.12), Vector2d(0.2, -0.1));
  const SE2d body_t_sensor(SO2d(0.4), Vector2d(0.3, 0.1));
  const auto sensor_scans = beluga_estimation::testing::MakeSyntheticScanPair<double>(
      SyntheticScene::kDenseRoom, body_t_sensor.inverse() * i_t_j * body_t_sensor, generator);
  auto scans = sensor_scans;
  for (auto& point : scans.reference) {
    point = body_t_sensor * point;
  }
  for (auto& point : scans.target) {
    point = body_t_sensor * point;
  }
  const auto result = PointToLineScanMatcher{}.MatchWithDiagnostics(scans.reference, scans.target, i_t_j);
  ASSERT_EQ(result.match.outcome, Outcome::kConverged);
  const Identifier first{"pose", TimePoint(std::chrono::seconds(1))};
  const Identifier second{"pose", TimePoint(std::chrono::seconds(2))};
  const Identifier factor{"scan_match", second.timestamp};
  Matrix3d covariance = Matrix3d::Identity() * 0.01;
  covariance(0, 1) = covariance(1, 0) = 0.002;
  ASSERT_TRUE(result.match.reference_T_target);
  const AcceptedScanMeasurement measurement{*result.match.reference_T_target, covariance};
  const auto created = MakeScanMatchConstraint(measurement, factor, first, second);
  ASSERT_TRUE(created);
  const auto& constraint = *created;
  EXPECT_EQ(constraint->ConditioningVariables()[0], first);
  EXPECT_EQ(constraint->DependentVariables()[0], second);
  Vector3d residual;
  const SE2d world_t_j = world_t_i * i_t_j;
  constraint->CalcResidual(world_t_j, world_t_i, residual);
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

TEST(PointToLineScanMatcher, ReportsTheFinalObjectiveAndUnusedPoints) {
  auto reference = beluga_estimation::testing::MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  auto target = reference;
  reference.emplace_back(25, 25);
  target.emplace_back(25, 25);    // Isolated reference point has no valid PCA normal.
  target.emplace_back(50, 50);    // No reference point within the distance gate.
  target.emplace_back(0, -2.85);  // In range but above the Huber cutoff.
  PointToLineScanMatcherConfiguration config;
  config.rotation_scale_m = 2.0;
  const auto candidate = PointToLineScanMatcher{config}.MatchWithDiagnostics(reference, target, SE2d{});
  ASSERT_EQ(candidate.match.outcome, Outcome::kConverged);
  ASSERT_TRUE(candidate.geometry);
  ASSERT_TRUE(candidate.match.reference_T_target);
  ASSERT_TRUE(candidate.final_update_translation_m);
  ASSERT_TRUE(candidate.final_update_rotation_rad);
  EXPECT_LE(*candidate.final_update_translation_m, config.translation_tolerance);
  EXPECT_LE(*candidate.final_update_rotation_rad, config.rotation_tolerance);
  ASSERT_EQ(candidate.correspondences.size(), target.size());
  EXPECT_EQ(candidate.correspondences[target.size() - 3].status, PointToLineAssociation::kInvalidNormal);
  EXPECT_EQ(candidate.correspondences[target.size() - 2].status, PointToLineAssociation::kOutsideDistanceGate);
  EXPECT_FALSE(candidate.correspondences[target.size() - 2].distance_m);
  ASSERT_TRUE(candidate.correspondences.back().weight);
  EXPECT_LT(*candidate.correspondences.back().weight, 1.0);

  std::size_t count = 0;
  double sum_squared = 0.0;
  Matrix3d normal_matrix = Matrix3d::Zero();
  const auto& pose = *candidate.match.reference_T_target;
  for (std::size_t index = 0; index < candidate.correspondences.size(); ++index) {
    const auto& point = candidate.correspondences[index];
    if (point.status != PointToLineAssociation::kUsed) {
      EXPECT_FALSE(point.weight);
      continue;
    }
    ASSERT_TRUE(
        point.reference_index && point.reference_normal && point.distance_m && point.residual_m && point.weight);
    const Vector2d displacement = pose * target[index] - reference[*point.reference_index];
    EXPECT_NEAR(displacement.norm(), *point.distance_m, 1e-10);
    EXPECT_NEAR(point.reference_normal->dot(displacement), *point.residual_m, 1e-10);
    const Vector2d normal_in_target = pose.so2().inverse() * *point.reference_normal;
    const Vector3d jacobian(
        normal_in_target.x(), normal_in_target.y(),
        -normal_in_target.x() * target[index].y() + normal_in_target.y() * target[index].x());
    normal_matrix.noalias() += *point.weight * jacobian * jacobian.transpose();
    sum_squared += *point.residual_m * *point.residual_m;
    ++count;
  }
  EXPECT_EQ(candidate.match.diagnostics.correspondence_count, count);
  ASSERT_TRUE(candidate.match.diagnostics.score);
  EXPECT_NEAR(*candidate.match.diagnostics.score, std::sqrt(sum_squared / static_cast<double>(count)), 1e-10);
  EXPECT_TRUE(candidate.geometry->normal_matrix.isApprox(normal_matrix));
  EXPECT_DOUBLE_EQ(candidate.geometry->rotation_scale_m, 2.0);
  const Vector3d scale(1.0, 1.0, 0.5);
  const auto& vectors = candidate.geometry->eigenvectors;
  EXPECT_TRUE((vectors * candidate.geometry->eigenvalues.asDiagonal() * vectors.transpose())
                  .isApprox(scale.asDiagonal() * normal_matrix * scale.asDiagonal()));
}

TEST(PointToLineScanMatcher, RepeatedGeometryCanConvergeToWrongMode) {
  const auto target = beluga_estimation::testing::MakeSyntheticScene<double>(SyntheticScene::kDenseRoom);
  auto reference = target;
  const SE2d wrong(SO2d{}, Vector2d(12, 0));
  for (const auto& point : target) {
    reference.push_back(wrong * point);
  }

  const auto alias = PointToLineScanMatcher{}.MatchWithDiagnostics(reference, target, wrong);
  const auto correct = PointToLineScanMatcher{}.MatchWithDiagnostics(reference, target, SE2d{});
  for (const auto* candidate : {&alias, &correct}) {
    ASSERT_EQ(candidate->match.outcome, Outcome::kConverged);
    ASSERT_TRUE(candidate->match.diagnostics.score);
    EXPECT_LT(*candidate->match.diagnostics.score, 1e-10);
  }
  ASSERT_TRUE(alias.match.reference_T_target);
  EXPECT_NEAR(alias.match.reference_T_target->translation().norm(), 12.0, 1e-10);
}

TEST(ScanMatchConstraint, RejectsInvalidAcceptedMeasurements) {
  const Identifier first{"first"};
  const Identifier second{"second"};
  const Identifier factor{"match"};
  AcceptedScanMeasurement measurement{SE2d{}, Matrix3d::Identity()};
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, first));
  measurement.covariance(0, 0) = -1;
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
  measurement.covariance.setZero();
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
  measurement.covariance(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
  measurement.covariance.setIdentity();
  measurement.covariance(0, 1) = 0.1;
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
  measurement.covariance.setIdentity();
  measurement.reference_T_target.translation().x() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
  measurement.reference_T_target = SE2d{};
  measurement.reference_T_target.data()[0] = 0.5;
  measurement.reference_T_target.data()[1] = 0.0;
  EXPECT_FALSE(MakeScanMatchConstraint(measurement, factor, first, second));
}

// NOLINTEND(bugprone-unchecked-optional-access)
}  // namespace
