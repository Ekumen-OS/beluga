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
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <beluga_slam/slam_frontend.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_prior_constraint.hpp>
#include <beluga_estimation/middleware/middleware_interface.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

#include "../src/insert_pose_then_factor.hpp"
#include "../src/slam_scan_covariance.hpp"

namespace {

using namespace beluga_estimation;
using namespace beluga_slam;
using namespace std::chrono_literals;
using ::testing::NiceMock;
using Decision = SlamFrontend::Decision;
using Outcome = experimental::PlanarScanMatchOutcome;
using Role = SlamFrontend::Role;

SE2d Pose(double x, double y = 0, double yaw = 0) {
  return SE2d{SO2d(yaw), Vector2d{x, y}};
}

std::vector<Vector2d> SampleRoomWalls() {
  const std::vector<Vector2d> corners{{-4, -3}, {3, -3}, {3, 2}, {1, 2}, {1, 1}, {-4, 1}};
  std::vector<Vector2d> points;
  for (std::size_t edge = 0; edge < corners.size(); ++edge) {
    const Vector2d delta = corners[(edge + 1) % corners.size()] - corners[edge];
    const int count = static_cast<int>(std::round(delta.norm() * 10.0));
    for (int index = 0; index < count; ++index) {
      points.push_back(corners[edge] + delta * (static_cast<double>(index) / count));
    }
  }
  return points;
}

SlamScan Scan(
    const std::vector<Vector2d>& scene,
    const SE2d& world_T_body,
    TimePoint stamp,
    const SE2d& body_T_sensor = SE2d{}) {
  SlamScan scan{stamp, "lidar", "base", body_T_sensor, {}, true, std::nullopt};
  const auto sensor_T_world = (world_T_body * body_T_sensor).inverse();
  scan.beams.reserve(scene.size());
  for (const auto& point : scene) {
    const Vector2d local = sensor_T_world * point;
    scan.beams.push_back({local.norm(), std::atan2(local.y(), local.x())});
  }
  return scan;
}

SlamFrontend::Configuration Config() {
  SlamFrontend::Configuration config;
  config.sensor_frame = "lidar";
  config.body_frame = "base";
  config.anchor_covariance = 1e-4 * Matrix3d::Identity();
  config.noise = SlamFrontend::RangeModel{0.015, 0.002, "synthetic test"};
  return config;
}

class TestClock final : public ClockInterface {
 public:
  TimePoint Now() const override { return time_; }
  void SetTime(TimePoint time) { time_ = time; }

 private:
  TimePoint time_{};
};

class MockTransform : public TransformInterface {
 public:
  MOCK_METHOD(
      std::optional<SE3d>,
      LookupTransform,
      (std::string_view, std::string_view, TimePoint, std::optional<std::chrono::nanoseconds>),
      (const, override));
  MOCK_METHOD(void, BroadcastTransform, (std::string_view, std::string_view, TimePoint, const SE3d&), (override));
};

class TestLogger final : public LoggerInterface {
 public:
  void Log(LogLevel, std::string_view) override {}
};

class MockMiddleware : public MiddlewareInterface {
 public:
  explicit MockMiddleware(TestClock& clock) : clock_(clock) {}

  std::string_view GetBackendName() const override { return "test"; }
  void* GetBackendObject() override { return nullptr; }
  ParametersInterface* GetParametersInterface() override { return nullptr; }
  TopicsInterface* GetTopicsInterface() override { return nullptr; }
  ClockInterface* GetClockInterface() override { return &clock_; }
  TransformInterface* GetTransformInterface() override { return &transform; }
  LoggerInterface* GetLoggerInterface() override { return &logger_; }
  MOCK_METHOD(std::unique_ptr<RateInterface>, CreateRate, (double), (override));

  NiceMock<MockTransform> transform;

 private:
  TestClock& clock_;
  TestLogger logger_;
};

class SlamFrontendTest : public ::testing::Test {
 protected:
  std::shared_ptr<SlamFrontend> Make(const SlamFrontend::Configuration& config = Config()) {
    return std::make_shared<SlamFrontend>(middleware, config);
  }

  Result Feed(SlamFrontend& frontend, const SE2d& pose, TimePoint stamp, const SE2d& extrinsic = SE2d{}) {
    clock.SetTime(stamp);
    EXPECT_EQ(frontend.Submit(Scan(room, pose, stamp, extrinsic)), Decision::kQueued);
    return frontend.Execute(context, ComputeBudget::Unlimited());
  }

  TestClock clock;
  std::shared_ptr<MockMiddleware> middleware = std::make_shared<NiceMock<MockMiddleware>>(clock);
  Context context;
  const std::vector<Vector2d> room = SampleRoomWalls();
};

TEST(SlamScanCovariance, RightPerturbationAndPolarDerivativesMatchFiniteDifferences) {
  constexpr double epsilon = 1e-6;
  const auto extrinsic = Pose(0.1, -0.2, 0.3);
  const auto match = Pose(0.2, 0.1, -0.2);
  const SlamBeam beam{3.2, 0.64};
  const Vector2d normal{0.6, 0.8};
  const auto point = [&](const SlamBeam& y) {
    return extrinsic * Vector2d{y.range_m * std::cos(y.bearing_rad), y.range_m * std::sin(y.bearing_rad)};
  };
  const Vector2d p = point(beam);
  const Vector2d local_normal = match.so2().inverse() * normal;
  const Vector3d jacobian = beluga_slam::detail::DifferentiateResidual(p, local_normal);
  const auto beam_jacobian = beluga_slam::detail::DifferentiateBeam(beam, extrinsic.so2());
  for (Eigen::Index i = 0; i < 3; ++i) {
    Vector3d delta = Vector3d::Zero();
    delta(i) = epsilon;
    const double plus = normal.dot(match * SE2d::exp(delta) * p);
    const double minus = normal.dot(match * SE2d::exp(-delta) * p);
    EXPECT_NEAR((plus - minus) / (2 * epsilon), jacobian(i), 1e-8);
  }
  const Vector2d radial =
      (point({beam.range_m + epsilon, beam.bearing_rad}) - point({beam.range_m - epsilon, beam.bearing_rad})) /
      (2 * epsilon);
  const Vector2d angular =
      (point({beam.range_m, beam.bearing_rad + epsilon}) - point({beam.range_m, beam.bearing_rad - epsilon})) /
      (2 * epsilon);
  EXPECT_TRUE(radial.isApprox(beam_jacobian.col(0), 1e-8));
  EXPECT_TRUE(angular.isApprox(beam_jacobian.col(1), 1e-8));
  EXPECT_NEAR(normal.dot(match.so2() * radial), local_normal.dot(beam_jacobian.col(0)), 1e-8);
  EXPECT_NEAR(-normal.dot(angular), -normal.dot(beam_jacobian.col(1)), 1e-8);
}

TEST(SlamScanCovariance, AnalyticDiagonalAndCorrelatedTerms) {
  const Vector3d jacobian{1, 1, 2};
  const Matrix3d normal = jacobian.array().square().matrix().asDiagonal();
  Matrix3d residual_variance = Vector3d{0.01, 0.04, 0.01}.asDiagonal();
  Matrix3d expected = Vector3d{0.01, 0.04, 0.0025}.asDiagonal();
  auto covariance =
      beluga_slam::detail::SolveMeasurementCovariance(normal, jacobian.asDiagonal() * residual_variance * jacobian.asDiagonal());
  ASSERT_TRUE(covariance);
  EXPECT_TRUE(covariance->isApprox(expected));
  residual_variance(0, 2) = residual_variance(2, 0) = 0.002;
  expected(0, 2) = expected(2, 0) = 0.001;
  covariance =
      beluga_slam::detail::SolveMeasurementCovariance(normal, jacobian.asDiagonal() * residual_variance * jacobian.asDiagonal());
  ASSERT_TRUE(covariance);
  EXPECT_TRUE(covariance->isApprox(expected));
  EXPECT_FALSE(beluga_slam::detail::SolveMeasurementCovariance(Matrix3d::Zero(), residual_variance));
}

TEST(SlamScanCovariance, ReusedReferenceBeamAddsCorrelatedSensitivity) {
  experimental::PointToLineScanMatch_<double> match;
  match.match.reference_T_target = SE2d{};
  experimental::PointToLineGeometry_<double> geometry{};
  geometry.normal_matrix = Matrix3d::Identity();
  match.geometry = geometry;
  SlamScan reference, target;
  reference.body_T_sensor = target.body_T_sensor = SE2d{};
  reference.beams = {{1, 0}, {1, 0}, {1, 1.5707963267948966}};
  target.beams = {{1, 0}, {1, 0}, {1, 1.5707963267948966}};
  const std::vector<Vector2d> target_points{{1, 0}, {1, 1}, {0, 1}};
  match.correspondences.resize(3);
  for (std::size_t i = 0; i < 3; ++i) {
    match.correspondences[i].status = experimental::PointToLineAssociation::kUsed;
    match.correspondences[i].reference_index = i;
    match.correspondences[i].reference_normal = i == 2 ? Vector2d{0, 1} : Vector2d{1, 0};
    match.correspondences[i].weight = 1.0;
  }
  const SlamFrontend::RangeModel noise{0.1, std::nullopt, "test"};
  auto independent = beluga_slam::detail::ScanMeasurementCovariance(reference, target, target_points, match, noise);
  match.correspondences[1].reference_index = 0;
  auto shared = beluga_slam::detail::ScanMeasurementCovariance(reference, target, target_points, match, noise);
  ASSERT_TRUE(independent && shared);
  EXPECT_NEAR((*shared)(0, 0) - (*independent)(0, 0), 0.02, 1e-12);
  EXPECT_NEAR((*shared)(0, 2) - (*independent)(0, 2), -0.01, 1e-12);
}

TEST_F(SlamFrontendTest, AnchorsThenInsertsRightTangentSequentialFactor) {
  auto frontend = Make();
  const auto t0 = TimePoint{};
  ASSERT_TRUE(Feed(*frontend, Pose(0), t0, Pose(0.14, 0.08, 0.1)));
  ASSERT_TRUE(Feed(*frontend, Pose(0.1, 0.04, 0.01), t0 + 1s, Pose(0.1, -0.03, -0.03)));
  ASSERT_TRUE(Feed(*frontend, Pose(0.18, 0.03, 0.01), t0 + 2s));

  const auto diagnostics = frontend->TakeDiagnostics();
  const auto first_edge = std::find_if(diagnostics.records.begin(), diagnostics.records.end(), [&](const auto& item) {
    return item.role == Role::kSequential && item.stamp == t0 + 1s;
  });
  ASSERT_NE(first_edge, diagnostics.records.end());
  ASSERT_EQ(first_edge->decision, Decision::kAccepted);
  ASSERT_TRUE(first_edge->covariance && first_edge->measurement);
  EXPECT_LT((Pose(0.1, 0.04, 0.01).inverse() * *first_edge->measurement).log().norm(), 0.005);
  EXPECT_NEAR(first_edge->reference_body_T_sensor->translation().x(), 0.14, 1e-12);
  EXPECT_GT(std::abs((*first_edge->covariance)(1, 2)), 1e-10);
  const auto factor = context.dbn.GetConstraint<SE2NormalPoseConstraint>({"slam_pose.relative.0", t0 + 1s});
  ASSERT_TRUE(factor && *factor);
  Matrix3d covariance;
  (*factor)->CalcCovariance(covariance);
  EXPECT_TRUE(covariance.isApprox(*first_edge->covariance));
}

TEST_F(SlamFrontendTest, InvalidExpiredDuplicateAndOverflowLeaveGraphUnchanged) {
  auto config = Config();
  config.queue_capacity = 1;
  config.keyframe_capacity = 2;
  auto frontend = Make(config);
  const auto t0 = TimePoint{};
  auto malformed = Scan(room, Pose(0), t0);
  malformed.body_T_sensor.reset();
  EXPECT_EQ(frontend->Submit(std::move(malformed)), Decision::kInvalidFrame);
  malformed = Scan(room, Pose(0), t0);
  malformed.body_T_sensor->data()[0] = 0.5;
  malformed.body_T_sensor->data()[1] = 0.0;
  EXPECT_EQ(frontend->Submit(std::move(malformed)), Decision::kInvalidFrame);
  malformed = Scan(room, Pose(0), t0);
  malformed.prediction = SlamMotionPrediction{t0, t0, Pose(0), "invalid transform"};
  malformed.prediction->reference_T_target.data()[0] = 0.5;
  malformed.prediction->reference_T_target.data()[1] = 0.0;
  EXPECT_EQ(frontend->Submit(std::move(malformed)), Decision::kInvalidScan);
  ASSERT_EQ(frontend->Submit(Scan(room, Pose(0), t0)), Decision::kQueued);
  EXPECT_EQ(frontend->Submit(Scan(room, Pose(0), t0)), Decision::kDuplicateScan);
  EXPECT_EQ(frontend->Submit(Scan(room, Pose(0), t0 - 1ms)), Decision::kOutOfOrderScan);
  EXPECT_EQ(frontend->Submit(Scan(room, Pose(0.05), t0 + 1s)), Decision::kQueueFull);
  clock.SetTime(t0 + 3s);
  EXPECT_FALSE(frontend->Execute(context, ComputeBudget::Unlimited()));
  EXPECT_FALSE(context.dbn.GetLatestVariable("slam_pose"));
  ASSERT_TRUE(Feed(*frontend, Pose(0), t0 + 4s));
  ASSERT_TRUE(Feed(*frontend, Pose(0.1), t0 + 5s));
  ASSERT_TRUE(frontend->Submit(Scan(room, Pose(0.2), t0 + 6s)) == Decision::kQueued);
  clock.SetTime(t0 + 6s);
  static_cast<void>(frontend->Execute(context, ComputeBudget::Unlimited()));
  EXPECT_FALSE(context.dbn.GetVariable({"slam_pose", t0 + 6s}));
  const auto records = frontend->TakeDiagnostics().records;
  EXPECT_TRUE(std::any_of(
      records.begin(), records.end(), [](const auto& item) { return item.decision == Decision::kCapacity; }));
}

TEST_F(SlamFrontendTest, ReportsDiagnosticOverflowAndResetsAfterDrain) {
  auto config = Config();
  config.diagnostic_capacity = 2;
  auto frontend = Make(config);
  const auto start = TimePoint{};

  for (const auto offset : {0ms, 1ms, 2ms}) {
    auto scan = Scan(room, Pose(0), start + offset);
    scan.body_T_sensor.reset();
    ASSERT_EQ(frontend->Submit(std::move(scan)), Decision::kInvalidFrame);
  }

  const auto diagnostics = frontend->TakeDiagnostics();
  EXPECT_EQ(diagnostics.dropped_records, 1U);
  ASSERT_EQ(diagnostics.records.size(), 2U);
  EXPECT_EQ(diagnostics.records[0].stamp, start + 1ms);
  EXPECT_EQ(diagnostics.records[1].stamp, start + 2ms);

  const auto drained = frontend->TakeDiagnostics();
  EXPECT_TRUE(drained.records.empty());
  EXPECT_EQ(drained.dropped_records, 0U);
}

TEST_F(SlamFrontendTest, MissingOrInvalidNoiseRejectsWithoutFallback) {
  for (const auto noise : {0.0, std::numeric_limits<double>::quiet_NaN()}) {
    Context run;
    auto config = Config();
    if (noise == 0.0) {
      config.noise.reset();
    } else {
      config.noise->range_stddev_m = noise;
    }
    auto frontend = Make(config);
    const auto t = TimePoint{};
    clock.SetTime(t);
    ASSERT_EQ(frontend->Submit(Scan(room, Pose(0), t)), Decision::kQueued);
    ASSERT_TRUE(frontend->Execute(run, ComputeBudget::Unlimited()));
    clock.SetTime(t + 1s);
    ASSERT_EQ(frontend->Submit(Scan(room, Pose(0.1), t + 1s)), Decision::kQueued);
    EXPECT_FALSE(frontend->Execute(run, ComputeBudget::Unlimited()));
    EXPECT_FALSE(run.dbn.GetVariable({"slam_pose", t + 1s}));
    const auto event = frontend->TakeDiagnostics().records.back();
    EXPECT_EQ(event.decision, Decision::kModelUnavailable);
    EXPECT_FALSE(event.covariance);
  }
}

TEST(SlamGraphInsertion, RollsBackNewPoseWhenFactorInsertionFails) {
  Context ctx;
  const auto reference = std::make_shared<SE2Variable>(Identifier{"slam_pose", TimePoint{}});
  const auto target = std::make_shared<SE2Variable>(Identifier{"slam_pose", TimePoint{} + 1s});
  ASSERT_TRUE(ctx.dbn.Add(reference));
  const auto result = beluga_slam::detail::InsertPoseThenFactor(ctx.dbn, target, [&]() -> Result {
    EXPECT_EQ(ctx.dbn.GetVariable(target->Id()), target);
    return Err(Error::kFailure, "injected factor insertion failure");
  });
  ASSERT_FALSE(result);
  EXPECT_FALSE(ctx.dbn.GetVariable(target->Id()));
  EXPECT_EQ(ctx.dbn.GetVariable(reference->Id()), reference);
}

TEST_F(SlamFrontendTest, ReportsDuplicateFactorBeforeChangingGraph) {
  auto frontend = Make();
  const auto t = TimePoint{};
  ASSERT_TRUE(Feed(*frontend, Pose(0), t));
  auto external = std::make_shared<SE2Variable>(Identifier{"other_track", t + 1s});
  ASSERT_TRUE(context.dbn.Add(external));
  const Identifier collision{"slam_pose.relative.0", t + 1s};
  auto edge = std::make_shared<SE2NormalPoseConstraint>(
      collision, external->Id(), external->Id(), SE2NormalDistribution(SE2d{}, Matrix3d::Identity()));
  ASSERT_TRUE(context.dbn.Add(edge));
  EXPECT_FALSE(Feed(*frontend, Pose(0.1), t + 1s));
  EXPECT_FALSE(context.dbn.GetVariable({"slam_pose", t + 1s}));
  EXPECT_EQ(context.dbn.GetConstraint(collision), edge);
  EXPECT_TRUE(Feed(*frontend, Pose(0.2), t + 2s));
}

TEST_F(SlamFrontendTest, FreshIndependentMotionContradictsAnAliasedMatch) {
  auto frontend = Make();
  const auto t = TimePoint{};
  ASSERT_TRUE(Feed(*frontend, Pose(0), t));
  auto alias = Scan(room, Pose(0.1), t + 1s);
  alias.prediction = SlamMotionPrediction{t, alias.stamp, Pose(15.1), "independent synthetic motion"};
  clock.SetTime(alias.stamp);
  ASSERT_EQ(frontend->Submit(alias), Decision::kQueued);
  EXPECT_FALSE(frontend->Execute(context, ComputeBudget::Unlimited()));
  const auto event = frontend->TakeDiagnostics().records.back();
  ASSERT_TRUE(event.outcome && event.match && event.match->score);
  EXPECT_EQ(*event.outcome, Outcome::kConverged);
  EXPECT_LT(*event.match->score, 0.001);
  EXPECT_EQ(event.decision, Decision::kPredictionDisagreement);
  EXPECT_FALSE(context.dbn.GetVariable({"slam_pose", alias.stamp}));

  alias.stamp = t + 3s;  // Stale motion evidence cannot veto a later scan.
  clock.SetTime(alias.stamp);
  ASSERT_EQ(frontend->Submit(std::move(alias)), Decision::kQueued);
  EXPECT_TRUE(frontend->Execute(context, ComputeBudget::Unlimited()));
}

TEST_F(SlamFrontendTest, RejectedSupportLeavesDatabaseTopologyUnchanged) {
  auto config = Config();
  config.min_target_spread_m = 100.0;
  auto frontend = Make(config);
  const auto t = TimePoint{};
  ASSERT_TRUE(Feed(*frontend, Pose(0), t));
  clock.SetTime(t + 1s);
  ASSERT_EQ(frontend->Submit(Scan(room, Pose(0.1), t + 1s)), Decision::kQueued);
  EXPECT_FALSE(frontend->Execute(context, ComputeBudget::Unlimited()));
  EXPECT_FALSE(context.dbn.GetVariable({"slam_pose", t + 1s}));
  EXPECT_FALSE(context.dbn.GetConstraint({"slam_pose.relative.0", t + 1s}));
  const auto event = frontend->TakeDiagnostics().records.back();
  EXPECT_EQ(event.outcome, Outcome::kConverged);
  EXPECT_EQ(event.decision, Decision::kPoorSupport);
}

}  // namespace
