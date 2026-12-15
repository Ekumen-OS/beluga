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

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <range/v3/iterator/operations.hpp>

#include <beluga_estimation/common/result.hpp>
#include <beluga_estimation/common/std_future.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_estimation/compute/budget.hpp>
#include <beluga_estimation/compute/operations/motion/se2_kinematic_state_connector.hpp>
#include <beluga_estimation/constraints/normal_constraint.hpp>
#include <beluga_estimation/constraints/se2_constant_velocity_kinematic_constraint.hpp>
#include <beluga_estimation/constraints/se2_pose_kinematic_constraint.hpp>
#include <beluga_estimation/constraints/se2_velocity_kinematic_constraint.hpp>
#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/distributions/normal_distribution.hpp>
#include <beluga_estimation/mocks/mock_middleware.hpp>
#include <beluga_estimation/variables/euclidean_variable.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace {

// NOLINTNEXTLINE(google-build-using-namespace)
using namespace beluga_estimation;

/// Name of the kinematic constraints (constant velocity or pose only) added by the connector.
constexpr std::string_view kKinematicConstraintName = "pose/kinematics";
/// Name of the velocity random-walk constraints added by the connector.
constexpr std::string_view kNormalConstraintName = "velocity/random_walk";
/// Process noise per second configured by the fixture for both covariances.
constexpr double kProcessNoisePerSecond = 0.01;

class SE2KinematicStateConnectorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    middleware_ = std::make_shared<beluga_estimation::MockMiddleware>();
    EXPECT_CALL(
        *(middleware_->parameters), DeclareParameter("pose_variable_name", testing::An<const ParameterValue&>()))
        .WillOnce(testing::Return(beluga_estimation::ParameterValue{"pose"}));
    EXPECT_CALL(
        *(middleware_->parameters), DeclareParameter("velocity_variable_name", testing::An<const ParameterValue&>()))
        .WillOnce(testing::Return(beluga_estimation::ParameterValue{"velocity"}));
    EXPECT_CALL(
        *(middleware_->parameters),
        DeclareParameter("pose_covariance_per_second", testing::An<const ParameterValue&>()))
        .WillOnce(testing::Return(
            beluga_estimation::ParameterValue{std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01}}));
    EXPECT_CALL(
        *(middleware_->parameters),
        DeclareParameter("velocity_covariance_per_second", testing::An<const ParameterValue&>()))
        .WillOnce(testing::Return(
            beluga_estimation::ParameterValue{std::vector<double>{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01}}));

    connector_ = std::make_unique<beluga_estimation::SE2KinematicStateConnector>(middleware_);

    ON_CALL(*middleware_->logger, Log(testing::_, testing::_)).WillByDefault(testing::Return());
    EXPECT_CALL(*middleware_->logger, Log(testing::_, testing::_)).Times(testing::AnyNumber());
  }

  Context context_;
  std::shared_ptr<beluga_estimation::MockMiddleware> middleware_;
  std::unique_ptr<beluga_estimation::SE2KinematicStateConnector> connector_;

  static TimePoint MakeTime(int seconds) { return TimePoint{std::chrono::seconds{seconds}}; }

  void AddPoseVariable(TimePoint t) {
    const Identifier id{"pose", t};
    ASSERT_TRUE(context_.dbn.Add<SE2Variable>(id));
  }

  void AddVelocityVariable(TimePoint t) { AddVelocityVariable(t, NDim<3>{}); }

  template <std::size_t N>
  void AddVelocityVariable(TimePoint t, NDim<N> ndim) {
    const Identifier id{"velocity", t};
    ASSERT_TRUE(context_.dbn.Add<EuclideanVariable>(id, ndim));
  }

  [[nodiscard]] std::size_t CountConstraints(std::string_view name) const {
    return static_cast<std::size_t>(ranges::distance(context_.dbn.GetConstraints(name)));
  }

  [[nodiscard]] std::size_t CountVariables(std::string_view name) const {
    return static_cast<std::size_t>(ranges::distance(context_.dbn.GetVariables(name)));
  }

  /// Expected process noise over a time step dt.
  static Matrix6d ExpectedProcessNoise(double dt) {
    const Matrix3d covariance = Matrix3d::Identity() * kProcessNoisePerSecond;
    // NOLINTNEXTLINE(readability-identifier-naming)
    Matrix6d Q;
    Q << covariance * dt + covariance * dt * dt * dt / 3.0, covariance * dt * dt / 2.0,  //
        covariance * dt * dt / 2.0, covariance * dt;
    return Q;
  }

  /// Process noise of the constant velocity constraint added at t.
  static Matrix6d JointProcessNoiseAt(const Context& context, TimePoint t) {
    Matrix6d covariance = Matrix6d::Zero();
    auto constraint_result = context.dbn.GetConstraint<SE2ConstantVelocityKinematicConstraint>(
        Identifier{std::string(kKinematicConstraintName), t});
    EXPECT_TRUE(constraint_result);
    if (constraint_result) {
      Unwrap(constraint_result)->CalcCovariance(covariance);
    }
    return covariance;
  }

  /// Transition Jacobian of the constant velocity constraint added at t, linearized at the given velocity.
  static Matrix6d TransitionJacobianAt(const Context& context, TimePoint t, const Vector3d& velocity) {
    Matrix6d jacobian = Matrix6d::Zero();
    auto constraint_result = context.dbn.GetConstraint<SE2ConstantVelocityKinematicConstraint>(
        Identifier{std::string(kKinematicConstraintName), t});
    EXPECT_TRUE(constraint_result);
    if (constraint_result) {
      const SE2d pose;
      const std::vector<std_future::span<const double>> conditioning = {to_view(pose), to_view(velocity)};
      Vector<double, 7> mean;
      Unwrap(constraint_result)->CalcMean(conditioning, to_view(mean), to_view(jacobian));
    }
    return jacobian;
  }
};

TEST_F(SE2KinematicStateConnectorTest, EmptyDbnIsNoOp) {
  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  EXPECT_EQ(CountVariables("pose"), 0U);
  EXPECT_EQ(CountVariables("velocity"), 0U);
  EXPECT_EQ(ranges::distance(context_.dbn.GetConstraints()), 0);
}

TEST_F(SE2KinematicStateConnectorTest, FillsMissingPose) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddVelocityVariable(t1);

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  auto pose_t1_result = context_.dbn.GetVariable<SE2Variable>({"pose", t1});
  ASSERT_TRUE(pose_t1_result);
  auto pose_t1 = Unwrap(pose_t1_result);
  ASSERT_NE(pose_t1, nullptr);
  EXPECT_EQ(pose_t1->Id().timestamp, t1);

  // The pair (t0, t1) is connected by a single constant velocity constraint.
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, FillsMissingVelocity) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddPoseVariable(t1);

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  for (const auto t : {t0, t1}) {
    auto velocity_result = context_.dbn.GetVariable<EuclideanVariable>({"velocity", t});
    ASSERT_TRUE(velocity_result);
    auto velocity = Unwrap(velocity_result);
    ASSERT_NE(velocity, nullptr);
    EXPECT_EQ(velocity->Id().timestamp, t);
    EXPECT_EQ(velocity->Size(), 3U);
  }

  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, AddsConstraintsWhenAllVariablesPresent) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  // No variable had to be created, but the pair still lacks process models.
  EXPECT_EQ(CountVariables("pose"), 2U);
  EXPECT_EQ(CountVariables("velocity"), 2U);
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, InterleavedGapsFilledSuccessfully) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);
  const auto t2 = MakeTime(2);
  const auto t3 = MakeTime(3);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);

  // t1 missing velocity.
  AddPoseVariable(t1);

  // t2 missing pose.
  AddVelocityVariable(t2);

  AddPoseVariable(t3);
  AddVelocityVariable(t3);

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  auto velocity_t1_result = context_.dbn.GetVariable<EuclideanVariable>({"velocity", t1});
  ASSERT_TRUE(velocity_t1_result);
  auto velocity_t1 = Unwrap(velocity_t1_result);
  ASSERT_NE(velocity_t1, nullptr);
  EXPECT_EQ(velocity_t1->Size(), 3U);

  auto pose_t2_result = context_.dbn.GetVariable<SE2Variable>({"pose", t2});
  ASSERT_TRUE(pose_t2_result);
  EXPECT_NE(Unwrap(pose_t2_result), nullptr);

  // Three consecutive pairs, each with a constant velocity constraint.
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 3U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, HandlesUnpairedIntermediateTimestamps) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);
  const auto t3 = MakeTime(3);

  // Pose and velocity timelines do not coincide at t1: there is a velocity
  // without a pose, and t0 has a pose without a velocity.
  AddPoseVariable(t0);
  AddVelocityVariable(t1);
  AddPoseVariable(t3);
  AddVelocityVariable(t3);

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  EXPECT_EQ(CountVariables("pose"), 3U);
  EXPECT_EQ(CountVariables("velocity"), 3U);
  // Timeline is [t0, t1, t3]: two consecutive pairs, each with a constant velocity constraint.
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 2U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, AddsConstantVelocityProcessNoiseForEachTimeStep) {
  const auto t0 = MakeTime(0);
  const auto t2 = MakeTime(2);
  const auto t5 = MakeTime(5);

  for (const auto t : {t0, t2, t5}) {
    AddPoseVariable(t);
    AddVelocityVariable(t);
  }

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  for (const auto& [t, dt] : {std::pair{t2, 2.0}, std::pair{t5, 3.0}}) {
    EXPECT_TRUE(JointProcessNoiseAt(context_, t).isApprox(ExpectedProcessNoise(dt)));
  }
}

TEST_F(SE2KinematicStateConnectorTest, ProcessNoiseDoesNotDependOnTimelineSplittingAtZeroVelocity) {
  // At zero velocity, a 3 s step must propagate like a 1 s step followed by a 2 s step.
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);
  const auto t3 = MakeTime(3);

  for (const auto t : {t0, t1, t3}) {
    AddPoseVariable(t);
    AddVelocityVariable(t);
  }
  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  Context single_step_context;
  for (const auto t : {t0, t3}) {
    ASSERT_TRUE(single_step_context.dbn.Add<SE2Variable>(Identifier{"pose", t}));
    ASSERT_TRUE(single_step_context.dbn.Add<EuclideanVariable>(Identifier{"velocity", t}, NDim<3>{}));
  }
  ASSERT_TRUE(connector_->Finalize(ComputeBudget::Unlimited()));
  ASSERT_TRUE(connector_->Execute(single_step_context, ComputeBudget::Unlimited()));

  // Transition Jacobian of the 2 s step, exact at zero velocity.
  // NOLINTNEXTLINE(readability-identifier-naming)
  Matrix6d F = Matrix6d::Identity();
  F.topRightCorner<3, 3>() = Matrix3d::Identity() * 2.0;
  const Matrix6d two_steps = F * JointProcessNoiseAt(context_, t1) * F.transpose() + JointProcessNoiseAt(context_, t3);
  EXPECT_TRUE(two_steps.isApprox(JointProcessNoiseAt(single_step_context, t3)));
}

TEST_F(SE2KinematicStateConnectorTest, ProcessNoiseNearlyIndependentOfTimelineSplittingWhenMoving) {
  // When moving, a 100 ms step only approximately matches two 50 ms steps.
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::milliseconds(50);
  const TimePoint t2 = t0 + std::chrono::milliseconds(100);

  for (const auto t : {t0, t1, t2}) {
    AddPoseVariable(t);
    AddVelocityVariable(t);
  }
  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  Context single_step_context;
  for (const auto t : {t0, t2}) {
    ASSERT_TRUE(single_step_context.dbn.Add<SE2Variable>(Identifier{"pose", t}));
    ASSERT_TRUE(single_step_context.dbn.Add<EuclideanVariable>(Identifier{"velocity", t}, NDim<3>{}));
  }
  ASSERT_TRUE(connector_->Finalize(ComputeBudget::Unlimited()));
  ASSERT_TRUE(connector_->Execute(single_step_context, ComputeBudget::Unlimited()));

  // Transition Jacobian of the second step, at 1 m/s and 0.5 rad/s.
  // NOLINTNEXTLINE(readability-identifier-naming)
  const Matrix6d F = TransitionJacobianAt(context_, t2, Vector3d{1.0, 0.0, 0.5});
  const Matrix6d two_steps = F * JointProcessNoiseAt(context_, t1) * F.transpose() + JointProcessNoiseAt(context_, t2);
  // About 1.5% apart; the difference grows with |v| * dt.
  EXPECT_TRUE(two_steps.isApprox(JointProcessNoiseAt(single_step_context, t2), 0.02));
}

TEST_F(SE2KinematicStateConnectorTest, RejectsVelocityOfWrongDimension) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1, NDim<2>{});

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_FALSE(status);
  EXPECT_EQ(status.error(), Error::kFailure);
}

TEST_F(SE2KinematicStateConnectorTest, CustomConfigurationParameters) {
  SE2KinematicStateConnector::Configuration config;
  config.pose_variable_name = "custom_pose";
  config.velocity_variable_name = "custom_vel";
  config.pose_covariance_per_second = Matrix3d::Identity() * 0.05;
  config.velocity_covariance_per_second = Matrix3d::Identity() * 0.05;

  auto custom_connector = std::make_unique<SE2KinematicStateConnector>(middleware_, config);

  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  context_.dbn.Add<SE2Variable>(Identifier{"custom_pose", t0});
  context_.dbn.Add<EuclideanVariable>(Identifier{"custom_vel", t0}, NDim<3>{});
  context_.dbn.Add<SE2Variable>(Identifier{"custom_pose", t1});

  const auto status = custom_connector->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  auto velocity_t1_result = context_.dbn.GetVariable<EuclideanVariable>({"custom_vel", t1});
  ASSERT_TRUE(velocity_t1_result);
  auto velocity_t1 = Unwrap(velocity_t1_result);
  ASSERT_NE(velocity_t1, nullptr);
  EXPECT_EQ(velocity_t1->Id().name, "custom_vel");
  EXPECT_EQ(velocity_t1->Size(), 3U);

  // Constraint names derive from the configured variable names, not the defaults.
  EXPECT_NE(context_.dbn.GetLatestConstraint("custom_pose/kinematics"), nullptr);
  EXPECT_EQ(context_.dbn.GetLatestConstraint("pose/kinematics"), nullptr);
  EXPECT_EQ(context_.dbn.GetLatestConstraint("velocity/random_walk"), nullptr);
}

TEST_F(SE2KinematicStateConnectorTest, MultiAgentConnectorsDoNotCollide) {
  SE2KinematicStateConnector::Configuration agent0_config;
  agent0_config.pose_variable_name = "agent0/pose";
  agent0_config.velocity_variable_name = "agent0/velocity";
  SE2KinematicStateConnector::Configuration agent1_config;
  agent1_config.pose_variable_name = "agent1/pose";
  agent1_config.velocity_variable_name = "agent1/velocity";

  auto agent0_connector = std::make_unique<SE2KinematicStateConnector>(middleware_, agent0_config);
  auto agent1_connector = std::make_unique<SE2KinematicStateConnector>(middleware_, agent1_config);

  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  // Both agents share one DBN and one timeline.
  ASSERT_TRUE(context_.dbn.Add<SE2Variable>(Identifier{"agent0/pose", t0}));
  ASSERT_TRUE(context_.dbn.Add<SE2Variable>(Identifier{"agent0/pose", t1}));
  ASSERT_TRUE(context_.dbn.Add<SE2Variable>(Identifier{"agent1/pose", t0}));
  ASSERT_TRUE(context_.dbn.Add<SE2Variable>(Identifier{"agent1/pose", t1}));

  EXPECT_TRUE(agent0_connector->Execute(context_, ComputeBudget::Unlimited()));
  EXPECT_TRUE(agent1_connector->Execute(context_, ComputeBudget::Unlimited()));

  // Every constraint of every agent must be present: a name clash would have made
  // the second agent's insertions fail and be reported as conflicts.
  EXPECT_NE(context_.dbn.GetLatestConstraint("agent0/pose/kinematics"), nullptr);
  EXPECT_NE(context_.dbn.GetLatestConstraint("agent1/pose/kinematics"), nullptr);
}

TEST_F(SE2KinematicStateConnectorTest, EmitsDebugSummaryWhenFillingGaps) {
  std::vector<std::string> debug_messages;
  ON_CALL(*middleware_->logger, Log(LogLevel::kDebug, testing::_))
      .WillByDefault([&debug_messages](LogLevel, std::string_view message) { debug_messages.emplace_back(message); });

  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddVelocityVariable(t1);

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  EXPECT_THAT(
      debug_messages,
      testing::Contains("SE2KinematicStateConnector: added 0 velocity variable(s) and 1 pose variable(s)"));
  EXPECT_THAT(
      debug_messages,
      testing::Contains("SE2KinematicStateConnector: added 1 kinematic constraint(s) and 0 normal constraint(s)"));

  EXPECT_THAT(debug_messages, testing::Contains("SE2KinematicStateConnector: processing the full network timeline"));
  EXPECT_THAT(
      debug_messages,
      testing::Contains("SE2KinematicStateConnector: pass 1 found 1 pose variable(s) and 2 velocity variable(s)"));
  EXPECT_THAT(
      debug_messages,
      testing::Contains("SE2KinematicStateConnector: pass 2 found 1 pose variable(s) and 2 velocity variable(s)"));
  EXPECT_THAT(debug_messages, testing::Contains(testing::HasSubstr("added missing 'pose' variable at timestamp")));
  EXPECT_THAT(debug_messages, testing::Contains(testing::HasSubstr("connected pose and velocity at timestamp")));
  EXPECT_THAT(debug_messages, testing::Contains(testing::HasSubstr("timeline completed up to timestamp")));
}

TEST_F(SE2KinematicStateConnectorTest, SkipsKinematicConstraintWhenNextPoseIsAlreadyConditioned) {
  std::vector<std::string> debug_messages;
  ON_CALL(*middleware_->logger, Log(LogLevel::kDebug, testing::_))
      .WillByDefault([&debug_messages](LogLevel, std::string_view message) { debug_messages.emplace_back(message); });

  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  // Simulate a pre-existing process model (e.g. from the odometry connector)
  // that already conditions the second pose on the first one.
  ASSERT_TRUE(context_.dbn.Add<SE2PoseKinematicConstraint>(
      Identifier{"odom/kinematic", t1}, Identifier{"pose", t0}, Identifier{"pose", t1}, Matrix3d::Identity() * 0.01));

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_TRUE(status);

  // The pose already has a process model, the velocity does not.
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 0U);
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 1U);

  EXPECT_THAT(
      debug_messages, testing::Contains(testing::HasSubstr("skipping kinematic constraint for pose at timestamp")));
  EXPECT_THAT(debug_messages, testing::Contains(testing::HasSubstr("connected velocity at timestamp")));

  // The random walk gets the velocity block of the process noise.
  auto random_walk_result =
      context_.dbn.GetConstraint<NormalConstraint_<double, 3>>(Identifier{std::string(kNormalConstraintName), t1});
  ASSERT_TRUE(random_walk_result);
  auto random_walk = Unwrap(random_walk_result);
  ASSERT_NE(random_walk, nullptr);
  Matrix3d covariance;
  random_walk->CalcCovariance(covariance);
  EXPECT_TRUE(covariance.isApprox(ExpectedProcessNoise(1.0).bottomRightCorner<3, 3>()));
}

TEST_F(SE2KinematicStateConnectorTest, SkipsRandomWalkConstraintWhenNextVelocityIsAlreadyConditioned) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  // Simulate a pre-existing process model that already conditions the second velocity.
  ASSERT_TRUE(context_.dbn.Add(std::make_shared<const NormalConstraint_<double, 3>>(
      Identifier{"other/velocity", t1}, Identifier{"velocity", t0}, Identifier{"velocity", t1},
      std::make_shared<const NormalDistribution_<double, 3>>(Matrix3d::Identity() * 0.01))));

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  // The velocity already has a process model, the pose does not.
  EXPECT_EQ(CountConstraints(kNormalConstraintName), 0U);

  // The kinematic constraint gets the pose block of the process noise.
  auto kinematic_result =
      context_.dbn.GetConstraint<SE2VelocityKinematicConstraint>(Identifier{std::string(kKinematicConstraintName), t1});
  ASSERT_TRUE(kinematic_result);
  auto kinematic = Unwrap(kinematic_result);
  ASSERT_NE(kinematic, nullptr);
  Matrix3d covariance;
  kinematic->CalcCovariance(covariance);
  EXPECT_TRUE(covariance.isApprox(ExpectedProcessNoise(1.0).topLeftCorner<3, 3>()));
}

TEST_F(SE2KinematicStateConnectorTest, ConnectsBoundaryPairAcrossExecutions) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);

  // A single timestamp has no pair to connect yet.
  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));
  ASSERT_EQ(CountConstraints(kKinematicConstraintName), 0U);
  ASSERT_EQ(CountConstraints(kNormalConstraintName), 0U);

  // New data arrives at a later timestamp.
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  // The boundary pair (t0, t1) must be connected even though t0 was already
  // processed by the previous call.
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);
}

TEST_F(SE2KinematicStateConnectorTest, DoesNotRevisitAlreadyProcessedPairs) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));
  ASSERT_EQ(CountConstraints(kKinematicConstraintName), 1U);

  // A second call without new data must not duplicate anything.
  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);

  // Removing the constraint must not make the connector revisit the old pair.
  auto constraint = context_.dbn.GetLatestConstraint(kKinematicConstraintName);
  ASSERT_NE(constraint, nullptr);
  ASSERT_TRUE(context_.dbn.Remove(constraint));

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));
  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 0U);
}

TEST_F(SE2KinematicStateConnectorTest, FinalizeResetsIncrementalState) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));
  ASSERT_EQ(CountConstraints(kKinematicConstraintName), 1U);

  auto constraint = context_.dbn.GetLatestConstraint(kKinematicConstraintName);
  ASSERT_NE(constraint, nullptr);
  ASSERT_TRUE(context_.dbn.Remove(constraint));

  // After finalization the connector starts over from the whole network.
  ASSERT_TRUE(connector_->Finalize(ComputeBudget::Unlimited()));
  ASSERT_TRUE(connector_->Execute(context_, ComputeBudget::Unlimited()));

  EXPECT_EQ(CountConstraints(kKinematicConstraintName), 1U);
}

TEST_F(SE2KinematicStateConnectorTest, ConflictingConstraintIdentifierReturnsError) {
  const auto t0 = MakeTime(0);
  const auto t1 = MakeTime(1);

  AddPoseVariable(t0);
  AddVelocityVariable(t0);
  AddPoseVariable(t1);
  AddVelocityVariable(t1);

  // Occupy the kinematic constraint identifier at t1 with an unrelated
  // constraint so that the pose at t1 remains unconditioned while its
  // identifier is taken.
  auto conflicting_constraint = std::make_shared<const NormalConstraint_<double, 3>>(
      Identifier{std::string(kKinematicConstraintName), t1}, Identifier{"velocity", t0}, Identifier{"velocity", t1},
      std::make_shared<const NormalDistribution_<double, 3>>(Matrix3d::Identity() * 0.01));
  ASSERT_TRUE(context_.dbn.Add(conflicting_constraint));

  const auto status = connector_->Execute(context_, ComputeBudget::Unlimited());
  EXPECT_FALSE(status);
  EXPECT_EQ(status.error(), Error::kFailure);
}

TEST_F(SE2KinematicStateConnectorTest, RejectsNonPositiveDefiniteCovariance) {
  SE2KinematicStateConnector::Configuration config;
  config.pose_covariance_per_second = Matrix3d::Identity() * -1.0;

  EXPECT_THROW(std::make_unique<SE2KinematicStateConnector>(middleware_, config), std::runtime_error);
}

TEST_F(SE2KinematicStateConnectorTest, RejectsMalformedCovarianceParameter) {
  auto middleware = std::make_shared<beluga_estimation::MockMiddleware>();
  EXPECT_CALL(*(middleware->parameters), DeclareParameter("pose_variable_name", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(beluga_estimation::ParameterValue{"pose"}));
  EXPECT_CALL(
      *(middleware->parameters), DeclareParameter("velocity_variable_name", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(beluga_estimation::ParameterValue{"velocity"}));
  // A covariance parameter must hold a full 3x3 (9 elements, row-major).
  EXPECT_CALL(
      *(middleware->parameters), DeclareParameter("pose_covariance_per_second", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(beluga_estimation::ParameterValue{std::vector<double>{1.0, 0.0}}));

  EXPECT_THROW(
      beluga_estimation::SE2KinematicStateConnector::Configuration::LoadFromParams(middleware), std::runtime_error);
}

TEST_F(SE2KinematicStateConnectorTest, LoadFromParamsReadsProcessNoisePerSecond) {
  auto middleware = std::make_shared<beluga_estimation::MockMiddleware>();
  EXPECT_CALL(*(middleware->parameters), DeclareParameter("pose_variable_name", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(beluga_estimation::ParameterValue{"pose"}));
  EXPECT_CALL(
      *(middleware->parameters), DeclareParameter("velocity_variable_name", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(beluga_estimation::ParameterValue{"velocity"}));
  // Different values for each parameter, so that a swap is detected.
  EXPECT_CALL(
      *(middleware->parameters), DeclareParameter("pose_covariance_per_second", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(
          beluga_estimation::ParameterValue{std::vector<double>{0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.02}}));
  EXPECT_CALL(
      *(middleware->parameters),
      DeclareParameter("velocity_covariance_per_second", testing::An<const ParameterValue&>()))
      .WillOnce(testing::Return(
          beluga_estimation::ParameterValue{std::vector<double>{0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05}}));

  const auto config = SE2KinematicStateConnector::Configuration::LoadFromParams(middleware);
  EXPECT_TRUE(config.pose_covariance_per_second.isApprox(Matrix3d::Identity() * 0.02));
  EXPECT_TRUE(config.velocity_covariance_per_second.isApprox(Matrix3d::Identity() * 0.05));
}

}  // namespace
