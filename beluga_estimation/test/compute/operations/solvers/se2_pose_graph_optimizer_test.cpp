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
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <beluga_estimation/compute/operations/motion/se2_kinematic_state_connector.hpp>
#include <beluga_estimation/compute/operations/output/se2_pose_broadcaster.hpp>
#include <beluga_estimation/compute/operations/solvers/ekf.hpp>
#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_optimizer.hpp>
#include <beluga_estimation/compute/operations/variable_prior_initializer.hpp>
#include <beluga_estimation/compute/programs/recursive_filter.hpp>
#include <beluga_estimation/constraints/normal_prior_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_likelihood_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_prior_constraint.hpp>
#include <beluga_estimation/core/on_manifold_estimate.hpp>
#include <beluga_estimation/distributions/se2_normal_distribution.hpp>
#include <beluga_estimation/mocks/mock_clock.hpp>
#include <beluga_estimation/mocks/mock_middleware.hpp>
#include <beluga_estimation/mocks/mock_rate.hpp>
#include <beluga_estimation/variables/euclidean_variable.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace {
using namespace beluga_estimation;  // NOLINT(google-build-using-namespace)
// NOLINTBEGIN(bugprone-unchecked-optional-access)  // ASSERT_TRUE verifies optional access in each test.

Identifier PoseId(int index) {
  return {"pose", TimePoint{} + std::chrono::seconds(index)};
}

SE2d MakePose(double x, double y, double yaw) {
  return SE2d(Sophus::SO2d::exp(yaw), Eigen::Vector2d{x, y});
}

void AddPose(Context& context, int index) {
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2Variable>(PoseId(index))));
}

void AddRelative(
    Context& context,
    const std::string& name,
    int from,
    int to,
    const SE2d& measurement,
    const Matrix3d& covariance) {
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2NormalPoseConstraint>(
      Identifier{name, PoseId(to).timestamp}, PoseId(from), PoseId(to),
      SE2NormalDistribution(measurement, covariance))));
}

void AddPrior(Context& context, const std::string& name, int index, const SE2d& mean, const Matrix3d& covariance) {
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2NormalPosePriorConstraint>(
      Identifier{name, PoseId(index).timestamp}, PoseId(index), SE2NormalDistribution(mean, covariance))));
}

std::shared_ptr<const OnManifoldEstimate> Estimate(Context& context) {
  auto result = context.estimates.GetLatest<OnManifoldEstimate>("main");
  EXPECT_TRUE(result);
  return result ? *result : nullptr;
}

SE2d EstimatedPose(const OnManifoldEstimate& estimate, int index) {
  const SE2Variable variable(PoseId(index));
  auto distribution = variable.GetDistribution(estimate);
  EXPECT_NE(distribution, nullptr);
  SE2d pose;
  if (distribution) {
    distribution->GetOrigin(to_view(pose));
  }
  return pose;
}

SE2PoseGraphOptimizer::Configuration PoseConfig() {
  SE2PoseGraphOptimizer::Configuration config;
  config.pose_variable_names = {"pose"};
  return config;
}

TEST(SE2PoseGraphOptimizerTest, LoadsSolverParameters) {
  auto middleware = std::make_shared<MockMiddleware>();
  const auto any_value = ::testing::An<const ParameterValue&>();
  EXPECT_CALL(*middleware->parameters, DeclareParameter("test.tracked.variables", any_value))
      .WillOnce(::testing::Return(ParameterValue{std::vector<std::string>{"pose"}}));
  EXPECT_CALL(*middleware->parameters, DeclareParameter("test.estimate.name", any_value))
      .WillOnce(::testing::Return(ParameterValue{std::string{"result"}}));
  EXPECT_CALL(*middleware->parameters, DeclareParameter("test.max_iterations", any_value))
      .WillOnce(::testing::Return(ParameterValue{std::int64_t{25}}));
  EXPECT_CALL(*middleware->parameters, DeclareParameter("test.covariance.algorithm", any_value))
      .WillOnce(::testing::Return(ParameterValue{std::string{"sparse_qr"}}));
  EXPECT_CALL(*middleware->parameters, DeclareParameter("test.covariance.max_poses", any_value))
      .WillOnce(::testing::Return(ParameterValue{std::int64_t{300}}));
  const auto config = SE2PoseGraphOptimizer::Configuration::LoadFromParams(middleware, "test.");
  EXPECT_EQ(config.pose_variable_names, std::vector<std::string>{"pose"});
  EXPECT_EQ(config.estimate_name, "result");
  EXPECT_EQ(config.max_iterations, 25);
}

TEST(SE2PoseGraphOptimizerTest, InitializesFromVariablePriorInitializer) {
  Context context;
  auto middleware = std::make_shared<MockMiddleware>();
  MockClock clock;
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  VariablePriorInitializer::Configuration config;
  config.specs.push_back({"pose", "se2", {1.0, 2.0, 0.3}, {0.04, 0.0, 0.0, 0.0, 0.09, 0.0, 0.0, 0.0, 0.01}});
  VariablePriorInitializer initializer(middleware, config);
  ASSERT_TRUE(initializer.Initialize(ComputeBudget::Unlimited()));
  ASSERT_TRUE(initializer.Execute(context, ComputeBudget::Unlimited()));

  SE2PoseGraphOptimizer optimizer(middleware, PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto estimate = Estimate(context);
  ASSERT_NE(estimate, nullptr);
  EXPECT_TRUE(EstimatedPose(*estimate, 0).params().isApprox(MakePose(1.0, 2.0, 0.3).params(), 1e-8));
  Matrix3d covariance;
  estimate->GetDistribution()->ComputeCovariance(to_view(covariance));
  EXPECT_TRUE(covariance.diagonal().isApprox(Vector3d{0.04, 0.09, 0.01}, 1e-8));
}

TEST(SE2PoseGraphOptimizerTest, SlamKeyframesCoexistWithKinematicOdometry) {
  Context context;
  auto middleware = std::make_shared<MockMiddleware>();
  const Identifier pose0{"pose", TimePoint{}};
  const Identifier pose1{"pose", TimePoint{} + std::chrono::seconds{1}};
  const Identifier velocity0{"velocity", pose0.timestamp};
  ASSERT_TRUE(context.dbn.Add<SE2Variable>(pose0));
  ASSERT_TRUE(context.dbn.Add<EuclideanVariable>(velocity0, NDim<3>{}));
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2NormalPosePriorConstraint>(
      Identifier{"odometry-prior", pose0.timestamp}, pose0, SE2NormalDistribution(SE2d{}, Matrix3d::Identity()))));
  ASSERT_TRUE(context.dbn.Add(std::make_shared<NormalPriorConstraint_<double, 3>>(
      Identifier{"velocity-prior", velocity0.timestamp}, velocity0,
      std::make_shared<NormalDistribution_<double, 3>>(Vector3d{1.0, 0.0, 0.0}, Matrix3d::Identity()))));
  ExtendedKalmanFilter::Configuration ekf_config;
  ekf_config.tracked_variable_names = {"pose", "velocity"};
  ekf_config.estimate_name = "odometry";
  ExtendedKalmanFilter ekf(middleware, ekf_config);
  ASSERT_TRUE(ekf.Execute(context, ComputeBudget::Unlimited()));
  auto first = context.estimates.GetLatest<OnManifoldEstimate>("odometry");
  ASSERT_TRUE(first);
  SE2d first_pose;
  auto first_distribution = SE2Variable(pose0).GetDistribution(**first);
  ASSERT_NE(first_distribution, nullptr);
  first_distribution->ComputeMean(first_pose);

  ASSERT_TRUE(context.dbn.Add<SE2Variable>(pose1));
  SE2KinematicStateConnector connector(middleware, SE2KinematicStateConnector::Configuration{});
  ASSERT_TRUE(connector.Execute(context, ComputeBudget::Unlimited()));
  ASSERT_TRUE(ekf.Execute(context, ComputeBudget::Unlimited()));
  auto second = context.estimates.GetLatest<OnManifoldEstimate>("odometry");
  ASSERT_TRUE(second);
  SE2d second_pose;
  auto second_distribution = SE2Variable(pose1).GetDistribution(**second);
  ASSERT_NE(second_distribution, nullptr);
  second_distribution->ComputeMean(second_pose);
  EXPECT_NEAR(second_pose.translation().x(), 1.0, 1e-6);

  SE2PoseGraphOptimizer wrong_graph(middleware, PoseConfig());
  auto rejected = wrong_graph.Execute(context, ComputeBudget::Unlimited());
  ASSERT_FALSE(rejected);
  EXPECT_EQ(rejected.error().GetDescription(), "unsupported factor incident on selected pose graph");

  const Identifier keyframe0{"slam_pose", pose0.timestamp};
  const Identifier keyframe1{"slam_pose", pose1.timestamp};
  ASSERT_TRUE(context.dbn.Add<SE2Variable>(keyframe0));
  ASSERT_TRUE(context.dbn.Add<SE2Variable>(keyframe1));
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2NormalPosePriorConstraint>(
      Identifier{"slam-prior", keyframe0.timestamp}, keyframe0,
      SE2NormalDistribution(first_pose, Matrix3d::Identity()))));
  ASSERT_TRUE(context.dbn.Add(std::make_shared<SE2NormalPoseConstraint>(
      Identifier{"slam-odometry", keyframe1.timestamp}, keyframe0, keyframe1,
      SE2NormalDistribution(first_pose.inverse() * second_pose, Matrix3d::Identity()))));
  auto slam_config = PoseConfig();
  slam_config.pose_variable_names = {"slam_pose"};
  slam_config.estimate_name = "slam";
  SE2PoseGraphOptimizer slam(middleware, slam_config);
  ASSERT_TRUE(slam.Execute(context, ComputeBudget::Unlimited()));
  auto slam_estimate = context.estimates.GetLatest<OnManifoldEstimate>("slam");
  ASSERT_TRUE(slam_estimate);
  auto slam_distribution = SE2Variable(keyframe1).GetDistribution(**slam_estimate);
  ASSERT_NE(slam_distribution, nullptr);
  SE2d slam_pose;
  slam_distribution->ComputeMean(slam_pose);
  EXPECT_TRUE(slam_pose.params().isApprox(second_pose.params(), 1e-8));
  EXPECT_EQ(*context.estimates.GetLatest<OnManifoldEstimate>("odometry"), *second);
}

TEST(SE2PoseGraphOptimizerTest, UncertainPriorPreservesJointCrossCovariance) {
  Context context;
  for (int i = 0; i < 3; ++i) {
    AddPose(context, i);
  }
  Matrix3d first;
  first << 0.4, 0.1, 0.02, 0.1, 0.5, -0.03, 0.02, -0.03, 0.2;
  Matrix3d second;
  second << 0.3, -0.02, 0.01, -0.02, 0.2, 0.04, 0.01, 0.04, 0.1;
  const Matrix3d prior = 0.1 * Matrix3d::Identity();
  AddPrior(context, "prior", 0, SE2d{}, prior);
  AddRelative(context, "first", 0, 1, SE2d{}, first);
  AddRelative(context, "second", 1, 2, SE2d{}, second);
  auto middleware = std::make_shared<MockMiddleware>();
  SE2PoseGraphOptimizer optimizer(middleware, PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto estimate = Estimate(context);
  ASSERT_NE(estimate, nullptr);
  MatrixXd covariance(9, 9);
  estimate->GetDistribution()->GetEmbeddedDistribution()->ComputeCovariance(to_view(covariance));
  EXPECT_TRUE((covariance.block<3, 3>(0, 0).isApprox(prior, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(0, 3).isApprox(prior, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(0, 6).isApprox(prior, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(3, 3).isApprox(prior + first, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(3, 6).isApprox(prior + first, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(6, 6).isApprox(prior + first + second, 1e-8)));
  VectorXd mean(12);
  estimate->GetDistribution()->ComputeMean(to_view(mean));
  EXPECT_TRUE(std::isfinite(estimate->GetDistribution()->LogProbability(to_view(mean))));
  std::vector<Identifier> marginal_ids{PoseId(0), PoseId(2)};
  const auto marginal = estimate->Marginalize(marginal_ids);
  ASSERT_NE(marginal, nullptr);
  MatrixXd marginal_covariance(6, 6);
  marginal->GetDistribution()->ComputeCovariance(to_view(marginal_covariance));
  EXPECT_TRUE((marginal_covariance.block<3, 3>(0, 0).isApprox(prior, 1e-8)));
  EXPECT_TRUE((marginal_covariance.block<3, 3>(0, 3).isApprox(prior, 1e-8)));
  EXPECT_TRUE((marginal_covariance.block<3, 3>(3, 3).isApprox(prior + first + second, 1e-8)));
  EXPECT_TRUE(EstimatedPose(*estimate, 0).params().isApprox(SE2d{}.params()));
}

TEST(SE2PoseGraphOptimizerTest, JointCovarianceUsesRightTangentAtRotatedPoses) {
  Context context;
  for (int i = 0; i < 3; ++i) {
    AddPose(context, i);
  }
  const SE2d edge1 = MakePose(1.0, -0.5, 0.6);
  const SE2d edge2 = MakePose(2.0, 0.4, -0.9);
  Matrix3d first;
  first << 0.4, 0.1, 0.02, 0.1, 0.5, -0.03, 0.02, -0.03, 0.2;
  Matrix3d second;
  second << 0.3, -0.02, 0.01, -0.02, 0.2, 0.04, 0.01, 0.04, 0.1;
  const Matrix3d prior = 0.1 * Matrix3d::Identity();
  AddPrior(context, "prior", 0, MakePose(3, -2, 2.4), prior);
  AddRelative(context, "first", 0, 1, edge1, first);
  AddRelative(context, "second", 1, 2, edge2, second);
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto estimate = Estimate(context);
  ASSERT_NE(estimate, nullptr);
  MatrixXd covariance(9, 9);
  estimate->GetDistribution()->GetEmbeddedDistribution()->ComputeCovariance(to_view(covariance));
  const Matrix3d first_transport = edge1.inverse().Adj();
  const Matrix3d first_covariance = first_transport * prior * first_transport.transpose() + first;
  const Matrix3d transport = edge2.inverse().Adj();
  EXPECT_TRUE((covariance.block<3, 3>(0, 3).isApprox(prior * first_transport.transpose(), 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(3, 3).isApprox(first_covariance, 1e-8)));
  EXPECT_TRUE((covariance.block<3, 3>(3, 6).isApprox(first_covariance * transport.transpose(), 1e-8)));
  EXPECT_TRUE(
      (covariance.block<3, 3>(6, 6).isApprox(transport * first_covariance * transport.transpose() + second, 1e-8)));
}

TEST(SE2PoseGraphOptimizerTest, PublishedJointEstimateCanBeBroadcast) {
  Context context;
  AddPose(context, 0);
  AddPose(context, 1);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  AddRelative(context, "edge", 0, 1, MakePose(1.5, 0.25, 0.2), Matrix3d::Identity());
  auto middleware = std::make_shared<MockMiddleware>();
  MockClock clock;
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  SE2PoseGraphOptimizer optimizer(middleware, PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));

  SE2PoseBroadcaster::Configuration config;
  config.variable_name = "pose";
  config.target_frame = "map";
  config.source_frame = "base";
  config.max_broadcast_rate = 0;
  EXPECT_CALL(
      *middleware->transform, BroadcastTransform(config.target_frame, config.source_frame, ::testing::_, ::testing::_))
      .WillOnce([](std::string_view, std::string_view, TimePoint, const SE3d& transform) {
        EXPECT_NEAR(transform.translation().x(), 1.5, 1e-8);
        EXPECT_NEAR(transform.translation().y(), 0.25, 1e-8);
      });
  SE2PoseBroadcaster broadcaster(middleware, config);
  ASSERT_TRUE(broadcaster.Initialize(ComputeBudget::Unlimited()));
  EXPECT_TRUE(broadcaster.Execute(context, ComputeBudget::Unlimited()));
}

TEST(SE2PoseGraphOptimizerTest, KeepsMultipleSoftPriorsAndOptimizesTheirCompromise) {
  Context context;
  AddPose(context, 0);
  AddPrior(context, "prior-a", 0, MakePose(0, 0, 0), Matrix3d::Identity());
  AddPrior(context, "prior-b", 0, MakePose(2, 0, 0), Matrix3d::Identity());
  SE2PoseGraphOptimizer::Configuration config;
  config.pose_variable_names = {"pose"};
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), config);
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto estimate = Estimate(context);
  ASSERT_NE(estimate, nullptr);
  EXPECT_NEAR(EstimatedPose(*estimate, 0).translation().x(), 1.0, 1e-6);
  MatrixXd covariance(3, 3);
  estimate->GetDistribution()->GetEmbeddedDistribution()->ComputeCovariance(to_view(covariance));
  EXPECT_NEAR(covariance(0, 0), 0.5, 1e-7);
  ASSERT_TRUE(optimizer.GetDiagnostics());
  EXPECT_EQ(optimizer.GetDiagnostics()->prior_count, 2U);
  EXPECT_LT(optimizer.GetDiagnostics()->final_cost, optimizer.GetDiagnostics()->initial_cost);
}

TEST(SE2PoseGraphOptimizerTest, ReverseEdgeBootstrapAndGrowth) {
  Context context;
  AddPose(context, 0);
  AddPose(context, 1);
  const auto reference = MakePose(2, -1, 3.12);
  const auto measurement = MakePose(1, 0.5, 0.1);
  AddPrior(context, "prior", 0, reference, Matrix3d::Identity());
  AddRelative(context, "reverse", 1, 0, measurement, Matrix3d::Identity());
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  const auto original_identity = optimizer.GetDiagnostics()->graph_identity;
  EXPECT_EQ(optimizer.GetDiagnostics()->prior_count, 1U);
  EXPECT_TRUE(optimizer.GetDiagnostics()->covariance_computed);
  EXPECT_EQ(optimizer.GetDiagnostics()->certificate, "unavailable");
  auto first = Estimate(context);
  ASSERT_NE(first, nullptr);
  EXPECT_TRUE(EstimatedPose(*first, 1).params().isApprox((reference * measurement.inverse()).params(), 1e-8));
  AddPose(context, 2);
  AddRelative(context, "new", 1, 2, MakePose(0.5, 0, -0.2), Matrix3d::Identity());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  const auto grown_identity = optimizer.GetDiagnostics()->graph_identity;
  EXPECT_NE(original_identity, grown_identity);
  auto second = Estimate(context);
  ASSERT_NE(second, nullptr);
  EXPECT_TRUE(EstimatedPose(*second, 1).params().isApprox(EstimatedPose(*first, 1).params(), 1e-8));
  EXPECT_TRUE(EstimatedPose(*second, 2)
                  .params()
                  .isApprox((reference * measurement.inverse() * MakePose(0.5, 0, -0.2)).params(), 1e-8));
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  EXPECT_EQ(optimizer.GetDiagnostics()->graph_identity, grown_identity);
}

TEST(SE2PoseGraphOptimizerTest, RejectsInvalidGraphAndPreservesPreviousEstimate) {
  Context context;
  AddPose(context, 0);
  AddPose(context, 1);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  AddRelative(context, "edge", 0, 1, MakePose(1, 0, 0), Matrix3d::Identity());
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto previous = Estimate(context);
  ASSERT_NE(previous, nullptr);
  const auto prior = context.dbn.GetConstraint(Identifier{"prior", PoseId(0).timestamp});
  ASSERT_NE(prior, nullptr);
  ASSERT_TRUE(context.dbn.Remove(prior));
  auto missing_prior_after_success = optimizer.Execute(context, ComputeBudget::Unlimited());
  ASSERT_FALSE(missing_prior_after_success);
  EXPECT_EQ(
      missing_prior_after_success.error().GetDescription(), "pose graph requires at least one absolute pose prior");
  EXPECT_EQ(Estimate(context), previous);
  ASSERT_TRUE(context.dbn.Add(prior));
  AddPose(context, 2);
  EXPECT_FALSE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  EXPECT_EQ(Estimate(context), previous);

  Context no_prior;
  AddPose(no_prior, 0);
  SE2PoseGraphOptimizer::Configuration config;
  config.pose_variable_names = {"pose"};
  SE2PoseGraphOptimizer invalid(std::make_shared<MockMiddleware>(), config);
  auto missing_prior = invalid.Execute(no_prior, ComputeBudget::Unlimited());
  ASSERT_FALSE(missing_prior);
  EXPECT_EQ(missing_prior.error().GetDescription(), "pose graph requires at least one absolute pose prior");
  EXPECT_EQ(no_prior.estimates.GetLatest("main"), nullptr);

  Context unsupported;
  AddPose(unsupported, 0);
  AddPrior(unsupported, "prior", 0, SE2d{}, Matrix3d::Identity());
  ASSERT_TRUE(unsupported.dbn.Add(std::make_shared<SE2NormalPoseLikelihoodConstraint>(
      Identifier{"unsupported", TimePoint{}}, SE2NormalDistribution(SE2d{}, Matrix3d::Identity()), PoseId(0))));
  SE2PoseGraphOptimizer unsupported_optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  EXPECT_FALSE(unsupported_optimizer.Execute(unsupported, ComputeBudget::Unlimited()));

  class DerivedRelative : public SE2NormalPoseConstraint {
   public:
    using SE2NormalPoseConstraint::SE2NormalPoseConstraint;
  };
  Context subtype;
  AddPose(subtype, 0);
  AddPose(subtype, 1);
  AddPrior(subtype, "prior", 0, SE2d{}, Matrix3d::Identity());
  ASSERT_TRUE(subtype.dbn.Add(std::make_shared<DerivedRelative>(
      Identifier{"subtype", TimePoint{}}, PoseId(0), PoseId(1), SE2NormalDistribution(SE2d{}, Matrix3d::Identity()))));
  SE2PoseGraphOptimizer subtype_optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  EXPECT_FALSE(subtype_optimizer.Execute(subtype, ComputeBudget::Unlimited()));

  Context excluded;
  AddPose(excluded, 0);
  AddPrior(excluded, "prior", 0, SE2d{}, Matrix3d::Identity());
  const Identifier other{"other", TimePoint{}};
  ASSERT_TRUE(excluded.dbn.Add(std::make_shared<SE2Variable>(other)));
  ASSERT_TRUE(excluded.dbn.Add(std::make_shared<SE2NormalPoseConstraint>(
      Identifier{"cross", TimePoint{}}, PoseId(0), other, SE2NormalDistribution(SE2d{}, Matrix3d::Identity()))));
  SE2PoseGraphOptimizer excluded_optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  EXPECT_FALSE(excluded_optimizer.Execute(excluded, ComputeBudget::Unlimited()));
}

TEST(SE2PoseGraphOptimizerTest, InterruptedExecutionPreservesPreviousEstimate) {
  Context context;
  AddPose(context, 0);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto previous = Estimate(context);
  std_future::stop_source source;
  source.request_stop();
  auto result = optimizer.Execute(context, ComputeBudget::Unlimited(source.get_token()));
  EXPECT_FALSE(result);
  EXPECT_EQ(result.error().GetCode(), Error::kInterrupted);
  EXPECT_EQ(Estimate(context), previous);
}

TEST(SE2PoseGraphOptimizerTest, FinalizeClearsStateBeforeReuse) {
  Context first;
  AddPose(first, 0);
  AddPrior(first, "prior", 0, SE2d{}, Matrix3d::Identity());
  auto config = PoseConfig();
  config.max_covariance_poses = 1;
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), config);
  ASSERT_TRUE(optimizer.Initialize(ComputeBudget::Unlimited()));
  ASSERT_TRUE(optimizer.Execute(first, ComputeBudget::Unlimited()));
  const auto previous = Estimate(first);
  ASSERT_NE(previous, nullptr);
  ASSERT_TRUE(optimizer.GetDiagnostics());
  AddPose(first, 1);
  AddRelative(first, "edge", 0, 1, SE2d{}, Matrix3d::Identity());
  ASSERT_FALSE(optimizer.Execute(first, ComputeBudget::Unlimited()));
  ASSERT_FALSE(optimizer.GetLastFailure().empty());

  std_future::stop_source stop;
  stop.request_stop();
  ASSERT_TRUE(optimizer.Finalize(ComputeBudget::Unlimited(stop.get_token())));
  EXPECT_TRUE(optimizer.GetDiagnostics());
  EXPECT_FALSE(optimizer.GetLastFailure().empty());
  EXPECT_EQ(Estimate(first), previous);

  Context second;
  AddPose(second, 0);
  AddPrior(second, "prior", 0, MakePose(10, 0, 0), Matrix3d::Identity());
  ASSERT_TRUE(optimizer.Execute(second, ComputeBudget::Unlimited()));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  EXPECT_NEAR(optimizer.GetDiagnostics()->initial_cost, 0.0, 1e-12);
  ASSERT_NE(Estimate(second), nullptr);
  EXPECT_TRUE(EstimatedPose(*Estimate(second), 0).params().isApprox(MakePose(10, 0, 0).params(), 1e-8));
}

TEST(SE2PoseGraphOptimizerTest, InitializeClearsWarmStartWithoutFinalizing) {
  const auto budget = ComputeBudget::Unlimited();
  Context first;
  AddPose(first, 0);
  AddPrior(first, "prior", 0, SE2d{}, Matrix3d::Identity());
  auto config = PoseConfig();
  config.max_covariance_poses = 1;
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), config);
  ASSERT_TRUE(optimizer.Initialize(budget));
  ASSERT_TRUE(optimizer.Execute(first, budget));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  AddPose(first, 1);
  AddRelative(first, "edge", 0, 1, SE2d{}, Matrix3d::Identity());
  ASSERT_FALSE(optimizer.Execute(first, budget));
  ASSERT_FALSE(optimizer.GetLastFailure().empty());

  ASSERT_TRUE(optimizer.Initialize(budget));
  EXPECT_FALSE(optimizer.GetDiagnostics());
  EXPECT_TRUE(optimizer.GetLastFailure().empty());

  Context second;
  const auto new_prior = MakePose(10, 0, 0);
  AddPose(second, 0);
  AddPrior(second, "prior", 0, new_prior, Matrix3d::Identity());
  ASSERT_TRUE(optimizer.Execute(second, budget));
  ASSERT_TRUE(optimizer.GetDiagnostics());
  EXPECT_NEAR(optimizer.GetDiagnostics()->initial_cost, 0.0, 1e-12);
  const auto estimate = Estimate(second);
  ASSERT_NE(estimate, nullptr);
  EXPECT_TRUE(EstimatedPose(*estimate, 0).params().isApprox(new_prior.params(), 1e-8));
}

TEST(SE2PoseGraphOptimizerTest, DeadlineAndNonconvergenceDoNotPublish) {
  Context context;
  AddPose(context, 0);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  auto middleware = std::make_shared<MockMiddleware>();
  MockClock clock;
  clock.SetTime(TimePoint{} + std::chrono::seconds(2));
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  SE2PoseGraphOptimizer optimizer(middleware, PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto previous = Estimate(context);
  auto result = optimizer.Execute(context, ComputeBudget(TimePoint{} + std::chrono::seconds(1), {}));
  ASSERT_FALSE(result);
  EXPECT_EQ(result.error().GetCode(), Error::kTimeout);
  EXPECT_EQ(Estimate(context), previous);

  Context conflicting;
  AddPose(conflicting, 0);
  AddPrior(conflicting, "a", 0, MakePose(0, 0, 0), Matrix3d::Identity());
  AddPrior(conflicting, "b", 0, MakePose(2, 0, 0), Matrix3d::Identity());
  auto config = PoseConfig();
  config.max_iterations = 1;
  SE2PoseGraphOptimizer limited(std::make_shared<MockMiddleware>(), config);
  EXPECT_FALSE(limited.Execute(conflicting, ComputeBudget::Unlimited()));
  EXPECT_EQ(conflicting.estimates.GetLatest("main"), nullptr);
}

TEST(SE2PoseGraphOptimizerTest, DeadlineDuringExecutionPreservesEstimate) {
  class AdvancingClock : public ClockInterface {
   public:
    TimePoint Now() const override { return TimePoint{} + std::chrono::milliseconds(calls++); }
    mutable int calls = 0;
  } clock;
  Context context;
  AddPose(context, 0);
  AddPose(context, 1);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  AddRelative(context, "edge", 0, 1, MakePose(1, 0, 0), Matrix3d::Identity());
  auto middleware = std::make_shared<MockMiddleware>();
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  SE2PoseGraphOptimizer optimizer(middleware, PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto previous = Estimate(context);
  auto result = optimizer.Execute(context, ComputeBudget(TimePoint{} + std::chrono::milliseconds(9), {}));
  ASSERT_FALSE(result);
  EXPECT_EQ(result.error().GetCode(), Error::kTimeout);
  EXPECT_EQ(Estimate(context), previous);
}

TEST(SE2PoseGraphOptimizerTest, UnobservableNumericalCovarianceDoesNotReplaceEstimate) {
  Context context;
  AddPose(context, 0);
  AddPose(context, 1);
  AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
  AddRelative(context, "well-conditioned", 0, 1, SE2d{}, Matrix3d::Identity());
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto previous = Estimate(context);
  AddPose(context, 2);
  AddRelative(context, "nearly-unobservable", 1, 2, SE2d{}, Matrix3d::Identity() * 1e20);
  auto failed = optimizer.Execute(context, ComputeBudget::Unlimited());
  ASSERT_FALSE(failed);
  EXPECT_EQ(failed.error().GetCode(), Error::kBusy);
  EXPECT_FALSE(optimizer.GetLastFailure().empty());
  EXPECT_EQ(Estimate(context), previous);
  const auto weak = context.dbn.GetConstraint(Identifier{"nearly-unobservable", PoseId(2).timestamp});
  ASSERT_NE(weak, nullptr);
  ASSERT_TRUE(context.dbn.Remove(weak));
  AddRelative(context, "recovered", 1, 2, SE2d{}, Matrix3d::Identity());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  EXPECT_NE(Estimate(context), previous);
  EXPECT_TRUE(optimizer.GetLastFailure().empty());
}

TEST(SE2PoseGraphOptimizerTest, RecursiveFilterReusesPriorAcrossRuns) {
  auto middleware = std::make_shared<MockMiddleware>();
  MockClock clock;
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  EXPECT_CALL(*middleware, CreateRate(::testing::_)).Times(2).WillRepeatedly([&clock](double frequency) {
    return std::make_unique<MockRate>(frequency, &clock);
  });
  struct BusyInput : BayesianOperation {
    Result Execute(Context&, const ComputeBudget&) override { return Err(Error::kBusy); }
  };
  VariablePriorInitializer::Configuration priors;
  priors.specs.push_back({"pose", "se2", {0, 0, 0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
  auto solver = std::make_shared<SE2PoseGraphOptimizer>(middleware, PoseConfig());
  RecursiveFilter::Configuration config;
  config.init_stages.push_back(std::make_shared<VariablePriorInitializer>(middleware, std::move(priors)));
  config.input_stages.push_back(std::make_shared<BusyInput>());
  config.solver_stage = solver;
  config.rate = 10.0;
  RecursiveFilter filter(middleware, std::move(config));

  const auto run = [&] { return filter.Run(ComputeBudget(clock.Now() + std::chrono::milliseconds(50), {})); };
  const auto first = run();
  ASSERT_FALSE(first);
  ASSERT_EQ(first.error(), Error::kTimeout);
  ASSERT_TRUE(solver->GetDiagnostics());
  const auto graph_identity = solver->GetDiagnostics()->graph_identity;

  const auto second = run();
  ASSERT_FALSE(second);
  EXPECT_EQ(second.error(), Error::kTimeout);
  ASSERT_TRUE(solver->GetDiagnostics());
  EXPECT_EQ(solver->GetDiagnostics()->pose_count, 1U);
  EXPECT_EQ(solver->GetDiagnostics()->prior_count, 1U);
  EXPECT_EQ(solver->GetDiagnostics()->graph_identity, graph_identity);
}

TEST(SE2PoseGraphOptimizerTest, RecursiveFilterContinuesAfterRecoverableCovarianceFailure) {
  auto middleware = std::make_shared<MockMiddleware>();
  MockClock clock;
  EXPECT_CALL(*middleware, GetClockInterface()).WillRepeatedly(::testing::Return(&clock));
  EXPECT_CALL(*middleware, CreateRate(::testing::_)).WillOnce([&clock](double frequency) {
    return std::make_unique<MockRate>(frequency, &clock);
  });
  struct Input : BayesianOperation {
    int calls = 0;
    std::shared_ptr<const Estimate_<double>> previous;
    Result Execute(Context& context, const ComputeBudget&) override {
      ++calls;
      if (calls == 1) {
        AddPose(context, 0);
        AddPose(context, 1);
        AddPrior(context, "prior", 0, SE2d{}, Matrix3d::Identity());
        AddRelative(context, "first", 0, 1, SE2d{}, Matrix3d::Identity());
      } else if (calls == 2) {
        previous = context.estimates.GetLatest("main");
        AddPose(context, 2);
        AddRelative(context, "weak", 1, 2, SE2d{}, Matrix3d::Identity() * 1e20);
      } else {
        EXPECT_EQ(context.estimates.GetLatest("main"), previous);
        const auto weak = context.dbn.GetConstraint(Identifier{"weak", PoseId(2).timestamp});
        EXPECT_TRUE(context.dbn.Remove(weak));
        AddRelative(context, "replacement", 1, 2, SE2d{}, Matrix3d::Identity());
      }
      return Ok();
    }
  };
  struct Output : BayesianOperation {
    std_future::stop_source& stop;
    int calls = 0;
    explicit Output(std_future::stop_source& source) : stop(source) {}
    Result Execute(Context& context, const ComputeBudget&) override {
      ++calls;
      EXPECT_NE(context.estimates.GetLatest("main"), nullptr);
      if (calls == 2) {
        stop.request_stop();
      }
      return Ok();
    }
  };
  std_future::stop_source stop;
  auto input = std::make_shared<Input>();
  auto output = std::make_shared<Output>(stop);
  auto solver = std::make_shared<SE2PoseGraphOptimizer>(middleware, PoseConfig());
  RecursiveFilter::Configuration config;
  config.input_stages.push_back(input);
  config.solver_stage = solver;
  config.output_stages.push_back(output);
  config.output_only_after_solve = true;
  config.rate = 10.0;
  RecursiveFilter filter(middleware, std::move(config));
  const auto result = filter.Run(ComputeBudget::Unlimited(stop.get_token()));
  ASSERT_FALSE(result);
  EXPECT_EQ(result.error().GetCode(), Error::kInterrupted);
  EXPECT_EQ(input->calls, 3);
  EXPECT_EQ(output->calls, 2);
  EXPECT_TRUE(solver->GetLastFailure().empty());
}

struct Fixture {
  std::vector<SE2d> truth;
  struct Factor {
    int from;
    int to;
    std::string type;
    SE2d measurement;
    Matrix3d covariance;
  };
  std::vector<Factor> factors;
};

std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

Fixture ReadFixture(const std::string& name) {
  Fixture fixture;
  std::ifstream poses(std::string(POSE_GRAPH_FIXTURE_DIR) + "/" + name + "_poses.csv");
  std::ifstream factors(std::string(POSE_GRAPH_FIXTURE_DIR) + "/" + name + "_factors.csv");
  EXPECT_TRUE(poses.is_open());
  EXPECT_TRUE(factors.is_open());
  std::string line;
  std::getline(poses, line);
  while (std::getline(poses, line)) {
    const auto fields = Split(line);
    if (fields.size() != 8) {
      ADD_FAILURE() << "invalid pose fixture row";
      continue;
    }
    fixture.truth.push_back(MakePose(std::stod(fields[2]), std::stod(fields[3]), std::stod(fields[4])));
  }
  if (!fixture.truth.empty()) {
    const auto origin = fixture.truth.front().inverse();
    for (auto& pose : fixture.truth) {
      pose = origin * pose;
    }
  }
  std::getline(factors, line);
  while (std::getline(factors, line)) {
    const auto fields = Split(line);
    if (fields.size() != 9) {
      ADD_FAILURE() << "invalid factor fixture row";
      continue;
    }
    Matrix3d covariance = Matrix3d::Zero();
    covariance.diagonal() << std::stod(fields[6]), std::stod(fields[7]), std::stod(fields[8]);
    fixture.factors.push_back(
        {std::stoi(fields[0]), std::stoi(fields[1]), fields[2],
         MakePose(std::stod(fields[3]), std::stod(fields[4]), std::stod(fields[5])), covariance});
  }
  return fixture;
}

double TranslationRmse(const OnManifoldEstimate& estimate, const std::vector<SE2d>& truth) {
  double sum = 0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    sum += (EstimatedPose(estimate, static_cast<int>(i)).translation() - truth[i].translation()).squaredNorm();
  }
  return std::sqrt(sum / static_cast<double>(truth.size()));
}

void PopulateFixture(Context& context, const Fixture& fixture, bool loops) {
  for (std::size_t i = 0; i < fixture.truth.size(); ++i) {
    AddPose(context, static_cast<int>(i));
  }
  AddPrior(context, "prior", 0, SE2d{}, 0.01 * Matrix3d::Identity());
  for (std::size_t i = 0; i < fixture.factors.size(); ++i) {
    const auto& factor = fixture.factors[i];
    if (loops || factor.type == "sequential") {
      AddRelative(
          context, "factor-" + std::to_string(i), factor.from, factor.to, factor.measurement, factor.covariance);
    }
  }
}

TEST(SE2PoseGraphOptimizerTest, FrozenFixturesImproveWithSyntheticTrueLoops) {
  for (const std::string name : {"closed_room", "corridor_loop"}) {
    SCOPED_TRACE(name);
    const auto fixture = ReadFixture(name);
    ASSERT_EQ(fixture.truth.size(), 18U);
    Context context;
    PopulateFixture(context, fixture, false);
    SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
    ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
    const auto baseline = Estimate(context);
    ASSERT_NE(baseline, nullptr);
    const double baseline_error = TranslationRmse(*baseline, fixture.truth);
    for (std::size_t i = 0; i < fixture.factors.size(); ++i) {
      const auto& factor = fixture.factors[i];
      if (factor.type != "sequential") {
        AddRelative(
            context, "factor-" + std::to_string(i), factor.from, factor.to, factor.measurement, factor.covariance);
      }
    }
    ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
    const auto optimized = Estimate(context);
    ASSERT_NE(optimized, nullptr);
    EXPECT_LT(TranslationRmse(*optimized, fixture.truth), baseline_error);
    ASSERT_TRUE(optimizer.GetDiagnostics());
    std::cout << name << ": poses=" << optimizer.GetDiagnostics()->pose_count
              << " factors=" << optimizer.GetDiagnostics()->relative_factor_count
              << " iterations=" << optimizer.GetDiagnostics()->iterations
              << " solve_seconds=" << optimizer.GetDiagnostics()->solve_seconds
              << " covariance_seconds=" << optimizer.GetDiagnostics()->covariance_seconds
              << " baseline_rmse=" << baseline_error << " optimized_rmse=" << TranslationRmse(*optimized, fixture.truth)
              << '\n';
    EXPECT_LT(optimizer.GetDiagnostics()->final_cost, optimizer.GetDiagnostics()->initial_cost);
  }
}

TEST(SE2PoseGraphOptimizerTest, FalseLoopReducesSameGraphObjectiveButWorsensTrajectory) {
  const auto fixture = ReadFixture("closed_room");
  ASSERT_EQ(fixture.truth.size(), 18U);
  Context context;
  PopulateFixture(context, fixture, true);
  SE2PoseGraphOptimizer optimizer(std::make_shared<MockMiddleware>(), PoseConfig());
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto baseline = Estimate(context);
  ASSERT_NE(baseline, nullptr);
  const double baseline_error = TranslationRmse(*baseline, fixture.truth);
  const int last = static_cast<int>(fixture.truth.size() - 1);
  const auto false_measurement = fixture.truth.front().inverse() * fixture.truth.back() * MakePose(3, 0, 0);
  AddRelative(context, "false-loop", 0, last, false_measurement, Matrix3d::Identity() * 0.0001);
  ASSERT_TRUE(optimizer.Execute(context, ComputeBudget::Unlimited()));
  const auto optimized = Estimate(context);
  ASSERT_NE(optimized, nullptr);
  ASSERT_TRUE(optimizer.GetDiagnostics());
  std::cout << "false-loop: initial_cost=" << optimizer.GetDiagnostics()->initial_cost
            << " final_cost=" << optimizer.GetDiagnostics()->final_cost << " baseline_rmse=" << baseline_error
            << " optimized_rmse=" << TranslationRmse(*optimized, fixture.truth) << '\n';
  EXPECT_LT(optimizer.GetDiagnostics()->final_cost, optimizer.GetDiagnostics()->initial_cost);
  EXPECT_GT(TranslationRmse(*optimized, fixture.truth), baseline_error);
}

// NOLINTEND(bugprone-unchecked-optional-access)
}  // namespace
