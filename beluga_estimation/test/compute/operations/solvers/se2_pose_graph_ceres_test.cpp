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

#include <array>
#include <chrono>
#include <cmath>

#include <ceres/ceres.h>
#include <gtest/gtest.h>

#include <beluga_estimation/constraints/se2_normal_pose_constraint.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_prior_constraint.hpp>
#include <beluga_estimation/distributions/se2_normal_distribution.hpp>
#include <beluga_estimation/middleware/clock_interface.hpp>

#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_ceres.hpp>
#include <beluga_estimation/compute/operations/solvers/se2_pose_graph_ceres_manifold.hpp>

namespace {
using namespace beluga_estimation;  // NOLINT(google-build-using-namespace)

SE2d MakePose(double x, double y, double yaw) {
  return SE2d(Sophus::SO2d::exp(yaw), Eigen::Vector2d{x, y});
}

TEST(SE2PoseGraphCeresTest, ResidualWhiteningAndJacobianMatchIndependentCalculations) {
  const auto measurement = MakePose(0.7, -0.4, 0.18);
  Matrix3d covariance;
  covariance << 0.4, 0.1, 0.02, 0.1, 0.5, -0.03, 0.02, -0.03, 0.2;
  const auto whitening_result = pose_graph_detail::Whitening(covariance);
  ASSERT_TRUE(whitening_result);
  const Matrix3d& whitening = *whitening_result;
  EXPECT_TRUE((whitening.transpose() * whitening).isApprox(covariance.inverse(), 1e-12));
  EXPECT_FALSE(pose_graph_detail::Whitening(Matrix3d::Zero()));
  const auto source = pose_graph_detail::Parameters(MakePose(1.0, -2.0, 3.13));
  const auto target = pose_graph_detail::Parameters(MakePose(-0.2, 1.3, -3.12));
  const std::array<const double*, 2> params{source.data(), target.data()};
  const ceres::AutoDiffCostFunction<pose_graph_detail::RelativeResidual, 3, 3, 3> cost(
      new pose_graph_detail::RelativeResidual{measurement, whitening});
  Vector3d residual;
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> source_jacobian;
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> target_jacobian;
  std::array<double*, 2> jacobians{source_jacobian.data(), target_jacobian.data()};
  ASSERT_TRUE(cost.Evaluate(params.data(), residual.data(), jacobians.data()));

  const SE2d source_pose = pose_graph_detail::Pose(source.data());
  const SE2d target_pose = pose_graph_detail::Pose(target.data());
  const SE2NormalPoseConstraint constraint(
      Identifier{"edge", TimePoint{}}, Identifier{"pose", TimePoint{}},
      Identifier{"pose", TimePoint{} + std::chrono::seconds{1}}, SE2NormalDistribution(measurement, covariance));
  Vector3d beluga_residual;
  constraint.CalcResidual(target_pose, source_pose, beluga_residual);
  EXPECT_TRUE(residual.isApprox(whitening * beluga_residual, 1e-12));
  EXPECT_NEAR(residual.squaredNorm(), beluga_residual.dot(covariance.inverse() * beluga_residual), 1e-10);

  const pose_graph_detail::RightSE2Manifold manifold;
  constexpr double epsilon = 1e-6;
  for (int block = 0; block < 2; ++block) {
    const auto& original = block == 0 ? source : target;
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> plus_jacobian;
    ASSERT_TRUE(manifold.PlusJacobian(original.data(), plus_jacobian.data()));
    const Matrix3d analytic = (block == 0 ? source_jacobian : target_jacobian) * plus_jacobian;
    Matrix3d numeric;
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
      Vector3d delta = Vector3d::Zero();
      delta[coordinate] = epsilon;
      std::array<double, 3> plus;
      std::array<double, 3> minus;
      ASSERT_TRUE(manifold.Plus(original.data(), delta.data(), plus.data()));
      delta[coordinate] = -epsilon;
      ASSERT_TRUE(manifold.Plus(original.data(), delta.data(), minus.data()));
      const std::array<const double*, 2> plus_params{
          block == 0 ? plus.data() : source.data(), block == 1 ? plus.data() : target.data()};
      const std::array<const double*, 2> minus_params{
          block == 0 ? minus.data() : source.data(), block == 1 ? minus.data() : target.data()};
      Vector3d plus_residual;
      Vector3d minus_residual;
      ASSERT_TRUE(cost.Evaluate(plus_params.data(), plus_residual.data(), nullptr));
      ASSERT_TRUE(cost.Evaluate(minus_params.data(), minus_residual.data(), nullptr));
      numeric.col(coordinate) = (plus_residual - minus_residual) / (2 * epsilon);
    }
    EXPECT_TRUE(analytic.isApprox(numeric, 1e-6)) << analytic << "\n" << numeric;
  }
  const Vector3d increment(0.02, -0.03, 0.05);
  std::array<double, 3> wrapped;
  ASSERT_TRUE(manifold.Plus(source.data(), increment.data(), wrapped.data()));
  Vector3d recovered;
  ASSERT_TRUE(manifold.Minus(wrapped.data(), source.data(), recovered.data()));
  EXPECT_TRUE(recovered.isApprox(increment, 1e-12));

  const ceres::AutoDiffCostFunction<pose_graph_detail::PriorResidual, 3, 3> prior_cost(
      new pose_graph_detail::PriorResidual{measurement, whitening});
  const std::array<const double*, 1> prior_params{target.data()};
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> prior_jacobian;
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> plus_jacobian;
  std::array<double*, 1> prior_jacobians{prior_jacobian.data()};
  ASSERT_TRUE(prior_cost.Evaluate(prior_params.data(), residual.data(), prior_jacobians.data()));
  const SE2NormalPosePriorConstraint prior(
      Identifier{"prior", TimePoint{}}, Identifier{"pose", TimePoint{} + std::chrono::seconds{1}},
      SE2NormalDistribution(measurement, covariance));
  prior.CalcResidual(target_pose, beluga_residual);
  EXPECT_TRUE(residual.isApprox(whitening * beluga_residual, 1e-12));
  ASSERT_TRUE(manifold.PlusJacobian(target.data(), plus_jacobian.data()));
  Matrix3d prior_numeric;
  for (int coordinate = 0; coordinate < 3; ++coordinate) {
    Vector3d delta = Vector3d::Zero();
    delta[coordinate] = epsilon;
    std::array<double, 3> plus;
    std::array<double, 3> minus;
    ASSERT_TRUE(manifold.Plus(target.data(), delta.data(), plus.data()));
    delta[coordinate] = -epsilon;
    ASSERT_TRUE(manifold.Plus(target.data(), delta.data(), minus.data()));
    const std::array<const double*, 1> plus_params{plus.data()};
    const std::array<const double*, 1> minus_params{minus.data()};
    Vector3d plus_residual;
    Vector3d minus_residual;
    ASSERT_TRUE(prior_cost.Evaluate(plus_params.data(), plus_residual.data(), nullptr));
    ASSERT_TRUE(prior_cost.Evaluate(minus_params.data(), minus_residual.data(), nullptr));
    prior_numeric.col(coordinate) = (plus_residual - minus_residual) / (2 * epsilon);
  }
  EXPECT_TRUE((prior_jacobian * plus_jacobian).isApprox(prior_numeric, 1e-6));
}

TEST(SE2PoseGraphCeresTest, SolvesGraphWithoutDBNAndReturnsJointCovariance) {
  // Rotate the graph so ambient and right tangent covariance blocks differ.
  const auto prior_pose = MakePose(1, -2, std::acos(-1.0) / 2.0);
  const auto relative_pose = MakePose(1, 0, 0);
  pose_graph_detail::CeresProblem input;
  input.initial_poses = {prior_pose, prior_pose * MakePose(2, 0, 0)};
  input.priors.push_back({0, prior_pose, Matrix3d::Identity()});
  input.relative.push_back({0, 1, relative_pose, Matrix3d::Identity()});
  auto result = pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr);
  ASSERT_TRUE(result) << result.error();
  pose_graph_detail::CeresSolverConfiguration dense_config;
  dense_config.covariance_algorithm = pose_graph_detail::CovarianceAlgorithm::kDenseSVD;
  dense_config.max_covariance_poses = 2;
  dense_config.linear_solver = pose_graph_detail::LinearSolverType::kDenseQR;
  auto dense = pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr, dense_config);
  ASSERT_TRUE(dense) << dense.error();
  EXPECT_TRUE(result->covariance.isApprox(dense->covariance, 1e-9));
  pose_graph_detail::CeresSolverConfiguration small_limit;
  small_limit.max_covariance_poses = 1;
  EXPECT_FALSE(pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr, small_limit));
  pose_graph_detail::CeresSolverConfiguration bad_tolerance;
  bad_tolerance.function_tolerance = 0.0;
  EXPECT_FALSE(pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr, bad_tolerance));
  ASSERT_EQ(result->poses.size(), 2U);
  EXPECT_TRUE(result->poses[0].params().isApprox(prior_pose.params(), 1e-8));
  EXPECT_TRUE(result->poses[1].params().isApprox((prior_pose * relative_pose).params(), 1e-8));
  EXPECT_LT(result->final_cost, result->initial_cost);
  ASSERT_EQ(result->covariance.rows(), 6);
  ASSERT_EQ(result->covariance.cols(), 6);
  const Matrix3d transport = relative_pose.inverse().Adj();
  EXPECT_TRUE((result->covariance.block<3, 3>(0, 0).isApprox(Matrix3d::Identity(), 1e-8)));
  EXPECT_TRUE((result->covariance.block<3, 3>(0, 3).isApprox(transport.transpose(), 1e-8)));
  EXPECT_TRUE(
      (result->covariance.block<3, 3>(3, 3).isApprox(transport * transport.transpose() + Matrix3d::Identity(), 1e-8)));
}

TEST(SE2PoseGraphCeresTest, RejectsInvalidInputAndHonorsCancellation) {
  pose_graph_detail::CeresProblem input;
  input.initial_poses = {SE2d{}};
  EXPECT_FALSE(pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr));
  input.priors.push_back({0, SE2d{}, Matrix3d::Identity()});
  input.initial_poses.emplace_back();
  auto disconnected = pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr);
  ASSERT_FALSE(disconnected);
  EXPECT_EQ(disconnected.error().GetDescription(), "Ceres pose graph is disconnected");
  input.initial_poses.pop_back();
  input.relative.push_back({0, 1, SE2d{}, Matrix3d::Identity()});
  auto invalid = pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(), nullptr);
  ASSERT_FALSE(invalid);
  EXPECT_EQ(invalid.error().GetDescription(), "Ceres pose graph relative factor is invalid");
  input.relative.clear();
  std_future::stop_source source;
  source.request_stop();
  auto interrupted = pose_graph_detail::SolveCeres(input, ComputeBudget::Unlimited(source.get_token()), nullptr);
  ASSERT_FALSE(interrupted);
  EXPECT_EQ(interrupted.error().GetCode(), Error::kInterrupted);
}

TEST(SE2PoseGraphCeresTest, RequiresClockAndHonorsDeadline) {
  class ExpiredClock : public ClockInterface {
   public:
    [[nodiscard]] TimePoint Now() const override { return TimePoint{} + std::chrono::seconds{2}; }
  } clock;
  pose_graph_detail::CeresProblem input;
  input.initial_poses = {SE2d{}};
  input.priors.push_back({0, SE2d{}, Matrix3d::Identity()});
  const ComputeBudget budget(TimePoint{} + std::chrono::seconds{1}, {});
  auto missing_clock = pose_graph_detail::SolveCeres(input, budget, nullptr);
  ASSERT_FALSE(missing_clock);
  EXPECT_EQ(missing_clock.error().GetDescription(), "Ceres pose graph requires a clock for a deadline");
  auto expired = pose_graph_detail::SolveCeres(input, budget, &clock);
  ASSERT_FALSE(expired);
  EXPECT_EQ(expired.error().GetCode(), Error::kTimeout);
}

}  // namespace
