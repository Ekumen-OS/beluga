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
#include <vector>

#include <gtest/gtest.h>

#include <range/v3/view/single.hpp>
#include <range/v3/view/transform.hpp>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/random.hpp>
#include <beluga_estimation/common/std_future.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_estimation/constraints/se2_constant_velocity_kinematic_constraint.hpp>
#include <beluga_estimation/core/identifier.hpp>
#include <beluga_estimation/distributions/normal_distribution.hpp>

#include "beluga_estimation/distribution_test_utils.hpp"

namespace {

// NOLINTNEXTLINE(google-build-using-namespace)
using namespace beluga_estimation;
using beluga_estimation::testing::ComputeEmpiricalStats;
using beluga_estimation::testing::kNumSamples;
using beluga_estimation::testing::kStatTolerance;

template <typename T>
class SE2ConstantVelocityKinematicConstraintTest : public ::testing::Test {};

using TestTypes = ::testing::Types<float, double>;
TYPED_TEST_SUITE(SE2ConstantVelocityKinematicConstraintTest, TestTypes);

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, Variables) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity());

  EXPECT_TRUE(constraint.HasDependentVariables());
  EXPECT_TRUE(constraint.HasConditioningVariables());
  EXPECT_EQ(constraint.DependentVariables().size(), 2);
  EXPECT_EQ(constraint.DependentVariables()[0].name, "pose_j");
  EXPECT_EQ(constraint.DependentVariables()[1].name, "vel_j");
  EXPECT_EQ(constraint.ConditioningVariables().size(), 2);
  EXPECT_EQ(constraint.ConditioningVariables()[0].name, "pose_i");
  EXPECT_EQ(constraint.ConditioningVariables()[1].name, "vel_i");
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, ConstructorRejectsInvalidProcessNoise) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);

  // A zero matrix is not positive definite: the constructor must throw, not abort in an assertion.
  EXPECT_THROW(
      (SE2ConstantVelocityKinematicConstraint_<TypeParam>(
          Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
          Identifier{"vel_j", t1}, Matrix6<TypeParam>::Zero())),
      std::runtime_error);
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, ConstructorRejectsMismatchedTimestamps) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const TimePoint t2 = t0 + std::chrono::seconds(2);

  // The velocity at the source step is stamped differently from its pose.
  EXPECT_THROW(
      (SE2ConstantVelocityKinematicConstraint_<TypeParam>(
          Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t2}, Identifier{"pose_j", t1},
          Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity())),
      std::runtime_error);

  // Same for the target step.
  EXPECT_THROW(
      (SE2ConstantVelocityKinematicConstraint_<TypeParam>(
          Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
          Identifier{"vel_j", t2}, Matrix6<TypeParam>::Identity())),
      std::runtime_error);
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, LogLikelihoodPeakAtExpected) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity());

  // NOLINTBEGIN(readability-identifier-naming)
  const SE2<TypeParam> X_WBi;
  const Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};

  // With X_WBj and t_WBj_Bj at their expected values, likelihood should peak.
  SE2<TypeParam> Mx_WBj = X_WBi * SE2<TypeParam>::exp(t_WBi_Bi * dt);
  const Vector3<TypeParam>& Mt_WBj_Bj = t_WBi_Bi;
  // Offset pose by 1 along x and velocity by 1 along x (Mahalanobis distance = 1 each, identity covariance).
  const Vector2<TypeParam> offset{TypeParam{1}, TypeParam{0}};
  const SE2<TypeParam> X_WBj_offset(SO2<TypeParam>{}, Mx_WBj.translation() + offset);
  const Vector3<TypeParam> t_WBj_Bj_offset = t_WBi_Bi + Vector3<TypeParam>{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};
  // NOLINTEND(readability-identifier-naming)

  const TypeParam ll_expected = constraint.ComputeLogLikelihood(Mx_WBj, Mt_WBj_Bj, X_WBi, t_WBi_Bi);
  const TypeParam ll_offset = constraint.ComputeLogLikelihood(X_WBj_offset, t_WBj_Bj_offset, X_WBi, t_WBi_Bi);

  EXPECT_GT(ll_expected, ll_offset);
  // Difference equals -0.5 * (Mahalanobis_pose^2 + Mahalanobis_vel^2) = -0.5 * (1 + 1) = -1.0.
  EXPECT_NEAR(static_cast<double>(ll_expected - ll_offset), 1.0, 1e-4);
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, TakeSamplesNearExpected) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity() * TypeParam{0.01});

  // NOLINTBEGIN(readability-identifier-naming)
  const SE2<TypeParam> X_WBi;
  const Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};

  SE2<TypeParam> X_WBj_sample;
  Vector3<TypeParam> t_WBj_Bj_sample;

  RandomNumberGenerator rng(42);
  constraint.TakeSamples(
      X_WBi, t_WBi_Bi, ranges::views::single(beluga_estimation::Map<SE2<TypeParam>>(X_WBj_sample.data())),
      ranges::views::single(beluga_estimation::Map<Vector3<TypeParam>>(t_WBj_Bj_sample.data())), rng);

  const SE2<TypeParam> Mx_WBj = X_WBi * SE2<TypeParam>::exp(t_WBi_Bi * dt);
  // NOLINTEND(readability-identifier-naming)
  EXPECT_NEAR(static_cast<double>((Mx_WBj.inverse() * X_WBj_sample).log().norm()), 0.0, 0.5);
  EXPECT_NEAR(static_cast<double>((t_WBj_Bj_sample - t_WBi_Bi).norm()), 0.0, 0.5);
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, CalcMeanCorrectPoseVelocityAndJacobian) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity());

  // NOLINTBEGIN(readability-identifier-naming)
  SE2<TypeParam> X_WBi(SO2<TypeParam>{TypeParam{M_PI / 4.0}}, Vector2<TypeParam>{TypeParam{1}, TypeParam{2}});
  Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};

  std::vector<std_future::span<const TypeParam>> conditioning = {to_view(X_WBi), to_view(t_WBi_Bi)};

  // Mean output: 4 (SE2 ambient) + 3 (velocity) = 7 values
  Vector<TypeParam, 7> mean_buf;
  Matrix6<TypeParam> jac_out;

  constraint.CalcMean(conditioning, to_view(mean_buf), to_view(jac_out));

  const SE2<TypeParam> Mx_BiBj = SE2<TypeParam>::exp(t_WBi_Bi * dt);
  const SE2<TypeParam> Mx_WBj = X_WBi * Mx_BiBj;
  // NOLINTEND(readability-identifier-naming)

  const beluga_estimation::Map<const SE2<TypeParam>> mean_pose(mean_buf.data());
  const beluga_estimation::Map<const Vector3<TypeParam>> mean_vel(mean_buf.data() + 4);

  EXPECT_NEAR(static_cast<double>(mean_pose.translation().x()), static_cast<double>(Mx_WBj.translation().x()), 1e-5);
  EXPECT_NEAR(static_cast<double>(mean_pose.translation().y()), static_cast<double>(Mx_WBj.translation().y()), 1e-5);
  EXPECT_NEAR(static_cast<double>(mean_pose.so2().log()), static_cast<double>(Mx_WBj.so2().log()), 1e-5);
  EXPECT_TRUE(mean_vel.isApprox(t_WBi_Bi, TypeParam{1e-5}));

  // Cross-term d(X_WBj)/d(t_WBi_Bi) = dt * J_r(t_WBi_Bi * dt), BCH: J_r(ξ) ≈ I - ad(ξ)/2.
  const Vector3<TypeParam> tangent = t_WBi_Bi * dt;
  Matrix3<TypeParam> expected_cross = Matrix3<TypeParam>::Identity();
  expected_cross(0, 1) = tangent(2) / TypeParam{2};
  expected_cross(1, 0) = -tangent(2) / TypeParam{2};
  expected_cross(0, 2) = -tangent(1) / TypeParam{2};
  expected_cross(1, 2) = tangent(0) / TypeParam{2};
  expected_cross *= dt;

  EXPECT_TRUE((jac_out.template block<3, 3>(0, 0).isApprox(Mx_BiBj.inverse().Adj(), TypeParam{1e-5})));
  EXPECT_TRUE((jac_out.template block<3, 3>(3, 3).isApprox(Matrix3<TypeParam>::Identity(), TypeParam{1e-5})));
  EXPECT_TRUE((jac_out.template block<3, 3>(0, 3).isApprox(expected_cross, TypeParam{1e-5})));
  EXPECT_TRUE((jac_out.template block<3, 3>(3, 0).isZero(TypeParam{1e-5})));
}

TEST(SE2ConstantVelocityKinematicConstraintJacobianTest, CalcMeanJacobianMatchesFiniteDifference) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::milliseconds(100);
  const SE2ConstantVelocityKinematicConstraint_<double> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6d::Identity());

  // A step of 0.5 m and 0.25 rad, the limit of the documented range.
  // NOLINTBEGIN(readability-identifier-naming)
  const SE2d X_WBi(SO2d(0.3), Vector2d(1.0, 2.0));
  const Vector3d t_WBi_Bi(4.0, 3.0, 2.5);
  SE2d Mx_WBj;
  Vector3d Mt_WBj_Bj;
  // NOLINTEND(readability-identifier-naming)
  Matrix6d jacobian;
  constraint.CalcMean(X_WBi, t_WBi_Bi, Mx_WBj, Mt_WBj_Bj, jacobian);

  // Independent central difference of the mean, with right perturbations of the pose.
  constexpr double kEps = 1e-6;
  const auto perturbed_mean = [&](const Vector6d& delta) {
    SE2d pose;
    Vector3d velocity;
    constraint.CalcMean(X_WBi * SE2d::exp(delta.head<3>()), t_WBi_Bi + delta.tail<3>(), pose, velocity);
    Vector6d difference;
    difference << (Mx_WBj.inverse() * pose).log(), velocity - Mt_WBj_Bj;
    return difference;
  };
  Matrix6d numeric_jacobian;
  for (int j = 0; j < 6; ++j) {
    const Vector6d delta = Vector6d::Unit(j) * kEps;
    numeric_jacobian.col(j) = (perturbed_mean(delta) - perturbed_mean(-delta)) / (2.0 * kEps);
  }

  // Only the pose-velocity block is approximate.
  EXPECT_TRUE(jacobian.leftCols<3>().isApprox(numeric_jacobian.leftCols<3>(), 1e-6));
  EXPECT_TRUE((jacobian.bottomRightCorner<3, 3>().isApprox(numeric_jacobian.bottomRightCorner<3, 3>(), 1e-6)));
  EXPECT_TRUE((jacobian.topRightCorner<3, 3>().isApprox(numeric_jacobian.topRightCorner<3, 3>(), 0.02)));
}

/// Process noise of a 1 s constant velocity step, with unit process noise per second.
template <typename T>
Matrix6<T> CorrelatedProcessNoise() {
  // NOLINTNEXTLINE(readability-identifier-naming)
  const Matrix3<T> I = Matrix3<T>::Identity();
  // NOLINTNEXTLINE(readability-identifier-naming)
  Matrix6<T> Q;
  Q << I * T{4} / T{3}, I / T{2}, I / T{2}, I;
  return Q;
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, CalcCovarianceReturnsProcessNoise) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  // NOLINTNEXTLINE(readability-identifier-naming)
  const Matrix6<TypeParam> Q = CorrelatedProcessNoise<TypeParam>();

  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Q);

  Matrix6<TypeParam> cov_out;
  const std::vector<std_future::span<const TypeParam>> dummy;
  constraint.CalcCovariance(dummy, to_view(cov_out));

  // The cross-covariance blocks are kept.
  EXPECT_TRUE(cov_out.isApprox(Q, TypeParam{1e-6}));
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, LogLikelihoodAccountsForCorrelation) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  // NOLINTBEGIN(readability-identifier-naming)
  const Matrix6<TypeParam> Q = CorrelatedProcessNoise<TypeParam>();
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Q);

  const SE2<TypeParam> X_WBi;
  const Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};
  const SE2<TypeParam> Mx_WBj = X_WBi * SE2<TypeParam>::exp(t_WBi_Bi * dt);

  // Pose and velocity both deviate by 1 along x.
  const Vector2<TypeParam> offset{TypeParam{1}, TypeParam{0}};
  const SE2<TypeParam> X_WBj(SO2<TypeParam>{}, Mx_WBj.translation() + offset);
  const Vector3<TypeParam> t_WBj_Bj = t_WBi_Bi + Vector3<TypeParam>{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};
  // NOLINTEND(readability-identifier-naming)

  // Reference: 6D normal distribution of the residual.
  Vector6<TypeParam> r;
  r << TypeParam{1}, TypeParam{0}, TypeParam{0}, TypeParam{1}, TypeParam{0}, TypeParam{0};
  const NormalDistribution_<TypeParam, 6> reference(Q);
  EXPECT_NEAR(
      static_cast<double>(constraint.ComputeLogLikelihood(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi)),
      static_cast<double>(reference.LogProbability(r)), 1e-4);
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, TakeSamplesPreservesCorrelation) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  // NOLINTBEGIN(readability-identifier-naming)
  const Matrix6<TypeParam> Q = CorrelatedProcessNoise<TypeParam>();
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Q);

  const SE2<TypeParam> X_WBi;
  const Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};
  const SE2<TypeParam> Mx_WBj = X_WBi * SE2<TypeParam>::exp(t_WBi_Bi * dt);

  std::vector<SE2<TypeParam>> X_WBj_samples(kNumSamples);
  std::vector<Vector3<TypeParam>> t_WBj_Bj_samples(kNumSamples);
  // NOLINTEND(readability-identifier-naming)
  RandomNumberGenerator rng(42);
  constraint.TakeSamples(
      X_WBi, t_WBi_Bi,
      ranges::views::transform(
          X_WBj_samples, [](SE2<TypeParam>& pose) { return beluga_estimation::Map<SE2<TypeParam>>(pose.data()); }),
      ranges::views::transform(
          t_WBj_Bj_samples,
          [](Vector3<TypeParam>& vel) { return beluga_estimation::Map<Vector3<TypeParam>>(vel.data()); }),
      rng);

  // The noise covariance matches Q, cross-covariance included.
  std::vector<Vector6<TypeParam>> noise_samples(kNumSamples);
  for (std::size_t i = 0; i < kNumSamples; ++i) {
    noise_samples[i] << (Mx_WBj.inverse() * X_WBj_samples[i]).log(), t_WBj_Bj_samples[i] - t_WBi_Bi;
  }
  const auto covariance = ComputeEmpiricalStats(noise_samples).second;
  EXPECT_TRUE(covariance.isApprox(Q, TypeParam{kStatTolerance}));
}

TYPED_TEST(SE2ConstantVelocityKinematicConstraintTest, CalcResidualZeroWhenAtExpected) {
  const TimePoint t0{};
  const TimePoint t1 = t0 + std::chrono::seconds(1);
  const auto dt = TypeParam{1.0};
  const SE2ConstantVelocityKinematicConstraint_<TypeParam> constraint(
      Identifier{"c"}, Identifier{"pose_i", t0}, Identifier{"vel_i", t0}, Identifier{"pose_j", t1},
      Identifier{"vel_j", t1}, Matrix6<TypeParam>::Identity());

  // NOLINTBEGIN(readability-identifier-naming)
  SE2<TypeParam> X_WBi;
  Vector3<TypeParam> t_WBi_Bi{{TypeParam{1}, TypeParam{0}, TypeParam{0}}};
  SE2<TypeParam> X_WBj = X_WBi * SE2<TypeParam>::exp(t_WBi_Bi * dt);
  Vector3<TypeParam> t_WBj_Bj = t_WBi_Bi;
  // NOLINTEND(readability-identifier-naming)

  std::vector<std_future::span<const TypeParam>> conditioning = {to_view(X_WBi), to_view(t_WBi_Bi)};
  std::vector<std_future::span<const TypeParam>> dependent = {to_view(X_WBj), to_view(t_WBj_Bj)};

  Vector6<TypeParam> residual;

  constraint.CalcResidual(dependent, conditioning, to_view(residual));

  // The residual dimension must match the constraint's residual size.
  EXPECT_EQ(constraint.ResidualSize(), static_cast<std::size_t>(residual.size()));

  EXPECT_NEAR(static_cast<double>(residual.norm()), 0.0, 1e-5);
}

}  // namespace
