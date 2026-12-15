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
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <beluga_estimation/experimental/ndt2d_scan_matcher.hpp>
#include <beluga_estimation/synthetic_scan_pair.hpp>

namespace {

using beluga_estimation::Matrix2d;
using beluga_estimation::Matrix3d;
using beluga_estimation::RandomNumberGenerator;
using beluga_estimation::SE2;
using beluga_estimation::SE2d;
using beluga_estimation::SE2f;
using beluga_estimation::SO2;
using beluga_estimation::SO2d;
using beluga_estimation::SO2f;
using beluga_estimation::Vector2;
using beluga_estimation::Vector2d;
using beluga_estimation::Vector3d;
using beluga_estimation::experimental::Ndt2dScanMatch;
using beluga_estimation::experimental::Ndt2dScanMatcher;
using beluga_estimation::experimental::Ndt2dScanMatcher_;
using beluga_estimation::experimental::Ndt2dScanMatcherConfiguration;
using beluga_estimation::experimental::Ndt2dScanMatcherConfiguration_;
using beluga_estimation::experimental::Ndt2dTermination;
using beluga_estimation::experimental::PlanarScanMatchOutcome;
using beluga_estimation::experimental::PlanarScanView;
using beluga_estimation::testing::MakeSyntheticScanPair;
using beluga_estimation::testing::MakeSyntheticScene;
using beluga_estimation::testing::SyntheticScene;
using Outcome = PlanarScanMatchOutcome;
using Termination = Ndt2dTermination;

constexpr double kMissingDiagnostic = std::numeric_limits<double>::quiet_NaN();

TEST(Ndt2dScanMatcher, ImprovesAlignmentFromNearbyGuessAndIsRepeatable) {
  const Ndt2dScanMatcher matcher;
  RandomNumberGenerator generator(42);
  for (const double yaw : {0.12, 3.15}) {
    const SE2d truth(SO2d(yaw), Vector2d(0.2, -0.1));
    const auto scans = MakeSyntheticScanPair(SyntheticScene::kDenseRoom, truth, generator);
    const SE2d guess = truth * SE2d(SO2d(0.018), Vector2d(0.04, -0.05));
    const auto result = matcher.MatchWithDiagnostics(scans.reference, scans.target, guess);
    ASSERT_TRUE(result.match.reference_T_target);
    const auto error = (truth.inverse() * result.match.reference_T_target.value_or(SE2d{})).log();
    EXPECT_EQ(result.match.outcome, Outcome::kConverged) << error.transpose();
    EXPECT_LT(error.head<2>().norm(), 0.035);
    EXPECT_LT(std::abs(error.z()), 0.01);
    EXPECT_GT(result.match.diagnostics.iteration_count, 0U);
    ASSERT_TRUE(result.translation_geometry_ratio);
    EXPECT_GT(result.translation_geometry_ratio.value_or(kMissingDiagnostic), 0.1);
    ASSERT_TRUE(result.objective_curvature_ratio);
    EXPECT_GT(result.objective_curvature_ratio.value_or(kMissingDiagnostic), 1e-6);
    EXPECT_FALSE(result.has_shared_rotational_symmetry);

    const auto repeated = matcher.Match(scans.reference, scans.target, guess);
    ASSERT_TRUE(repeated.reference_T_target);
    EXPECT_TRUE(repeated.reference_T_target.value_or(SE2d{}).matrix().isApprox(
        result.match.reference_T_target.value_or(SE2d{}).matrix(), 1e-12));
    EXPECT_EQ(repeated.diagnostics.score, result.match.diagnostics.score);
    EXPECT_EQ(repeated.outcome, result.match.outcome);
  }
}

// Evaluate a fixed pose through the public API by stopping before the first update.
Ndt2dScanMatch EvaluateFixedPose(
    PlanarScanView<double> reference,
    PlanarScanView<double> target,
    const SE2d& pose,
    Ndt2dScanMatcherConfiguration config = {}) {
  config.translation_tolerance_m = 100.0;
  config.rotation_tolerance_rad = 100.0;
  return Ndt2dScanMatcher(config).MatchWithDiagnostics(reference, target, pose);
}

TEST(Ndt2dScanMatcher, DetectsUnobservableYawInIsotropicCells) {
  constexpr double radius = 0.125;
  std::vector<Vector2d> circle;
  for (int i = 0; i < 8; ++i) {
    const double angle = i * M_PI / 4.;
    circle.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
  }
  // Every rotated point stays in the same four cells. Their covariance is
  // (radius² / 2) I, so each Gaussian response is exp(-1) at every yaw.
  for (const double yaw : {-1.2, 0.0, 0.3, 1.7, 3.0}) {
    const SE2d pose(SO2d(yaw), Vector2d::Zero());
    const auto fixed = EvaluateFixedPose(circle, circle, pose);
    ASSERT_TRUE(fixed.match.diagnostics.score);
    EXPECT_NEAR(fixed.match.diagnostics.score.value_or(kMissingDiagnostic), std::exp(-1.0), 1e-14);
    EXPECT_EQ(fixed.populated_cell_count, 4U);
    EXPECT_EQ(fixed.match.diagnostics.correspondence_count, 8U);
  }
  const SE2d guess(SO2d(0.3), Vector2d::Zero());
  const auto result = Ndt2dScanMatcher{}.MatchWithDiagnostics(circle, circle, guess);
  EXPECT_EQ(result.termination, Termination::kConverged);
  EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
  EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
  ASSERT_TRUE(result.geometry_ratio);
  ASSERT_TRUE(result.translation_geometry_ratio);
  EXPECT_NEAR(result.geometry_ratio.value_or(kMissingDiagnostic), radius * radius, 1e-12);
  EXPECT_NEAR(result.translation_geometry_ratio.value_or(kMissingDiagnostic), 1.0, 1e-12);
  ASSERT_TRUE(result.objective_curvature_ratio);
  EXPECT_NEAR(result.objective_curvature_ratio.value_or(kMissingDiagnostic), 0.0, 1e-12);
  EXPECT_TRUE(result.has_shared_rotational_symmetry);
  ASSERT_TRUE(result.match.reference_T_target);
  EXPECT_TRUE(result.match.reference_T_target.value_or(SE2d{}).matrix().isApprox(guess.matrix(), 1e-12));
}

// Left rotation of the projected points about a reference-frame center.
SE2d RotateAbout(const SE2d& pose, const Vector2d& center, double angle) {
  const SO2d rotation(angle);
  return SE2d(rotation * pose.so2(), center + rotation * (pose.translation() - center));
}

TEST(Ndt2dScanMatcher, DetectsOffCenterRotationSymmetryAtApproximateConvergence) {
  const Vector2d center(-0.1, 0.0);
  const std::array<Vector2d, 4> corners{
      Vector2d(-0.18, -0.08), Vector2d(-0.18, 0.08), Vector2d(-0.02, -0.08), Vector2d(-0.02, 0.08)};
  const std::array<SE2d, 2> frames{SE2d{}, SE2d(SO2d(0.45), Vector2d(0.06, 0.04))};
  for (const auto& frame : frames) {
    const Vector2d reference_center = frame * center;
    std::array<Vector2d, 4> reference;
    std::array<Vector2d, 6> target;
    std::array<Vector2<float>, 4> reference_float;
    std::array<Vector2<float>, 6> target_float;
    for (std::size_t i = 0; i < reference.size(); ++i) {
      reference[i] = frame * corners[i];
      reference_float[i] = reference[i].cast<float>();
    }
    for (std::size_t i = 0; i < target.size(); ++i) {
      const double angle = static_cast<double>(i) * M_PI / 3.0;
      target[i] = frame * Vector2d(center + 0.04 * Vector2d(std::cos(angle), std::sin(angle)));
      target_float[i] = target[i].cast<float>();
    }
    for (const double dx : {0.0, 0.0005, -0.0005}) {
      SCOPED_TRACE(dx);
      const SE2d guess = frame * SE2d(SO2d{}, Vector2d(dx, 0.0)) * frame.inverse();
      const auto result = Ndt2dScanMatcher{}.MatchWithDiagnostics(reference, target, guess);
      EXPECT_EQ(result.termination, Termination::kConverged);
      EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
      EXPECT_TRUE(result.has_shared_rotational_symmetry);
      if (frame.translation().isZero() && dx > 0.0) {
        EXPECT_GT(
            result.objective_curvature_ratio.value_or(kMissingDiagnostic),
            Ndt2dScanMatcherConfiguration{}.min_geometry_ratio);
      }
      EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
      EXPECT_EQ(result.populated_cell_count, 4U);
      EXPECT_EQ(result.match.diagnostics.correspondence_count, target.size());
      ASSERT_TRUE(result.match.reference_T_target);
      EXPECT_TRUE(result.match.reference_T_target.value_or(SE2d{}).matrix().isApprox(guess.matrix(), 1e-12));

      // These coupled motions keep all points in their cells. Check the score
      // against the independently known isotropic Gaussian at the initial pose.
      double analytic_score = 0.0;
      for (const auto& point : target) {
        analytic_score += std::exp(-(guess * point - reference_center).squaredNorm() / (2.0 * 0.0064));
      }
      analytic_score /= static_cast<double>(target.size());
      EXPECT_NEAR(result.match.diagnostics.score.value_or(kMissingDiagnostic), analytic_score, 1e-14);
      for (const double angle : {-0.6, -0.25, 0.25, 0.6}) {
        const auto fixed = EvaluateFixedPose(reference, target, RotateAbout(guess, reference_center, angle));
        EXPECT_EQ(fixed.termination, Termination::kConverged);
        EXPECT_EQ(fixed.match.diagnostics.iteration_count, 0U);
        EXPECT_EQ(fixed.match.diagnostics.correspondence_count, target.size());
        EXPECT_NEAR(fixed.match.diagnostics.score.value_or(kMissingDiagnostic), analytic_score, 1e-14);
      }

      const auto single =
          Ndt2dScanMatcher_<float>{}.MatchWithDiagnostics(reference_float, target_float, guess.cast<float>());
      EXPECT_EQ(single.termination, Termination::kConverged);
      EXPECT_EQ(single.match.outcome, Outcome::kDegenerate);
      EXPECT_TRUE(single.has_shared_rotational_symmetry);
      EXPECT_EQ(single.match.diagnostics.iteration_count, 0U);
      EXPECT_EQ(single.match.diagnostics.correspondence_count, target.size());
    }
  }
}

template <typename T>
std::vector<Vector2<T>> GaussianCorners(const Vector2<T>& center, double half_x, double half_y) {
  std::vector<Vector2<T>> reference;
  for (const double sign_x : {-1.0, 1.0}) {
    for (const double sign_y : {-1.0, 1.0}) {
      reference.emplace_back(center + Vector2<T>(static_cast<T>(sign_x * half_x), static_cast<T>(sign_y * half_y)));
    }
  }
  return reference;
}

template <typename T>
std::vector<Vector2<T>> OrbitSamples(const Vector2<T>& center, double radius) {
  std::vector<Vector2<T>> target;
  for (int i = 0; i < 6; ++i) {
    const double angle = i * M_PI / 3.0;
    target.emplace_back(
        center + Vector2<T>(static_cast<T>(radius * std::cos(angle)), static_cast<T>(radius * std::sin(angle))));
  }
  return target;
}

template <typename T>
struct SampledOrbitFixture {
  Vector2<T> center;
  std::vector<Vector2<T>> reference;
  std::vector<Vector2<T>> target;

  SampledOrbitFixture(T center_x, T radius, T left_x)
      : center(center_x, T{0}),
        reference{
            center,
            {center_x - T{2} * radius, T{0}},
            {center_x + radius, std::sqrt(T{3}) * radius},
            {center_x + radius, -std::sqrt(T{3}) * radius}},
        target{center} {
    for (int i = 1; i <= 6; ++i) {
      const T y = radius * static_cast<T>(i) / T{6};
      target.emplace_back(left_x, -y);
      target.emplace_back(left_x, y);
    }
  }
};

TEST(Ndt2dScanMatcher, DetectsSampledRotationWithoutSharedModelSymmetry) {
  const Ndt2dScanMatcher matcher;
  const Ndt2dScanMatcherConfiguration config;
  for (const int variant : {0, 1, 2}) {
    SCOPED_TRACE(variant);
    // Binary fractions keep the translated fixture equivalent in the
    // represented coordinates. A quarter turn changes the target frame.
    const double shift = variant == 2 ? 1.0 : 0.0;
    auto scans = variant == 0 ? SampledOrbitFixture<double>(0.2501, 0.01, 0.2498)
                              : SampledOrbitFixture<double>(0.2501220703125 + shift, 0.0078125, 0.249755859375 + shift);
    const SE2d guess = variant == 2 ? SE2d(SO2d(M_PI / 2.0), Vector2d(0.0625, -0.03125)) : SE2d{};
    for (auto& point : scans.target) {
      point = guess.inverse() * point;
    }
    if (shift != 0.0) {
      std::reverse(scans.reference.begin(), scans.reference.end());
      std::reverse(scans.target.begin(), scans.target.end());
    }

    const auto result = matcher.MatchWithDiagnostics(scans.reference, scans.target, guess);
    EXPECT_EQ(result.termination, Termination::kConverged);
    EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
    EXPECT_TRUE(result.has_sampled_rotational_symmetry);
    EXPECT_FALSE(result.has_shared_rotational_symmetry);
    EXPECT_GT(result.rotational_information_ratio.value_or(kMissingDiagnostic), config.min_geometry_ratio);
    EXPECT_GT(result.objective_curvature_ratio.value_or(kMissingDiagnostic), config.min_geometry_ratio);
    EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
    EXPECT_EQ(result.match.diagnostics.correspondence_count, scans.target.size());
    ASSERT_TRUE(result.match.reference_T_target);
    EXPECT_TRUE(result.match.reference_T_target.value_or(SE2d{}).matrix().isApprox(guess.matrix(), 1e-12));

    for (const double angle : {-0.019, -0.010, -0.005, 0.005, 0.010, 0.019}) {
      const auto pose = RotateAbout(guess, scans.center, angle);
      const auto fixed = EvaluateFixedPose(scans.reference, scans.target, pose);
      EXPECT_EQ(fixed.match.diagnostics.iteration_count, 0U);
      EXPECT_EQ(fixed.match.diagnostics.correspondence_count, scans.target.size());
      EXPECT_NEAR(
          fixed.match.diagnostics.score.value_or(kMissingDiagnostic),
          result.match.diagnostics.score.value_or(kMissingDiagnostic), 1e-14);
      for (const auto& point : scans.target) {
        const Vector2d before = guess * point;
        const Vector2d after = pose * point;
        for (const double offset : {-0.25, 0.25}) {
          EXPECT_EQ(std::floor(before.x() - offset), std::floor(after.x() - offset));
          EXPECT_EQ(std::floor(before.y() - offset), std::floor(after.y() - offset));
        }
      }
    }
  }

  // Binary-fraction x coordinates preserve the split and covariance in float.
  const SampledOrbitFixture<float> single(0.2501220703125F, 0.0078125F, 0.249755859375F);
  const auto result = Ndt2dScanMatcher_<float>{}.MatchWithDiagnostics(single.reference, single.target, SE2f{});
  EXPECT_EQ(result.termination, Termination::kConverged);
  EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
  EXPECT_TRUE(result.has_sampled_rotational_symmetry);
  EXPECT_FALSE(result.has_shared_rotational_symmetry);
  EXPECT_EQ(result.match.diagnostics.correspondence_count, single.target.size());
}

TEST(Ndt2dScanMatcher, MovingAnAnisotropicSampleBreaksTheSampledOrbit) {
  SampledOrbitFixture<double> scans(0.2501, 0.01, 0.2498);
  scans.target.front().y() = 0.002;
  const auto initial = EvaluateFixedPose(scans.reference, scans.target, SE2d{});
  const auto orbit = EvaluateFixedPose(scans.reference, scans.target, RotateAbout(SE2d{}, scans.center, 0.01));
  EXPECT_EQ(initial.match.diagnostics.iteration_count, 0U);
  EXPECT_EQ(orbit.match.diagnostics.iteration_count, 0U);
  EXPECT_EQ(orbit.match.diagnostics.correspondence_count, scans.target.size());
  EXPECT_FALSE(initial.has_sampled_rotational_symmetry);
  EXPECT_GT(
      std::abs(
          orbit.match.diagnostics.score.value_or(kMissingDiagnostic) -
          initial.match.diagnostics.score.value_or(kMissingDiagnostic)),
      1e-7);
}

TEST(Ndt2dScanMatcher, ModelThresholdCanRejectPositiveSampledCurvature) {
  const Ndt2dScanMatcherConfiguration config;
  for (const double width : {0.0804, 0.08051}) {
    SCOPED_TRACE(width);
    constexpr double height = 0.08;
    const auto reference = GaussianCorners(Vector2d(0.0, 0.0), width, height);
    std::vector<Vector2d> target;
    for (const double x : {0.03, 0.04, 0.05}) {
      target.emplace_back(-x, 0.0);
      target.emplace_back(x, 0.0);
    }
    const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(reference, target, SE2d{});
    EXPECT_EQ(result.termination, Termination::kConverged);
    EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
    EXPECT_FALSE(result.has_sampled_rotational_symmetry);
    EXPECT_FALSE(result.has_shared_rotational_symmetry);
    const double score = result.match.diagnostics.score.value_or(kMissingDiagnostic);
    for (const double yaw : {-0.12, 0.12}) {
      const auto orbit = EvaluateFixedPose(reference, target, SE2d(SO2d(yaw), Vector2d::Zero()));
      EXPECT_EQ(orbit.match.diagnostics.iteration_count, 0U);
      EXPECT_LT(orbit.match.diagnostics.score.value_or(kMissingDiagnostic), score - 1e-5);
    }

    // At identity the mixed yaw derivatives vanish by reflection. For a point
    // on x, its yaw curvature is w*x²*(p_y - p_x). The solver scale is p_y*S.
    const double p_x = 1.0 / (width * width);
    const double p_y = 1.0 / (height * height);
    double weighted_radius_squared = 0.0;
    for (const auto& point : target) {
      const double radius_squared = point.squaredNorm();
      weighted_radius_squared += radius_squared * std::exp(-0.5 * p_x * radius_squared);
    }
    const double expected = (p_y - p_x) * weighted_radius_squared / (p_y * score * static_cast<double>(target.size()));
    EXPECT_GT(expected, config.min_geometry_ratio);
    EXPECT_NEAR(result.objective_curvature_ratio.value_or(kMissingDiagnostic), expected, 1e-12);
    const double model_ratio = result.rotational_information_ratio.value_or(kMissingDiagnostic);
    if (width < 0.0805) {
      EXPECT_LT(model_ratio, config.min_geometry_ratio);
      EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
    } else {
      EXPECT_GT(model_ratio, config.min_geometry_ratio);
      EXPECT_EQ(result.match.outcome, Outcome::kConverged);
    }
  }
}

template <typename T>
void CheckTranslatedGaussianFit() {
  constexpr double half_width = 11.0 / 1024.0;
  const Ndt2dScanMatcher_<T> matcher;
  for (const T cx : {T{-1}, T{-2}, T{-3}, T{2}}) {
    const Vector2<T> center(cx, T{0});
    const auto corners = GaussianCorners(center, half_width, half_width);
    const auto target = OrbitSamples(center, 0.008);
    std::array<std::size_t, 4> order{0, 1, 2, 3};
    do {
      SCOPED_TRACE(cx);
      const std::array<Vector2<T>, 4> reference{
          corners[order[0]], corners[order[1]], corners[order[2]], corners[order[3]]};
      for (const double dx : {-0.0005, 0.0005}) {
        const SE2<T> guess(SO2<T>{}, Vector2<T>(static_cast<T>(dx), T{0}));
        const auto result = matcher.MatchWithDiagnostics(reference, target, guess);
        EXPECT_EQ(result.termination, Termination::kConverged);
        EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
        EXPECT_TRUE(result.has_shared_rotational_symmetry);
        EXPECT_EQ(result.populated_cell_count, 4U);
        EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
        EXPECT_EQ(result.match.diagnostics.correspondence_count, target.size());
        ASSERT_TRUE(result.match.reference_T_target);

        // Use the actually represented scan and projected coordinates.
        double score = 0.0;
        for (const auto& point : target) {
          const Vector2<T> projected = guess * point;
          score += std::exp(
              -(projected.template cast<double>() - center.template cast<double>()).squaredNorm() /
              (2.0 * half_width * half_width));
        }
        EXPECT_NEAR(
            result.match.diagnostics.score.value_or(std::numeric_limits<T>::quiet_NaN()),
            score / static_cast<double>(target.size()), 16 * std::numeric_limits<T>::epsilon());
      }
    } while (std::next_permutation(order.begin(), order.end()));
    const auto anisotropic =
        matcher.MatchWithDiagnostics(GaussianCorners(center, 13.0 / 1024.0, half_width), target, SE2<T>{});
    EXPECT_EQ(anisotropic.termination, Termination::kConverged);
    EXPECT_FALSE(anisotropic.has_shared_rotational_symmetry);
  }
}

TEST(Ndt2dScanMatcher, IsotropicFitSurvivesCellTranslationsAndSamplePermutations) {
  CheckTranslatedGaussianFit<double>();
  CheckTranslatedGaussianFit<float>();
}

TEST(Ndt2dScanMatcher, NegligibleResponsesCannotRestoreRotationalInformation) {
  const Vector2d center(-0.1, 0.0);
  const Vector2d second_center(0.9, 0.0);
  auto reference = GaussianCorners(center, 0.08, 0.08);
  const auto second_reference = GaussianCorners(second_center, 0.02, 0.02);
  reference.insert(reference.end(), second_reference.begin(), second_reference.end());
  const auto ring = OrbitSamples(center, 0.04);
  const SE2d guess(SO2d{}, Vector2d(0.0005, 0.0));
  const Ndt2dScanMatcherConfiguration config;
  const Ndt2dScanMatcher matcher(config);
  const auto symmetric = matcher.MatchWithDiagnostics(reference, ring, guess);
  EXPECT_TRUE(symmetric.has_shared_rotational_symmetry);
  EXPECT_EQ(symmetric.match.outcome, Outcome::kDegenerate);

  // The response grows by moving one point through the second Gaussian
  // while leaving the model and the original six points unchanged.
  double ring_precision_sum = 0.0;
  for (const auto& point : ring) {
    constexpr double variance = 0.08 * 0.08;
    ring_precision_sum += std::exp(-(guess * point - center).squaredNorm() / (2.0 * variance)) / variance;
  }
  double previous_ratio = 0.0;
  for (const double x : {1.1, 1.03, 1.015, 1.0, 0.98, 0.94}) {
    SCOPED_TRACE(x);
    auto target = ring;
    target.emplace_back(x, 0.0);
    const auto fixed = EvaluateFixedPose(reference, target, guess);
    EXPECT_EQ(fixed.match.diagnostics.iteration_count, 0U);
    EXPECT_FALSE(fixed.has_shared_rotational_symmetry);
    ASSERT_TRUE(fixed.rotational_information_ratio);
    const double ratio = fixed.rotational_information_ratio.value_or(kMissingDiagnostic);
    EXPECT_GT(ratio, previous_ratio);
    previous_ratio = ratio;

    // Two isotropic centers one metre apart reduce the model bound to the
    // variance of a two-point distribution weighted by response precision.
    constexpr double variance = 0.02 * 0.02;
    const double residual = x + guess.translation().x() - second_center.x();
    const double second_weight = std::exp(-residual * residual / (2.0 * variance));
    const double fraction = second_weight / (ring_precision_sum * variance + second_weight);
    const double expected = fraction * (1.0 - fraction);
    EXPECT_NEAR(ratio / expected, 1.0, 1e-9);
    if (x >= 1.0) {
      EXPECT_EQ(fixed.match.diagnostics.correspondence_count, ring.size());
    }
    if (x > 1.0) {
      EXPECT_LT(ratio, config.min_geometry_ratio);
      EXPECT_EQ(fixed.match.outcome, Outcome::kDegenerate);
    }
  }

  auto target = ring;
  target.emplace_back(1.1, 0.0);
  const auto weak = matcher.MatchWithDiagnostics(reference, target, guess);
  EXPECT_EQ(weak.termination, Termination::kConverged);
  EXPECT_EQ(weak.match.outcome, Outcome::kDegenerate);
  EXPECT_FALSE(weak.has_shared_rotational_symmetry);
  EXPECT_FALSE(weak.has_sampled_rotational_symmetry);
  ASSERT_TRUE(weak.match.reference_T_target);
  EXPECT_TRUE(weak.match.reference_T_target.value_or(SE2d{}).matrix().isApprox(guess.matrix(), 1e-12));
  EXPECT_EQ(weak.match.diagnostics.iteration_count, 0U);
  EXPECT_EQ(weak.match.diagnostics.correspondence_count, ring.size());
  EXPECT_GT(weak.objective_curvature_ratio.value_or(kMissingDiagnostic), config.min_geometry_ratio);
  for (const double angle : {-0.12, 0.12}) {
    const auto orbit = EvaluateFixedPose(reference, target, RotateAbout(guess, center, angle));
    EXPECT_EQ(orbit.match.diagnostics.iteration_count, 0U);
    EXPECT_NEAR(
        orbit.match.diagnostics.score.value_or(kMissingDiagnostic),
        weak.match.diagnostics.score.value_or(kMissingDiagnostic), 1e-14);
  }

  target.back().x() = 0.94;
  const auto informative = matcher.MatchWithDiagnostics(reference, target, guess);
  EXPECT_EQ(informative.termination, Termination::kConverged);
  EXPECT_EQ(informative.match.outcome, Outcome::kConverged);
  EXPECT_EQ(informative.match.diagnostics.correspondence_count, target.size());
  EXPECT_GT(informative.rotational_information_ratio.value_or(kMissingDiagnostic), config.min_geometry_ratio);
}

TEST(Ndt2dScanMatcher, DistinguishesNearIsotropyFromInformativeAnisotropy) {
  const Vector2d center(-0.1, 0.0);
  const auto target = OrbitSamples(center, 0.04);
  const SE2d guess(SO2d{}, Vector2d(0.0005, 0.0));
  const Ndt2dScanMatcherConfiguration config;
  const Ndt2dScanMatcher matcher(config);
  for (const double half_width : {0.0800000001, 0.10}) {
    SCOPED_TRACE(half_width);
    constexpr double half_height = 0.08;
    const auto reference = GaussianCorners(center, half_width, half_height);
    const auto result = matcher.MatchWithDiagnostics(reference, target, guess);
    EXPECT_EQ(result.termination, Termination::kConverged);
    EXPECT_FALSE(result.has_shared_rotational_symmetry);
    ASSERT_TRUE(result.rotational_information_ratio);
    const double ratio = result.rotational_information_ratio.value_or(kMissingDiagnostic);
    const double variance_gap = half_width * half_width - half_height * half_height;
    const double expected = variance_gap * variance_gap / (half_width * half_width);
    EXPECT_NEAR(ratio / expected, 1.0, 1e-5);

    const auto at_guess = EvaluateFixedPose(reference, target, guess);
    const auto rotated = EvaluateFixedPose(reference, target, RotateAbout(guess, center, 0.12));
    EXPECT_EQ(at_guess.match.diagnostics.iteration_count, 0U);
    EXPECT_EQ(rotated.match.diagnostics.iteration_count, 0U);
    const double change = std::abs(
        at_guess.match.diagnostics.score.value_or(kMissingDiagnostic) -
        rotated.match.diagnostics.score.value_or(kMissingDiagnostic));
    if (half_width < 0.09) {
      EXPECT_LT(ratio, config.min_geometry_ratio);
      EXPECT_GT(result.objective_curvature_ratio.value_or(kMissingDiagnostic), config.min_geometry_ratio);
      EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
      EXPECT_LT(change, 1e-14);
    } else {
      EXPECT_GT(ratio, config.min_geometry_ratio);
      EXPECT_GT(change, 1e-9);
    }
  }
}

TEST(Ndt2dScanMatcher, ConvergesWithDistinctIsotropicCenters) {
  const Vector2d first_center(-0.1, 0.0);
  std::vector<Vector2d> reference;
  std::vector<Vector2d> target;
  for (const Vector2d& center : {first_center, Vector2d(0.9, 0.0)}) {
    for (const double x : {-0.08, 0.08}) {
      for (const double y : {-0.08, 0.08}) {
        reference.emplace_back(center + Vector2d(x, y));
      }
    }
    for (int i = 0; i < 6; ++i) {
      const double angle = i * M_PI / 3.0;
      target.emplace_back(center + 0.04 * Vector2d(std::cos(angle), std::sin(angle)));
    }
  }
  const SE2d guess(SO2d(0.01), Vector2d(0.006, -0.004));
  const auto result = Ndt2dScanMatcher{}.MatchWithDiagnostics(reference, target, guess);
  EXPECT_EQ(result.termination, Termination::kConverged);
  EXPECT_EQ(result.match.outcome, Outcome::kConverged);
  EXPECT_FALSE(result.has_shared_rotational_symmetry);
  EXPECT_FALSE(result.has_sampled_rotational_symmetry);
  EXPECT_EQ(result.populated_cell_count, 8U);
  EXPECT_GT(result.match.diagnostics.iteration_count, 0U);
  EXPECT_EQ(result.match.diagnostics.correspondence_count, target.size());
  ASSERT_TRUE(result.match.reference_T_target);
  const auto estimate = result.match.reference_T_target.value_or(SE2d{});
  EXPECT_LT(estimate.log().norm(), 0.003);
  const auto rotated = EvaluateFixedPose(reference, target, RotateAbout(estimate, first_center, 0.08));
  EXPECT_EQ(rotated.match.diagnostics.iteration_count, 0U);
  EXPECT_EQ(rotated.match.diagnostics.correspondence_count, target.size());
  EXPECT_LT(
      rotated.match.diagnostics.score.value_or(kMissingDiagnostic),
      result.match.diagnostics.score.value_or(kMissingDiagnostic) - 0.1);
}

TEST(Ndt2dScanMatcher, ObjectiveCurvatureMatchesFixedCellScoreDifferences) {
  const std::array<Vector2d, 4> reference{
      Vector2d(-0.1, -0.06), Vector2d(-0.1, 0.06), Vector2d(0.1, -0.06), Vector2d(0.1, 0.06)};
  const std::array<Vector2d, 4> target{
      Vector2d(-0.04, -0.02), Vector2d(-0.04, 0.02), Vector2d(0.04, -0.02), Vector2d(0.04, 0.02)};
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = 4;
  constexpr double step = 1e-3;
  const auto fixed_score = [&](double yaw) {
    const auto result = EvaluateFixedPose(reference, target, SE2d(SO2d(yaw), Vector2d::Zero()), config);
    return result.match.diagnostics.score.value_or(kMissingDiagnostic);
  };
  // Reflection symmetry makes yaw a Hessian eigenvector. Its curvature is
  // weakest for these targets. The largest solver diagonal is the y precision
  // times the score, using the same normalization for both derivatives.
  const double center = fixed_score(0.0);
  const double negative_yaw_curvature = (2.0 * center - fixed_score(step) - fixed_score(-step)) / (step * step);
  const double solver_scale = center / (0.06 * 0.06);
  const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(reference, target, SE2d{});
  EXPECT_EQ(result.match.outcome, Outcome::kConverged);
  ASSERT_TRUE(result.objective_curvature_ratio);
  EXPECT_NEAR(
      result.objective_curvature_ratio.value_or(kMissingDiagnostic), negative_yaw_curvature / solver_scale, 1e-9);
}

TEST(Ndt2dScanMatcher, ObjectiveCurvatureIncludesMixedTranslationYawDerivatives) {
  const std::array<Vector2d, 4> reference{
      Vector2d(-0.12, -0.075), Vector2d(-0.12, 0.075), Vector2d(0.12, -0.075), Vector2d(0.12, 0.075)};
  const std::array<Vector2d, 4> target{
      Vector2d(-0.065, 0.0), Vector2d(-0.065, 0.03), Vector2d(0.025, 0.0), Vector2d(0.025, 0.03)};
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = target.size();
  const SE2d pose(SO2d(0.3), Vector2d(0.007, 0.006));
  const Matrix2d rotation = pose.so2().matrix();
  const auto score = [&](const Vector3d& delta) {
    const SE2d perturbed(SO2d(pose.so2().log() + delta.z()), pose.translation() + rotation * delta.head<2>());
    const auto result = EvaluateFixedPose(reference, target, perturbed, config);
    EXPECT_EQ(result.match.diagnostics.iteration_count, 0U);
    EXPECT_EQ(result.match.diagnostics.correspondence_count, target.size());
    return result.match.diagnostics.score.value_or(kMissingDiagnostic);
  };

  constexpr double step = 1e-4;
  const double center_score = score(Vector3d::Zero());
  Matrix3d curvature;
  for (Eigen::Index row = 0; row < 3; ++row) {
    const Vector3d x = step * Vector3d::Unit(row);
    curvature(row, row) = (2.0 * center_score - score(x) - score(-x)) / (step * step);
    for (Eigen::Index col = 0; col < row; ++col) {
      const Vector3d y = step * Vector3d::Unit(col);
      curvature(row, col) = -(score(x + y) - score(x - y) - score(-x + y) + score(-x - y)) / (4.0 * step * step);
      curvature(col, row) = curvature(row, col);
    }
  }
  EXPECT_GT((curvature.topRightCorner<2, 1>().norm()), 1.0);
  // All four cells fit the same diagonal covariance. The largest solver
  // diagonal is translational because the points are close to the origin.
  const Matrix2d precision = Vector2d(1.0 / (0.12 * 0.12), 1.0 / (0.075 * 0.075)).asDiagonal();
  const double solver_scale = center_score * (rotation.transpose() * precision * rotation).diagonal().maxCoeff();
  const Eigen::SelfAdjointEigenSolver<Matrix3d> spectrum(curvature, Eigen::EigenvaluesOnly);
  ASSERT_EQ(spectrum.info(), Eigen::Success);
  const auto fixed = EvaluateFixedPose(reference, target, pose, config);
  EXPECT_FALSE(fixed.has_shared_rotational_symmetry);
  ASSERT_TRUE(fixed.objective_curvature_ratio);
  EXPECT_NEAR(
      fixed.objective_curvature_ratio.value_or(kMissingDiagnostic), spectrum.eigenvalues().minCoeff() / solver_scale,
      1e-8);
}

const std::vector<Vector2d> kBacktrackingScan{{0.404, 0.012},  {0.122, -0.059}, {0.282, 0.148},  {0.277, 0.053},
                                              {0.308, -0.042}, {0.115, 0.071},  {0.266, -0.021}, {0.438, 0.006}};

TEST(Ndt2dScanMatcher, BacktracksAcrossCellBoundaries) {
  const SE2d guess(SO2d(-0.00445), Vector2d(-0.04605, 0.01607));
  // Independently calculated from the initial cells and damped normal equations.
  const Vector3d proposal(-0.01235143, 0.00984654, -0.01463157);
  const SE2d full = guess * SE2d::exp(proposal);
  const SE2d half = guess * SE2d::exp(0.5 * proposal);
  const auto initial = EvaluateFixedPose(kBacktrackingScan, kBacktrackingScan, guess);
  const auto full_score = EvaluateFixedPose(kBacktrackingScan, kBacktrackingScan, full);
  const auto half_score = EvaluateFixedPose(kBacktrackingScan, kBacktrackingScan, half);
  for (const auto* evaluation : {&initial, &full_score, &half_score}) {
    ASSERT_TRUE(evaluation->match.diagnostics.score);
    EXPECT_EQ(evaluation->match.diagnostics.correspondence_count, kBacktrackingScan.size());
  }
  EXPECT_LT(
      full_score.match.diagnostics.score.value_or(kMissingDiagnostic),
      initial.match.diagnostics.score.value_or(kMissingDiagnostic));
  EXPECT_GT(
      half_score.match.diagnostics.score.value_or(kMissingDiagnostic),
      initial.match.diagnostics.score.value_or(kMissingDiagnostic));
  // The point at x=0.308 crosses the +quarter-cell boundary only at full scale.
  EXPECT_GT((guess * kBacktrackingScan[4]).x(), 0.25);
  EXPECT_LT((full * kBacktrackingScan[4]).x(), 0.25);
  EXPECT_GT((half * kBacktrackingScan[4]).x(), 0.25);

  Ndt2dScanMatcherConfiguration config;
  config.max_iterations = 1;
  const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(kBacktrackingScan, kBacktrackingScan, guess);
  EXPECT_EQ(result.termination, Termination::kIterationLimit);
  EXPECT_EQ(result.match.diagnostics.iteration_count, 1U);
  ASSERT_TRUE(result.match.reference_T_target);
  EXPECT_LT((half.inverse() * result.match.reference_T_target.value_or(SE2d{})).log().norm(), 1e-7);
  EXPECT_EQ(result.match.diagnostics.correspondence_count, half_score.match.diagnostics.correspondence_count);
  ASSERT_TRUE(result.match.diagnostics.score);
  EXPECT_NEAR(
      result.match.diagnostics.score.value_or(kMissingDiagnostic),
      half_score.match.diagnostics.score.value_or(kMissingDiagnostic), 1e-8);
}

TEST(Ndt2dScanMatcher, RetainsLastEvaluationWhenAllBacktrackingScalesLoseScore) {
  const SE2d guess(SO2d(-0.03235), Vector2d(-0.02732, -0.00419));
  Ndt2dScanMatcherConfiguration config;
  config.max_iterations = 1;
  const auto first = Ndt2dScanMatcher(config).MatchWithDiagnostics(kBacktrackingScan, kBacktrackingScan, guess);
  ASSERT_EQ(first.termination, Termination::kIterationLimit);
  ASSERT_TRUE(first.match.reference_T_target);
  const auto accepted_pose = first.match.reference_T_target.value_or(SE2d{});
  ASSERT_TRUE(first.match.diagnostics.score);
  const SE2d expected(SO2d(-0.02697191141), Vector2d(-0.02832074428, -0.00176863204));
  EXPECT_LT((expected.inverse() * accepted_pose).log().norm(), 1e-8);
  // Independently calculated proposal at the last accepted pose.
  const Vector3d proposal(-0.00490664501, 0.01037453610, 0.01340065595);
  for (int i = 0; i < 8; ++i) {
    const SE2d trial = accepted_pose * SE2d::exp(std::ldexp(1.0, -i) * proposal);
    const auto evaluation = EvaluateFixedPose(kBacktrackingScan, kBacktrackingScan, trial);
    ASSERT_TRUE(evaluation.match.diagnostics.score);
    EXPECT_EQ(evaluation.match.diagnostics.correspondence_count, kBacktrackingScan.size());
    EXPECT_LT(
        evaluation.match.diagnostics.score.value_or(kMissingDiagnostic),
        first.match.diagnostics.score.value_or(kMissingDiagnostic));
  }
  const auto result = Ndt2dScanMatcher{}.MatchWithDiagnostics(kBacktrackingScan, kBacktrackingScan, guess);
  EXPECT_EQ(result.termination, Termination::kNoImprovement);
  EXPECT_EQ(result.match.outcome, Outcome::kNoConvergence);
  EXPECT_EQ(result.match.diagnostics.iteration_count, 1U);
  ASSERT_TRUE(result.match.reference_T_target);
  EXPECT_TRUE(result.match.reference_T_target.value_or(SE2d{}).matrix().isApprox(accepted_pose.matrix(), 1e-12));
  EXPECT_EQ(result.match.diagnostics.score, first.match.diagnostics.score);
  EXPECT_EQ(result.match.diagnostics.correspondence_count, first.match.diagnostics.correspondence_count);
  EXPECT_EQ(result.match.diagnostics.inlier_fraction, first.match.diagnostics.inlier_fraction);
  EXPECT_EQ(result.geometry_ratio, first.geometry_ratio);
  EXPECT_EQ(result.translation_geometry_ratio, first.translation_geometry_ratio);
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
  EXPECT_GT(result.match.diagnostics.score.value_or(kMissingDiagnostic), 0.0);
  EXPECT_LT(result.match.diagnostics.score.value_or(kMissingDiagnostic), 0.25);
}

TEST(Ndt2dScanMatcher, LooksUpBothSidesOfQuarterCellBoundaries) {
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = 1;
  for (const double boundary_x : {-0.25, 0.25}) {
    for (const double boundary_y : {-0.25, 0.25}) {
      const Vector2d boundary(boundary_x, boundary_y);
      const std::array<Vector2d, 4> reference{
          boundary - Vector2d(0.01, 0.01), boundary - Vector2d(0.03, 0.01), boundary - Vector2d(0.01, 0.03),
          boundary - Vector2d(0.03, 0.03)};
      for (const double side_x : {-1.0, 0.0, 1.0}) {
        for (const double side_y : {-1.0, 0.0, 1.0}) {
          const std::array<Vector2d, 1> target{Vector2d{
              std::nextafter(boundary_x, boundary_x + side_x), std::nextafter(boundary_y, boundary_y + side_y)}};
          const auto result = EvaluateFixedPose(reference, target, SE2d{}, config);
          const double contributing_grids = (side_x < 0.0 ? 2.0 : 1.0) * (side_y < 0.0 ? 2.0 : 1.0);
          EXPECT_EQ(result.populated_cell_count, 4U);
          EXPECT_EQ(result.match.diagnostics.correspondence_count, 1U);
          ASSERT_TRUE(result.match.diagnostics.score);
          // Each populated cell has the same mean and variance (0.01 m)².
          EXPECT_NEAR(
              result.match.diagnostics.score.value_or(kMissingDiagnostic), std::exp(-4.0) * contributing_grids / 4.0,
              1e-14);
        }
      }
    }
  }
}

TEST(Ndt2dScanMatcher, RegularizesThinAndNearlySingularCells) {
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = 1;
  config.min_cell_variance_m2 = 1e-4;
  config.min_cell_eigenvalue_ratio = 0.04;
  for (const double height : {0.0, 1e-6}) {
    for (const double width : {0.02, 0.1}) {
      const std::array<Vector2d, 4> reference{
          Vector2d(-width, -height), Vector2d(-width, height), Vector2d(width, -height), Vector2d(width, height)};
      const double variance_floor = width < 0.05 ? 1e-4 : 4e-4;
      const std::array<Vector2d, 1> target{Vector2d(0.0, std::sqrt(variance_floor))};
      const auto result = EvaluateFixedPose(reference, target, SE2d{}, config);
      EXPECT_EQ(result.populated_cell_count, 4U);
      EXPECT_EQ(result.match.diagnostics.correspondence_count, 1U);
      EXPECT_EQ(result.match.outcome, Outcome::kDegenerate);
      ASSERT_TRUE(result.match.diagnostics.score);
      EXPECT_NEAR(result.match.diagnostics.score.value_or(kMissingDiagnostic), std::exp(-0.5), 1e-13);
      ASSERT_TRUE(result.translation_geometry_ratio);
      EXPECT_NEAR(result.translation_geometry_ratio.value_or(kMissingDiagnostic), 0.0, 1e-12);
    }
  }
}

TEST(Ndt2dScanMatcher, RightTangentPointJacobianMatchesFiniteDifferences) {
  const SE2d pose(SO2d(0.67), Vector2d(0.12, -0.21));
  const Vector2d point(0.19, -0.08);
  const Matrix2d rotation = pose.so2().matrix();
  const auto jacobian = beluga_estimation::experimental::detail::Ndt2dPointJacobian(rotation, point);
  constexpr double epsilon = 1e-6;
  for (Eigen::Index axis = 0; axis < 3; ++axis) {
    Vector3d delta = Vector3d::Zero();
    delta[axis] = epsilon;
    const Vector2d plus = (pose * SE2d::exp(delta)) * point;
    const Vector2d minus = (pose * SE2d::exp(-delta)) * point;
    EXPECT_TRUE(jacobian.col(axis).isApprox((plus - minus) / (2.0 * epsilon), 1e-9));
  }
}

TEST(Ndt2dScanMatcher, NumericalFailureHasNoCandidate) {
  const std::array<Vector2d, 4> line{
      Vector2d(-0.1, 0.0), Vector2d(-0.05, 0.0), Vector2d(0.05, 0.0), Vector2d(0.1, 0.0)};
  Ndt2dScanMatcherConfiguration config;
  config.min_supported_points = 1;
  // Each precision is finite, but the accumulated normal information overflows.
  config.min_cell_variance_m2 = 1e-308;
  config.min_cell_eigenvalue_ratio = 1e-307;
  const auto result = Ndt2dScanMatcher(config).MatchWithDiagnostics(line, line, SE2d{});
  EXPECT_EQ(result.populated_cell_count, 4U);
  EXPECT_EQ(result.match.outcome, Outcome::kNumericalFailure);
  EXPECT_EQ(result.termination, Termination::kNumericalFailure);
  EXPECT_FALSE(result.match.reference_T_target);
}

TEST(Ndt2dScanMatcher, RejectsWeakDirectionOfCleanAndNoisyCorridors) {
  const Ndt2dScanMatcher matcher;
  const auto walls = MakeSyntheticScene<double>(SyntheticScene::kDenseCorridor);
  const auto clean = matcher.MatchWithDiagnostics(walls, walls, SE2d{});
  EXPECT_EQ(clean.match.outcome, Outcome::kDegenerate);
  ASSERT_TRUE(clean.translation_geometry_ratio);
  EXPECT_NEAR(clean.translation_geometry_ratio.value_or(kMissingDiagnostic), 0.0, 1e-12);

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
  EXPECT_FALSE(noisy.has_shared_rotational_symmetry);
  ASSERT_TRUE(noisy.objective_curvature_ratio);
  EXPECT_NEAR(noisy.objective_curvature_ratio.value_or(kMissingDiagnostic), 1.15e-4, 3e-5);
  ASSERT_TRUE(noisy.translation_geometry_ratio);
  ASSERT_TRUE(noisy.match.diagnostics.inlier_fraction);
  EXPECT_LT(noisy.translation_geometry_ratio.value_or(kMissingDiagnostic), 1e-3);
  EXPECT_GT(noisy.match.diagnostics.inlier_fraction.value_or(kMissingDiagnostic), 0.95);
  ASSERT_TRUE(noisy.match.reference_T_target);
  const Vector2d truth(0.18, 0.04);
  EXPECT_NEAR((noisy.match.reference_T_target.value_or(SE2d{}).translation() - truth).norm(), 0.0643, 0.003);
  EXPECT_NEAR(noisy.match.reference_T_target.value_or(SE2d{}).so2().log(), 0.020, 0.003);
  ASSERT_TRUE(noisy.match.diagnostics.score);
  EXPECT_NEAR(noisy.match.diagnostics.score.value_or(kMissingDiagnostic), 0.487, 0.01);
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
  EXPECT_LT(result.match.reference_T_target.value_or(SE2d{}).log().norm(), guess.log().norm());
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
