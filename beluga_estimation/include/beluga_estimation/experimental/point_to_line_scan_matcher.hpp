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

#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/experimental/planar_scan_matcher.hpp>

namespace beluga_estimation::experimental {

/// Configuration in meters/radians. Valid configuration is a construction precondition.
template <typename T>
struct PointToLineScanMatcherConfiguration_ {
  std::size_t max_iterations{40};      ///< Maximum SE(2) updates.
  std::size_t max_points{4096};        ///< Per-scan input limit, bounding quadratic searches.
  T normal_radius{0.4};                ///< Maximum distance of the five PCA neighbors.
  T max_line_eigenvalue_ratio{0.1};    ///< Maximum minor/major PCA eigenvalue ratio.
  T max_correspondence_distance{0.5};  ///< Euclidean association gate.
  T min_inlier_fraction{0.4};          ///< Fraction of all target points with valid associations.
  T max_rmse{0.05};                    ///< Maximum final point-to-line RMSE, not pose accuracy.
  T min_information_ratio{1e-6};       ///< Minimum scaled information eigenvalue ratio.
  T translation_tolerance{1e-3};       ///< Right-tangent update stopping tolerance (1 mm).
  T rotation_tolerance{5e-4};          ///< Angular update stopping tolerance (0.029 degrees).
};

/**
 * @brief Deterministic local, linearized point-to-line ICP (not exact PLICP).
 *
 * Five-neighbor PCA normals reject non-line-like reference neighborhoods.
 * Distance-gated correspondences and scaled information rank checks precede
 * right-multiplicative SE(2) updates. At least six correspondences are required.
 * Score is final point-to-line RMSE in meters (lower is better), not confidence.
 * Convergence plus support/RMSE gates does not establish global correctness.
 * No covariance is estimated. Inputs must be deskewed into their scan frames.
 *
 * Brute-force normal construction costs O(N^2), each update O(N*M); storage
 * is O(N+M). All workspace is call-local; independent calls are thread-safe.
 */
template <typename T>
class PointToLineScanMatcher_ final : public PlanarScanMatcher_<T> {
  using Outcome = PlanarScanMatchOutcome;
  using View = PlanarScanView<T>;
  using Result = PlanarScanMatchResult_<T>;

 public:
  /// @brief Construct a matcher with finite positive distances/tolerances.
  /// @pre Counts and fractions satisfy the documented bounds.
  /// @throws std::runtime_error If the configuration violates those bounds.
  explicit PointToLineScanMatcher_(PointToLineScanMatcherConfiguration_<T> configuration = {})
      : config_(configuration) {
    const auto positive = [](T value) { return std::isfinite(value) && value > T{0}; };
    BELUGA_ESTIMATION_DEMAND(
        config_.max_iterations > 0 && config_.max_points >= 6 && positive(config_.normal_radius) &&
            positive(config_.max_correspondence_distance) && positive(config_.max_rmse) &&
            positive(config_.translation_tolerance) && positive(config_.rotation_tolerance) &&
            positive(config_.min_inlier_fraction) && config_.min_inlier_fraction <= T{1} &&
            positive(config_.max_line_eigenvalue_ratio) && config_.max_line_eigenvalue_ratio < T{1} &&
            positive(config_.min_information_ratio) && config_.min_information_ratio < T{1},
        "Invalid point-to-line matcher configuration");
  }

  /// @copydoc PlanarScanMatcher_::Match
  Result Match(View reference, View target, const SE2<T>& guess) const override {
    Result result;
    if (reference.empty() || target.empty() || reference.size() > config_.max_points ||
        target.size() > config_.max_points || !guess.matrix().allFinite()) {
      return result;
    }
    for (const auto scan : {reference, target}) {
      for (const auto& point : scan) {
        // Avoid overflow in distance products and subsequent normal equations.
        if (!point.allFinite() || point.cwiseAbs().maxCoeff() > T{1e6}) {
          return result;
        }
      }
    }
    if (reference.size() < 6 || target.size() < 6) {
      result.outcome = Outcome::kRejected;
      return result;
    }
    const auto normals = Normals(reference);
    auto pose = guess;
    bool small_update = false;
    for (std::size_t iteration = 0;; ++iteration) {
      Matrix3<T> information = Matrix3<T>::Zero();
      Vector3<T> gradient = Vector3<T>::Zero();
      T squared_error{0};
      std::size_t count{0};
      for (const auto& point : target) {
        const Vector2<T> transformed = pose * point;
        T best = config_.max_correspondence_distance * config_.max_correspondence_distance;
        std::size_t nearest = reference.size();
        for (std::size_t index = 0; index < reference.size(); ++index) {
          const T distance = (transformed - reference[index]).squaredNorm();
          if (distance < best) {
            best = distance;
            nearest = index;
          }
        }
        if (nearest == reference.size() || normals[nearest].isZero()) {
          continue;
        }
        const auto& normal = normals[nearest];
        const T residual = normal.dot(transformed - reference[nearest]);
        const Vector2<T> local_normal = pose.so2().inverse() * normal;
        const Vector3<T> jacobian(
            local_normal.x(), local_normal.y(), -local_normal.x() * point.y() + local_normal.y() * point.x());
        information.noalias() += jacobian * jacobian.transpose();
        gradient.noalias() += jacobian * residual;
        squared_error += residual * residual;
        ++count;
      }
      result.reference_T_target = pose;
      result.diagnostics.iteration_count = iteration;
      result.diagnostics.correspondence_count = count;
      result.diagnostics.inlier_fraction = T(count) / T(target.size());
      if (!information.allFinite() || !gradient.allFinite() || !std::isfinite(squared_error)) {
        return NumericalFailure(result);
      }
      if (count < 6 || T(count) / T(target.size()) < config_.min_inlier_fraction) {
        result.outcome = Outcome::kRejected;
        return result;
      }
      result.diagnostics.score = std::sqrt(squared_error / T(count));
      const Vector3<T> scale = information.diagonal().cwiseMax(T{1e-20}).cwiseSqrt().cwiseInverse();
      Eigen::SelfAdjointEigenSolver<Matrix3<T>> eigen(scale.asDiagonal() * information * scale.asDiagonal());
      if (eigen.info() != Eigen::Success) {
        return NumericalFailure(result);
      }
      if (eigen.eigenvalues()(0) <= config_.min_information_ratio * eigen.eigenvalues()(2)) {
        result.outcome = Outcome::kDegenerate;
        return result;
      }
      if (small_update || iteration == config_.max_iterations) {
        result.outcome =
            small_update ? (*result.diagnostics.score <= config_.max_rmse ? Outcome::kConverged : Outcome::kRejected)
                         : Outcome::kNoConvergence;
        return result;
      }
      const Vector3<T> update = information.ldlt().solve(-gradient);
      if (!update.allFinite()) {
        return NumericalFailure(result);
      }
      pose = pose * SE2<T>::exp(update);
      if (!pose.matrix().allFinite()) {
        return NumericalFailure(result);
      }
      small_update = update.template head<2>().norm() <= config_.translation_tolerance &&
                     std::abs(update(2)) <= config_.rotation_tolerance;
    }
  }

 private:
  static Result NumericalFailure(Result result) {
    result.outcome = Outcome::kNumericalFailure;
    result.reference_T_target.reset();
    return result;
  }

  std::vector<Vector2<T>> Normals(View reference) const {
    std::vector<Vector2<T>> normals(reference.size(), Vector2<T>::Zero());
    std::vector<std::pair<T, std::size_t>> neighbors(reference.size());
    for (std::size_t index = 0; index < reference.size(); ++index) {
      for (std::size_t other = 0; other < reference.size(); ++other) {
        neighbors[other] = {(reference[index] - reference[other]).squaredNorm(), other};
      }
      std::partial_sort(neighbors.begin(), neighbors.begin() + 5, neighbors.end());
      if (neighbors[4].first > config_.normal_radius * config_.normal_radius) {
        continue;
      }
      Vector2<T> mean = Vector2<T>::Zero();
      for (std::size_t k = 0; k < 5; ++k) {
        mean += reference[neighbors[k].second] / T{5};
      }
      Matrix2<T> covariance = Matrix2<T>::Zero();
      for (std::size_t k = 0; k < 5; ++k) {
        const Vector2<T> centered = reference[neighbors[k].second] - mean;
        covariance.noalias() += centered * centered.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Matrix2<T>> eigen(covariance);
      if (eigen.info() == Eigen::Success && eigen.eigenvalues()(1) > T{1e-10} &&
          eigen.eigenvalues()(0) <= config_.max_line_eigenvalue_ratio * eigen.eigenvalues()(1)) {
        normals[index] = eigen.eigenvectors().col(0);
      }
    }
    return normals;
  }
  PointToLineScanMatcherConfiguration_<T> config_;
};

using PointToLineScanMatcherConfiguration = PointToLineScanMatcherConfiguration_<DefaultScalar>;
using PointToLineScanMatcher = PointToLineScanMatcher_<DefaultScalar>;

}  // namespace beluga_estimation::experimental
