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

#ifndef BELUGA_ESTIMATION_EXPERIMENTAL_POINT_TO_LINE_SCAN_MATCHER_HPP
#define BELUGA_ESTIMATION_EXPERIMENTAL_POINT_TO_LINE_SCAN_MATCHER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/experimental/planar_scan_matcher.hpp>

namespace beluga_estimation::experimental {

/// @brief Cause of a point-to-line optimizer termination.
enum class PointToLineTermination : std::uint8_t {
  kEmptyScan,
  kPointLimit,
  kInvalidCoordinates,
  kInvalidInitialGuess,
  kInsufficientSupport,
  kDegenerate,
  kIterationLimit,
  kNumericalFailure,
  kConverged,
  kHighResidual,
};

/// @brief Per-target-point final association status.
enum class PointToLineAssociation : std::uint8_t { kOutsideDistanceGate, kInvalidNormal, kUsed };

/// @brief Final association evidence, in target input order.
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
struct PointToLineCorrespondence_ {
  PointToLineAssociation status{PointToLineAssociation::kOutsideDistanceGate};  ///< Use in the objective.
  std::optional<std::size_t> reference_index;  ///< Nearest reference index inside the distance gate.
  std::optional<T> distance_m;                 ///< Point-to-point distance to that reference point.
  std::optional<Vector2<T>> reference_normal;  ///< Valid PCA normal, in reference scan coordinates.
  std::optional<T> residual_m;                 ///< Signed point-to-line residual.
  std::optional<T> weight;                     ///< Final Huber IRLS weight in the objective.
};

/// @brief Local scan-only geometry at the returned transform.
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
struct PointToLineGeometry_ {
  Matrix3<T> normal_matrix;            ///< Sum of weighted J^T J in the right tangent [m, m, rad].
  Vector3<T> eigenvalues;              ///< Ascending eigenvalues after scaling yaw by the configured length.
  Matrix3<T> eigenvectors;             ///< Eigenvectors in the scaled right tangent, one per column.
  T rotation_scale_m;                  ///< Scale L giving the coordinates [dx, dy, L*dtheta].
  T eigenvalue_ratio;                  ///< Smallest/largest scaled eigenvalue.
  std::size_t unique_reference_count;  ///< Distinct reference points supporting the final estimate.
  std::optional<std::size_t> weak_translation_reference_count;  ///< Distinct normals supporting weak translation.
  T target_spread_m;                          ///< RMS radius around the centroid of the supported target points.
  std::optional<T> weak_translation_support;  ///< Sum of squared normal projections in the weak direction.
  std::optional<T> weak_translation_information_ratio;  ///< Smallest/largest translational eigenvalue.
};

/// @brief Match result plus point-to-line diagnostics. Missing evidence is left unset.
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
struct PointToLineScanMatch_ {
  PlanarScanMatchResult_<T> match;  ///< Shared result independent of the concrete scan representation.
  PointToLineTermination termination{PointToLineTermination::kEmptyScan};  ///< Optimizer stop reason.
  std::optional<PointToLineGeometry_<T>> geometry;             ///< Present when support permits a finite eigensolve.
  std::optional<T> final_update_translation_m;                 ///< Proposed translation update at the returned pose.
  std::optional<T> final_update_rotation_rad;                  ///< Absolute proposed yaw update at the returned pose.
  std::vector<PointToLineCorrespondence_<T>> correspondences;  ///< Populated by MatchWithDiagnostics.
};

/// @brief Configuration in meters/radians.
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
struct PointToLineScanMatcherConfiguration_ {
  std::size_t max_iterations{40};                  ///< Maximum SE(2) updates.
  std::size_t max_points{4096};                    ///< Per-scan input limit, bounding quadratic searches.
  T normal_radius{0.4};                            ///< Maximum distance of the five PCA neighbors.
  T max_line_eigenvalue_ratio{0.1};                ///< Maximum minor/major PCA eigenvalue ratio.
  T max_correspondence_distance{0.5};              ///< Euclidean association gate.
  T min_inlier_fraction{0.4};                      ///< Minimum supported fraction of the target scan.
  T max_rmse{0.05};                                ///< Maximum final point-to-line RMSE in meters.
  T huber_scale_m{0.05};                           ///< Residual magnitude above which to downweight.
  T rotation_scale_m{1};                           ///< Fixed characteristic length for the geometry eigenanalysis.
  T min_information_ratio{1e-6};                   ///< Minimum scaled eigenvalue ratio for a solvable update.
  T min_translation_information_ratio{0.06};       ///< Minimum ratio for distributed weak-direction support.
  std::size_t min_directional_reference_count{3};  ///< Minimum distinct normals supporting weak translation.
  T translation_tolerance{1e-3};                   ///< Right-tangent translation stopping tolerance.
  T rotation_tolerance{5e-4};                      ///< Angular update stopping tolerance.
};

/**
 * @brief Deterministic local point-to-line ICP on deskewed Cartesian scans.
 *
 * Five-neighbor PCA estimates reference normals. The solver uses distance-gated
 * associations, Huber IRLS and right-multiplicative updates. Convergence
 * requires adequate support, local conditioning and final residual.
 * Normal construction costs O(N^2), and each iteration costs O(N*M), for N
 * reference and M target points. Workspace is local to each call.
 */
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
class PointToLineScanMatcher_ final : public PlanarScanMatcher_<T> {
  using Outcome = PlanarScanMatchOutcome;
  using View = PlanarScanView<T>;
  using Result = PlanarScanMatchResult_<T>;
  using DetailedResult = PointToLineScanMatch_<T>;
  using Termination = PointToLineTermination;

 public:
  /// @brief Construct a matcher with finite positive distances and tolerances.
  explicit PointToLineScanMatcher_(PointToLineScanMatcherConfiguration_<T> configuration = {})
      : config_(configuration) {
    const auto positive = [](T value) { return std::isfinite(value) && value > T{0}; };
    BELUGA_ESTIMATION_DEMAND(
        config_.max_iterations > 0 && config_.max_points >= 6 && config_.min_directional_reference_count > 0 &&
            config_.min_directional_reference_count <= config_.max_points && positive(config_.normal_radius) &&
            positive(config_.max_correspondence_distance) && positive(config_.huber_scale_m) &&
            positive(config_.max_rmse) && positive(config_.min_inlier_fraction) &&
            config_.min_inlier_fraction <= T{1} && positive(config_.translation_tolerance) &&
            positive(config_.rotation_tolerance) && positive(config_.rotation_scale_m) &&
            positive(T{1} / config_.rotation_scale_m) && positive(config_.max_line_eigenvalue_ratio) &&
            config_.max_line_eigenvalue_ratio < T{1} && positive(config_.min_information_ratio) &&
            config_.min_information_ratio < T{1} && positive(config_.min_translation_information_ratio) &&
            config_.min_translation_information_ratio < T{1} &&
            positive(config_.normal_radius * config_.normal_radius) &&
            positive(config_.max_correspondence_distance * config_.max_correspondence_distance),
        "Invalid point-to-line matcher configuration");
  }

  /// @copydoc PlanarScanMatcher_::Match
  [[nodiscard]] Result Match(View reference, View target, const SE2<T>& guess) const override {
    return Run(reference, target, guess, false).match;
  }

  /// @brief Return the shared result and final evidence, including per-target-point associations.
  [[nodiscard]] DetailedResult MatchWithDiagnostics(View reference, View target, const SE2<T>& guess) const {
    return Run(reference, target, guess, true);
  }

 private:
  struct Linearization {
    Matrix3<T> normal_matrix{Matrix3<T>::Zero()};
    Vector3<T> gradient{Vector3<T>::Zero()};
    Vector2<T> centroid{Vector2<T>::Zero()};
    T squared_error{0};
    T squared_spread{0};
    std::size_t count{0};
    std::size_t unique_reference_count{0};
    bool finite{true};
  };

  [[nodiscard]] DetailedResult Run(View reference, View target, const SE2<T>& guess, bool record_correspondences)
      const {
    DetailedResult result;
    if (reference.empty() || target.empty()) {
      return result;
    }
    if (static_cast<std::size_t>(reference.size()) > config_.max_points ||
        static_cast<std::size_t>(target.size()) > config_.max_points) {
      result.termination = Termination::kPointLimit;
      return result;
    }
    if (!IsValidSE2(guess)) {
      result.termination = Termination::kInvalidInitialGuess;
      return result;
    }
    const auto valid_point = [](const auto& point) {
      return point.allFinite() && point.cwiseAbs().maxCoeff() <= T{1e6};
    };
    for (const auto scan : {reference, target}) {
      if (!std::all_of(scan.begin(), scan.end(), valid_point)) {
        result.termination = Termination::kInvalidCoordinates;
        return result;
      }
    }
    if (reference.size() < 6 || target.size() < 6) {
      return Finish(std::move(result), Termination::kInsufficientSupport, Outcome::kRejected);
    }

    const auto normals = Normals(reference);
    const Vector3<T> scale(T{1}, T{1}, T{1} / config_.rotation_scale_m);
    std::vector<bool> used_reference(reference.size());
    if (record_correspondences) {
      result.correspondences.resize(target.size());
    }
    auto pose = guess;
    for (std::size_t iteration = 0;; ++iteration) {
      result.match.reference_T_target = pose;
      result.match.diagnostics.iteration_count = iteration;
      result.match.diagnostics.correspondence_count.reset();
      result.match.diagnostics.inlier_fraction.reset();
      result.match.diagnostics.score.reset();
      result.geometry.reset();
      result.final_update_translation_m.reset();
      result.final_update_rotation_rad.reset();
      const auto objective = Linearize(reference, target, normals, pose, used_reference, result.correspondences);
      if (!objective.finite || !objective.normal_matrix.allFinite() || !objective.gradient.allFinite() ||
          !std::isfinite(objective.squared_error) || !std::isfinite(objective.squared_spread)) {
        return NumericalFailure(std::move(result));
      }
      auto& diagnostics = result.match.diagnostics;
      diagnostics.correspondence_count = objective.count;
      diagnostics.inlier_fraction = T(objective.count) / T(target.size());
      if (objective.count == 0) {
        return Finish(std::move(result), Termination::kInsufficientSupport, Outcome::kRejected);
      }
      diagnostics.score = std::sqrt(objective.squared_error / T(objective.count));
      const Matrix3<T> scaled = scale.asDiagonal() * objective.normal_matrix * scale.asDiagonal();
      if (!scaled.allFinite()) {
        return NumericalFailure(std::move(result));
      }
      const Eigen::SelfAdjointEigenSolver<Matrix3<T>> eigen(scaled);
      if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite() || !eigen.eigenvectors().allFinite()) {
        return NumericalFailure(std::move(result));
      }
      const auto& values = eigen.eigenvalues();
      const T ratio = values(2) > T{0} ? std::max(T{0}, values(0)) / values(2) : T{0};
      result.geometry = PointToLineGeometry_<T>{
          objective.normal_matrix,
          values,
          eigen.eigenvectors(),
          config_.rotation_scale_m,
          ratio,
          objective.unique_reference_count,
          std::nullopt,
          std::sqrt(std::max(T{0}, objective.squared_spread) / T(objective.count))};
      if (objective.count < 6 || *diagnostics.inlier_fraction < config_.min_inlier_fraction) {
        return Finish(std::move(result), Termination::kInsufficientSupport, Outcome::kRejected);
      }
      if (ratio <= config_.min_information_ratio) {
        return Finish(std::move(result), Termination::kDegenerate, Outcome::kDegenerate);
      }
      const Eigen::LLT<Matrix3<T>> factor(scaled);
      if (factor.info() != Eigen::Success) {
        return NumericalFailure(std::move(result));
      }
      const Vector3<T> update = scale.asDiagonal() * factor.solve(-(scale.asDiagonal() * objective.gradient));
      if (!update.allFinite()) {
        return NumericalFailure(std::move(result));
      }
      result.final_update_translation_m = update.template head<2>().stableNorm();
      result.final_update_rotation_rad = std::abs(update(2));
      if (!std::isfinite(*result.final_update_translation_m)) {
        return NumericalFailure(std::move(result));
      }
      if (*result.final_update_translation_m <= config_.translation_tolerance &&
          *result.final_update_rotation_rad <= config_.rotation_tolerance) {
        // Curvature alone can appear full rank when noisy wall normals tilt.
        // Require distinct reference points with appreciable projection
        // onto the weakest translational direction.
        const Matrix2<T> translation = objective.normal_matrix.template topLeftCorner<2, 2>();
        const Eigen::SelfAdjointEigenSolver<Matrix2<T>> directions(translation);
        if (directions.info() != Eigen::Success) {
          return NumericalFailure(std::move(result));
        }
        const Vector2<T> weak_direction = pose.so2() * Vector2<T>(directions.eigenvectors().col(0));
        std::size_t support = 0;
        T support_energy = T{0};
        for (std::size_t index = 0; index < used_reference.size(); ++index) {
          if (used_reference[index]) {
            const T projection = std::abs(normals[index].dot(weak_direction));
            support_energy += projection * projection;
            if (projection >= T{0.5}) {
              ++support;
            }
          }
        }
        const T translation_ratio = directions.eigenvalues()(1) > T{0}
                                        ? std::max(T{0}, directions.eigenvalues()(0)) / directions.eigenvalues()(1)
                                        : T{0};
        result.geometry->weak_translation_reference_count = support;
        result.geometry->weak_translation_support = support_energy;
        result.geometry->weak_translation_information_ratio = translation_ratio;
        const bool localized_support = support >= config_.min_directional_reference_count;
        const bool distributed_support = translation_ratio >= config_.min_translation_information_ratio &&
                                         support_energy >= T(config_.min_directional_reference_count);
        if (!localized_support && !distributed_support) {
          return Finish(std::move(result), Termination::kDegenerate, Outcome::kDegenerate);
        }
        if (*diagnostics.score > config_.max_rmse) {
          return Finish(std::move(result), Termination::kHighResidual, Outcome::kRejected);
        }
        return Finish(std::move(result), Termination::kConverged, Outcome::kConverged);
      }
      if (iteration == config_.max_iterations) {
        return Finish(std::move(result), Termination::kIterationLimit, Outcome::kNoConvergence);
      }
      pose = pose * SE2<T>::exp(update);
      if (!IsValidSE2(pose)) {
        return NumericalFailure(std::move(result));
      }
    }
  }

  static DetailedResult Finish(DetailedResult result, Termination reason, Outcome outcome) {
    result.termination = reason;
    result.match.outcome = outcome;
    return result;
  }

  static DetailedResult NumericalFailure(DetailedResult result) {
    result.match.reference_T_target.reset();
    result.match.diagnostics.score.reset();
    result.match.diagnostics.correspondence_count.reset();
    result.match.diagnostics.inlier_fraction.reset();
    result.geometry.reset();
    result.final_update_translation_m.reset();
    result.final_update_rotation_rad.reset();
    result.correspondences.clear();
    return Finish(std::move(result), Termination::kNumericalFailure, Outcome::kNumericalFailure);
  }

  Linearization Linearize(
      View reference,
      View target,
      const std::vector<Vector2<T>>& normals,
      const SE2<T>& pose,
      std::vector<bool>& used_reference,
      std::vector<PointToLineCorrespondence_<T>>& correspondences) const {
    Linearization objective;
    std::fill(used_reference.begin(), used_reference.end(), false);
    const auto target_r_reference = pose.so2().inverse();
    const T distance_gate_squared = config_.max_correspondence_distance * config_.max_correspondence_distance;
    const auto reference_size = static_cast<std::size_t>(reference.size());
    const auto target_size = static_cast<std::size_t>(target.size());
    for (std::size_t index = 0; index < target_size; ++index) {
      const auto& point = target[index];
      const Vector2<T> transformed = pose * point;
      if (!transformed.allFinite()) {
        objective.finite = false;
        return objective;
      }
      std::size_t nearest = reference_size;
      T best = distance_gate_squared;
      for (std::size_t candidate = 0; candidate < reference_size; ++candidate) {
        const T distance = (transformed - reference[candidate]).squaredNorm();
        if (distance < best) {
          best = distance;
          nearest = candidate;
        }
      }

      auto* evidence = correspondences.empty() ? nullptr : &correspondences[index];
      if (evidence) {
        *evidence = {};
      }
      if (nearest == reference_size) {
        continue;
      }
      const auto& normal = normals[nearest];
      if (evidence) {
        evidence->reference_index = nearest;
        evidence->distance_m = std::sqrt(best);
        evidence->status = PointToLineAssociation::kInvalidNormal;
      }
      if (normal.isZero()) {
        continue;
      }

      const T residual = normal.dot(transformed - reference[nearest]);
      const T magnitude = std::abs(residual);
      const T weight = magnitude > config_.huber_scale_m ? config_.huber_scale_m / magnitude : T{1};
      const Vector2<T> local_normal = target_r_reference * normal;
      const Vector3<T> jacobian(
          local_normal.x(), local_normal.y(), -local_normal.x() * point.y() + local_normal.y() * point.x());
      objective.normal_matrix.noalias() += weight * jacobian * jacobian.transpose();
      objective.gradient.noalias() += weight * jacobian * residual;
      objective.squared_error += residual * residual;
      ++objective.count;
      const Vector2<T> centered = point - objective.centroid;
      objective.centroid += centered / T(objective.count);
      objective.squared_spread += centered.dot(point - objective.centroid);
      if (!used_reference[nearest]) {
        used_reference[nearest] = true;
        ++objective.unique_reference_count;
      }
      if (evidence) {
        evidence->status = PointToLineAssociation::kUsed;
        evidence->reference_normal = normal;
        evidence->residual_m = residual;
        evidence->weight = weight;
      }
    }
    return objective;
  }

  [[nodiscard]] std::vector<Vector2<T>> Normals(View reference) const {
    std::vector<Vector2<T>> normals(reference.size(), Vector2<T>::Zero());
    std::vector<std::pair<T, std::size_t>> neighbors(reference.size());
    const auto reference_size = static_cast<std::size_t>(reference.size());
    for (std::size_t index = 0; index < reference_size; ++index) {
      for (std::size_t other = 0; other < reference_size; ++other) {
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
      const Eigen::SelfAdjointEigenSolver<Matrix2<T>> eigen(covariance);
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

#endif  // BELUGA_ESTIMATION_EXPERIMENTAL_POINT_TO_LINE_SCAN_MATCHER_HPP
