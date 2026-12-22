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
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/experimental/planar_scan_matcher.hpp>

namespace beluga_estimation::experimental {

/// @brief Cause of a 2D Normal Distributions Transform (NDT) optimization stop.
enum class Ndt2dTermination {
  kEmptyScan,
  kPointLimit,
  kInvalidCoordinates,
  kInvalidInitialGuess,
  kEmptyReferenceModel,
  kInsufficientSupport,
  kNoImprovement,
  kIterationLimit,
  kNumericalFailure,
  kConverged,
};

/// @brief Result and diagnostics evaluated at the returned target-to-reference pose.
template <typename T>
struct Ndt2dScanMatch_ {
  PlanarScanMatchResult_<T> match;  ///< Score is mean Gaussian response in [0, 1], including empty cells.
  Ndt2dTermination termination{Ndt2dTermination::kEmptyScan};  ///< Stop reason before the geometry gate.
  std::size_t populated_cell_count{0};                         ///< Usable Gaussian cells across all four grids.
  std::optional<T> geometry_ratio;              ///< Smallest/largest eigenvalue of the undamped geometry matrix.
  std::optional<T> translation_geometry_ratio;  ///< Smallest/largest eigenvalue of its translation block.
  std::optional<T> objective_curvature_ratio;   ///< Smallest fixed-cell score curvature relative to solver scale.
  /// Whether all contributing Gaussian responses share a center of rotation, checked at solver convergence.
  bool has_shared_rotational_symmetry{false};
  /// Weighted lower bound on Gaussian-field rotation sensitivity after removing translation.
  std::optional<T> rotational_information_ratio;
  /// Whether one rotation preserves every contributing sampled response with fixed cell assignments.
  /// Evaluated only at solver convergence.
  bool has_sampled_rotational_symmetry{false};
};

/// @brief Configuration for single-resolution NDT on Cartesian planar scans.
template <typename T>
struct Ndt2dScanMatcherConfiguration_ {
  T cell_size_m{1};                        ///< Cell side length in each half-cell-offset grid.
  std::size_t min_cell_points{3};          ///< Minimum reference samples to fit a Gaussian cell.
  T min_cell_variance_m2{1e-4};            ///< Absolute covariance eigenvalue floor.
  T min_cell_eigenvalue_ratio{1e-3};       ///< Covariance eigenvalue floor relative to the larger eigenvalue.
  std::size_t max_points{4096};            ///< Point limit for either scan.
  std::size_t max_iterations{40};          ///< Maximum accepted SE(2) updates.
  T max_support_mahalanobis_squared{9};    ///< A point is supported by any cell within this squared distance.
  std::size_t min_supported_points{6};     ///< Minimum number of distinct supported target points.
  T min_supported_fraction{0.4};           ///< Minimum supported fraction of the entire target scan.
  T max_line_eigenvalue_ratio{0.1};        ///< Treat cells below this raw covariance ratio as surface normals.
  T min_geometry_ratio{1e-6};              ///< Minimum full-pose geometry, curvature and rotational information ratios.
  T min_translation_geometry_ratio{0.06};  ///< Minimum directional translation geometry ratio.
  T translation_tolerance_m{1e-3};         ///< Translation stopping tolerance in the right tangent.
  T rotation_tolerance_rad{5e-4};          ///< Yaw stopping tolerance in the right tangent.
};

namespace detail {

template <typename T>
Eigen::Matrix<T, 2, 3> Ndt2dPointJacobian(const Matrix2<T>& rotation, const Vector2<T>& point) {
  Eigen::Matrix<T, 2, 3> jacobian;
  jacobian.template leftCols<2>() = rotation;
  jacobian.col(2) = rotation * Vector2<T>(-point.y(), point.x());
  return jacobian;
}

}  // namespace detail

/**
 * @brief Local point-to-distribution registration with four overlapping NDT grids.
 *
 * The model and objective follow Biber and Straßer's 2003 NDT formulation.
 * Fits Gaussians to four reference grids with boundaries offset by a
 * quarter cell on either side of each origin axis. This gives half-cell
 * overlap between grids. A damped, Gaussian-weighted least-squares
 * approximation proposes right-multiplicative SE(2) updates. Bounded
 * backtracking reevaluates the actual Gaussian score with fresh cell lookups.
 *
 * Support counts each target point at most once. Geometry diagnostics use
 * cell covariances before regularization: elongated cells contribute their
 * normal only, and other cells contribute in both translational directions.
 * The yaw column is scaled at a fixed one-meter characteristic length.
 * The geometry ratios describe directional support from the scan model.
 * A point can contribute in several grids, just as it can in the score.
 * These responses share the same sample and do not imply independent observations.
 *
 * At solver convergence, also check the negative score Hessian with cell
 * assignments held fixed. The Hessian uses local coordinates (dx, dy, dyaw),
 * with translation added in the candidate's target axes and yaw varied at
 * fixed translation. Divide its smallest eigenvalue by the largest undamped
 * solver diagonal to detect cancellation even when the entire Hessian is
 * nearly zero. Both matrices use the same fixed yaw scaling and unnormalized
 * score, so the constant score denominator cancels.
 * The solver can stop with a nonzero gradient. Along a curved symmetry orbit
 * the gradient times the orbit acceleration can then cancel the directional
 * Hessian term. Check for a shared rotation center independently of curvature:
 * every contributing Gaussian must be isotropic and centered at that point.
 * This checks a symmetry of the fixed-cell responses to within roundoff.
 *
 * Also measure weak symmetry breaking using the response-weighted mean square
 * sensitivity of log Gaussian responses under a common rigid motion. For
 * precision P with eigenvalues p_min <= p_max, the contribution at unit yaw
 * about a point o is bounded below by p_min * |center - o|^2 plus
 * (p_max - p_min)^2 / (p_max * p_min) from orientation of the Gaussian.
 * The bound follows by averaging the squared derivative over that Gaussian.
 * Minimizing it over o gives a weighted center scatter plus the shape term.
 * Divide by the response-weighted sum of p_max and the squared one-meter
 * characteristic length, then use the existing minimum full-pose ratio.
 * Every nonzero score response contributes with its score weight, including
 * responses outside the support gate.
 * The model lower bound measures Gaussian-field sensitivity. Its threshold
 * is conservative. A model shape term quadratic in anisotropy can fall below
 * the threshold while the sampled score has positive yaw curvature.
 *
 * Check sampled symmetry independently at solver convergence. A projected
 * sample is stationary under rotation about itself. For any other center,
 * the second harmonics of squared Mahalanobis distance vanish only for
 * isotropic precision. The first harmonics then require rotation about the
 * cell mean. A common eligible center preserves each contributing response.
 * This yields a degeneracy classification even when the model and curvature
 * ratios pass. Cancellation between nonconstant responses is outside this
 * check.
 *
 * These diagnostics describe the local cell assignment region.
 * Cell boundaries can change the score discontinuously, and separate maxima
 * can exist elsewhere. Measurement acceptance and uncertainty modeling are
 * caller decisions.
 *
 * Ordered sparse grids use O(N) reference storage and O(log N) cell lookups.
 * Inputs must use finite Cartesian coordinates in their deskewed scan frames,
 * within one million meters and one billion cell widths per axis.
 */
template <typename T>
class Ndt2dScanMatcher_ final : public PlanarScanMatcher_<T> {
  using Outcome = PlanarScanMatchOutcome;
  using Termination = Ndt2dTermination;
  using View = PlanarScanView<T>;
  using DetailedResult = Ndt2dScanMatch_<T>;
  using PointJacobian = Eigen::Matrix<T, 2, 3>;
  using CellIndex = std::pair<std::int64_t, std::int64_t>;

 public:
  /// @brief Construct a matcher with a valid cell model and bounded optimization.
  explicit Ndt2dScanMatcher_(Ndt2dScanMatcherConfiguration_<T> configuration = {}) : config_(configuration) {
    const auto positive = [](T value) { return std::isfinite(value) && value > T{0}; };
    const auto ratio = [](T value) { return value > T{0} && value <= T{1}; };
    BELUGA_ESTIMATION_DEMAND(
        positive(config_.cell_size_m) && config_.min_cell_points >= 3 &&
            config_.min_cell_points <= config_.max_points && positive(config_.min_cell_variance_m2) &&
            positive(T{1} / config_.min_cell_variance_m2) && ratio(config_.min_cell_eigenvalue_ratio) &&
            config_.max_iterations > 0 && positive(config_.max_support_mahalanobis_squared) &&
            config_.min_supported_points > 0 && config_.min_supported_points <= config_.max_points &&
            ratio(config_.min_supported_fraction) && ratio(config_.max_line_eigenvalue_ratio) &&
            ratio(config_.min_geometry_ratio) && ratio(config_.min_translation_geometry_ratio) &&
            positive(config_.translation_tolerance_m) && positive(config_.rotation_tolerance_rad),
        "Invalid NDT2D matcher configuration");
  }

  /// @copydoc PlanarScanMatcher_::Match
  PlanarScanMatchResult_<T> Match(View reference, View target, const SE2<T>& guess) const override {
    return MatchWithDiagnostics(reference, target, guess).match;
  }

  /// @brief Return the shared candidate and final cell support and geometry.
  DetailedResult MatchWithDiagnostics(View reference, View target, const SE2<T>& guess) const {
    DetailedResult result;
    if (reference.empty() || target.empty()) {
      return result;
    }
    if (reference.size() > config_.max_points || target.size() > config_.max_points) {
      result.termination = Termination::kPointLimit;
      return result;
    }
    if (!IsValidSE2(guess)) {
      result.termination = Termination::kInvalidInitialGuess;
      return result;
    }
    const auto valid = [this](const Vector2<T>& point) { return CellFor(point, 0.0, 0.0).has_value(); };
    if (!std::all_of(reference.begin(), reference.end(), valid) || !std::all_of(target.begin(), target.end(), valid)) {
      result.termination = Termination::kInvalidCoordinates;
      return result;
    }

    const auto grids = BuildReference(reference);
    for (const auto& grid : grids) {
      result.populated_cell_count += grid.size();
    }
    if (result.populated_cell_count == 0) {
      result.match.outcome = Outcome::kRejected;
      result.termination = Termination::kEmptyReferenceModel;
      return result;
    }

    SE2<T> pose = guess;
    auto evaluation = Evaluate(grids, target, pose);
    std::size_t updates = 0;
    auto termination = Termination::kIterationLimit;
    for (; updates < config_.max_iterations; ++updates) {
      if (!HasSupport(evaluation, target.size())) {
        termination = Termination::kInsufficientSupport;
        break;
      }
      if (!evaluation.information.allFinite() || !evaluation.gradient.allFinite()) {
        termination = Termination::kNumericalFailure;
        break;
      }
      Matrix3<T> system = evaluation.information;
      system.diagonal().array() += std::max(T{1}, system.diagonal().maxCoeff()) * T{1e-6};
      const Eigen::LDLT<Matrix3<T>> solver(system);
      if (solver.info() != Eigen::Success || !solver.isPositive()) {
        termination = Termination::kNumericalFailure;
        break;
      }
      const Vector3<T> step = solver.solve(evaluation.gradient);
      if (!step.allFinite()) {
        termination = Termination::kNumericalFailure;
        break;
      }
      if (step.template head<2>().norm() <= config_.translation_tolerance_m &&
          std::abs(step.z()) <= config_.rotation_tolerance_rad) {
        termination = Termination::kConverged;
        break;
      }

      bool improved = false;
      for (T scale = T{1}; scale >= T{1} / T{128}; scale *= T{0.5}) {
        const SE2<T> trial = pose * SE2<T>::exp(scale * step);
        if (!IsValidSE2(trial)) {
          continue;
        }
        const auto next = Evaluate(grids, target, trial);
        if (next.score > evaluation.score && HasSupport(next, target.size())) {
          pose = trial;
          evaluation = next;
          improved = true;
          break;
        }
      }
      if (!improved) {
        termination = Termination::kNoImprovement;
        break;
      }
    }
    const T translation_scale = evaluation.information.diagonal().template head<2>().maxCoeff();
    const auto geometry =
        EvaluateGeometry(grids, target, pose, termination == Termination::kConverged, translation_scale);
    Finish(result, termination, pose, evaluation, geometry, target.size(), updates);
    return result;
  }

 private:
  struct Cell {
    std::size_t count{0};
    Vector2<T> origin{Vector2<T>::Zero()};
    Vector2<T> mean_offset{Vector2<T>::Zero()};
    Matrix2<T> scatter{Matrix2<T>::Zero()};
    Matrix2<T> precision{Matrix2<T>::Zero()};
    Matrix2<T> geometry{Matrix2<T>::Identity()};
    T max_precision{0};
    T precision_ratio{0};
    T rotational_shape_m2{0};
  };

  using Grid = std::map<CellIndex, Cell>;
  using Grids = std::array<Grid, 4>;
  static constexpr std::array<std::pair<double, double>, 4> kOffsets{
      {{-0.25, -0.25}, {-0.25, 0.25}, {0.25, -0.25}, {0.25, 0.25}}};

  struct Evaluation {
    T score{0};
    std::size_t support{0};
    Vector3<T> gradient{Vector3<T>::Zero()};
    Matrix3<T> information{Matrix3<T>::Zero()};
  };

  struct Geometry {
    Matrix3<T> directional{Matrix3<T>::Zero()};
    Matrix3<T> curvature{Matrix3<T>::Zero()};
    bool has_shared_rotational_symmetry{false};
    std::optional<T> rotational_information_ratio;
    bool has_sampled_rotational_symmetry{false};
  };

  struct SampledRotationCandidates {
    const Cell* cell{nullptr};
    Vector2<T> point{Vector2<T>::Zero()};
    bool stationary_only{false};
    bool possible{true};

    void Observe(const Cell& observed_cell, const Vector2<T>& projected, bool isotropic) {
      if (!isotropic) {
        // Each anisotropic response requires its sample to be stationary.
        possible = !stationary_only || (projected - point).isZero(T{0});
        stationary_only = true;
        point = projected;
      } else if (
          !stationary_only &&
          (cell == nullptr || projected.x() < point.x() || (projected.x() == point.x() && projected.y() < point.y()))) {
        // Use a deterministic witness. Ties see the same grid order.
        cell = &observed_cell;
        point = projected;
      }
    }
  };

  struct RotationalInformation {
    T precision_sum{0};
    T shape{0};
    T center_weight{0};
    T center_scatter{0};
    Vector2<T> mean_center_offset{Vector2<T>::Zero()};

    void Add(const Cell& cell, const Vector2<T>& center_offset, T weighted_precision) {
      precision_sum += weighted_precision;
      shape += weighted_precision * cell.rotational_shape_m2;

      // Weighted Welford scatter about the best common rotation center.
      const T weight = weighted_precision * cell.precision_ratio;
      const T total = center_weight + weight;
      if (total > T{0}) {
        const T fraction = weight / total;
        const Vector2<T> delta = center_offset - mean_center_offset;
        center_scatter += (center_weight * fraction) * delta.squaredNorm();
        mean_center_offset += fraction * delta;
        center_weight = total;
      }
    }
  };

  std::optional<CellIndex> CellFor(const Vector2<T>& point, double offset_x, double offset_y) const {
    const auto size = static_cast<double>(config_.cell_size_m);
    const auto x = static_cast<double>(point.x());
    const auto y = static_cast<double>(point.y());
    const double grid_x = x / size;
    const double grid_y = y / size;
    if (!(std::abs(x) <= 1e6 && std::abs(y) <= 1e6 && std::abs(grid_x) <= 1e9 && std::abs(grid_y) <= 1e9)) {
      return std::nullopt;
    }
    return CellIndex{
        static_cast<std::int64_t>(std::floor(grid_x - offset_x)),
        static_cast<std::int64_t>(std::floor(grid_y - offset_y))};
  }

  Grids BuildReference(View reference) const {
    Grids grids;
    for (std::size_t index = 0; index < grids.size(); ++index) {
      auto& grid = grids[index];
      const auto [offset_x, offset_y] = kOffsets[index];
      for (const auto& point : reference) {
        auto& cell = grid[*CellFor(point, offset_x, offset_y)];
        // Fit in coordinates relative to the first sample. Welford updates
        // then round against the cell's extent instead of its world position.
        if (cell.count == 0) {
          cell.origin = point;
        }
        const Vector2<T> delta = (point - cell.origin) - cell.mean_offset;
        const T count = static_cast<T>(++cell.count);
        cell.mean_offset += delta / count;
        cell.scatter.noalias() += ((count - T{1}) / count) * delta * delta.transpose();
      }
      for (auto it = grid.begin(); it != grid.end();) {
        auto& cell = it->second;
        if (cell.count < config_.min_cell_points) {
          it = grid.erase(it);
          continue;
        }
        const Matrix2<T> covariance = cell.scatter / static_cast<T>(cell.count);
        const Eigen::SelfAdjointEigenSolver<Matrix2<T>> axes(covariance);
        if (axes.info() != Eigen::Success || !(axes.eigenvalues().y() > T{0})) {
          it = grid.erase(it);
          continue;
        }
        const auto floor =
            std::max(config_.min_cell_variance_m2, config_.min_cell_eigenvalue_ratio * axes.eigenvalues().y());
        const Vector2<T> variances = axes.eigenvalues().cwiseMax(floor);
        const Vector2<T> precisions = variances.cwiseInverse();
        cell.precision.noalias() = axes.eigenvectors() * precisions.asDiagonal() * axes.eigenvectors().transpose();
        cell.max_precision = precisions.x();
        cell.precision_ratio = variances.x() / variances.y();
        const T relative_gap = (variances.y() - variances.x()) / variances.y();
        // The shape sensitivity divided by the largest precision, in m².
        cell.rotational_shape_m2 = variances.y() * (relative_gap * relative_gap);
        if (axes.eigenvalues().x() <= config_.max_line_eigenvalue_ratio * axes.eigenvalues().y()) {
          const auto normal = axes.eigenvectors().col(0);
          cell.geometry.noalias() = normal * normal.transpose();
        }
        ++it;
      }
    }
    return grids;
  }

  template <typename Visitor>
  [[nodiscard]] std::size_t VisitContributions(const Grids& grids, View target, const SE2<T>& pose, Visitor visit)
      const {
    std::size_t support = 0;
    const Matrix2<T> rotation = pose.so2().matrix();
    for (const auto& point : target) {
      const Vector2<T> projected = pose * point;
      const PointJacobian jacobian = detail::Ndt2dPointJacobian(rotation, point);
      bool supported = false;
      for (std::size_t index = 0; index < grids.size(); ++index) {
        const auto [offset_x, offset_y] = kOffsets[index];
        const auto key = CellFor(projected, offset_x, offset_y);
        if (!key) {
          continue;
        }
        const auto& grid = grids[index];
        const auto found = grid.find(*key);
        if (found == grid.end()) {
          continue;
        }
        const auto& cell = found->second;
        const Vector2<T> residual = (projected - cell.origin) - cell.mean_offset;
        const Vector2<T> weighted_residual = cell.precision * residual;
        const T distance = residual.dot(weighted_residual);
        if (!std::isfinite(distance)) {
          continue;
        }
        const T squared_distance = std::max(T{0}, distance);
        const T weight = std::exp(T{-0.5} * squared_distance);
        if (weight == T{0}) {
          continue;
        }
        const bool within_support = squared_distance <= config_.max_support_mahalanobis_squared;
        supported = supported || within_support;
        visit(cell, projected, jacobian, weighted_residual, weight, within_support);
      }
      support += static_cast<std::size_t>(supported);
    }
    return support;
  }

  [[nodiscard]] Evaluation Evaluate(const Grids& grids, View target, const SE2<T>& pose) const {
    Evaluation result;
    result.support = VisitContributions(
        grids, target, pose,
        [&result](
            const Cell& cell, const Vector2<T>&, const PointJacobian& jacobian, const Vector2<T>& weighted_residual,
            T weight, bool) {
          result.score += weight;
          result.gradient.noalias() -= weight * jacobian.transpose() * weighted_residual;
          result.information.noalias() += weight * jacobian.transpose() * cell.precision * jacobian;
        });
    return result;
  }

  [[nodiscard]] static Vector2<T> CenterDifference(const Cell& cell, const Cell& anchor) {
    return (cell.origin - anchor.origin) + (cell.mean_offset - anchor.mean_offset);
  }

  static constexpr T kSymmetryRoundoff = T{32} * std::numeric_limits<T>::epsilon();

  [[nodiscard]] static bool IsIsotropic(const Cell& cell) {
    const T scale = cell.precision.diagonal().maxCoeff();
    const T gap =
        std::hypot((cell.precision(0, 0) - cell.precision(1, 1)) / scale, T{2} * (cell.precision(0, 1) / scale));
    return gap <= kSymmetryRoundoff;
  }

  [[nodiscard]] static bool CenterCoincides(const Cell& cell, const Vector2<T>& displacement) {
    // Compare mean offsets in Gaussian standard deviations, with the same
    // roundoff scale as the relative precision eigenvalue gap.
    return (displacement * std::sqrt(cell.precision.diagonal().maxCoeff())).norm() <= kSymmetryRoundoff;
  }

  [[nodiscard]] static bool
  PreservesSample(const Cell& cell, const Vector2<T>& projected, const Vector2<T>& origin, const Vector2<T>& offset) {
    // Stationarity compares the represented coordinates exactly. Model
    // isotropy and fitted means allow roundoff from fitting and eigensolving.
    return ((projected - origin) - offset).isZero(T{0}) ||
           (IsIsotropic(cell) && CenterCoincides(cell, (cell.origin - origin) + (cell.mean_offset - offset)));
  }

  [[nodiscard]] bool HasSampledRotation(
      const Grids& grids,
      View target,
      const SE2<T>& pose,
      const SampledRotationCandidates& candidates) const {
    if (!candidates.possible || (!candidates.stationary_only && candidates.cell == nullptr)) {
      return false;
    }
    // A surviving center must preserve the witness pair, so at most two
    // centers need a second traversal. Two distinct anisotropic samples
    // already ruled out a common center in the first traversal.
    bool about_sample = true;
    bool about_mean = !candidates.stationary_only;
    static_cast<void>(VisitContributions(
        grids, target, pose,
        [&candidates, &about_sample, &about_mean](
            const Cell& cell, const Vector2<T>& projected, const PointJacobian&, const Vector2<T>&, T, bool) {
          about_sample = about_sample && PreservesSample(cell, projected, candidates.point, Vector2<T>::Zero());
          about_mean =
              about_mean && PreservesSample(cell, projected, candidates.cell->origin, candidates.cell->mean_offset);
        }));
    return about_sample || about_mean;
  }

  [[nodiscard]] Geometry EvaluateGeometry(
      const Grids& grids,
      View target,
      const SE2<T>& pose,
      bool check_curvature,
      T translation_scale) const {
    Geometry result;
    RotationalInformation rotation;
    SampledRotationCandidates sampled_rotation;
    result.has_shared_rotational_symmetry = check_curvature;
    const Cell* anchor = nullptr;
    static_cast<void>(VisitContributions(
        grids, target, pose,
        [&result, &rotation, &sampled_rotation, &anchor, check_curvature, translation_scale](
            const Cell& cell, const Vector2<T>& projected, const PointJacobian& jacobian,
            const Vector2<T>& weighted_residual, T weight, bool within_support) {
          if (within_support) {
            result.directional.noalias() += weight * jacobian.transpose() * cell.geometry * jacobian;
          }
          if (check_curvature) {
            if (anchor == nullptr) {
              anchor = &cell;
            }
            if (sampled_rotation.possible || result.has_shared_rotational_symmetry) {
              const bool isotropic = IsIsotropic(cell);
              if (sampled_rotation.possible) {
                sampled_rotation.Observe(cell, projected, isotropic);
              }
              if (result.has_shared_rotational_symmetry) {
                result.has_shared_rotational_symmetry =
                    isotropic && CenterCoincides(cell, CenterDifference(cell, *anchor));
              }
            }
            // The common translation scale cancels from the final ratio and
            // keeps the weighted precision accumulation in range.
            if (translation_scale > T{0}) {
              rotation.Add(cell, CenterDifference(cell, *anchor), (weight * cell.max_precision) / translation_scale);
            }
            // For w = exp(-r'Pr/2), -H(w)/w is J'PJ plus the rotational
            // second derivative of r dotted with Pr, minus (J'Pr)(J'Pr)'.
            const Vector3<T> gradient = jacobian.transpose() * weighted_residual;
            Matrix3<T> curvature = jacobian.transpose() * cell.precision * jacobian;
            const Vector2<T> yaw_acceleration(-jacobian(1, 2), jacobian(0, 2));
            curvature(2, 2) += yaw_acceleration.dot(weighted_residual);
            result.curvature.noalias() += weight * (curvature - gradient * gradient.transpose());
          }
        }));
    result.has_shared_rotational_symmetry = result.has_shared_rotational_symmetry && anchor != nullptr;
    result.has_sampled_rotational_symmetry =
        check_curvature && HasSampledRotation(grids, target, pose, sampled_rotation);
    if (rotation.precision_sum > T{0}) {
      result.rotational_information_ratio = (rotation.center_scatter + rotation.shape) / rotation.precision_sum;
    }
    return result;
  }

  bool HasSupport(const Evaluation& evaluation, std::size_t target_size) const {
    return evaluation.support >= config_.min_supported_points &&
           static_cast<T>(evaluation.support) / static_cast<T>(target_size) >= config_.min_supported_fraction;
  }

  template <typename Matrix>
  static std::optional<T> GeometryRatio(const Matrix& matrix, std::optional<T> scale = std::nullopt) {
    const Eigen::SelfAdjointEigenSolver<Matrix> solver(matrix, Eigen::EigenvaluesOnly);
    const auto& eigenvalues = solver.eigenvalues();
    const T denominator = scale.value_or(eigenvalues.maxCoeff());
    if (solver.info() != Eigen::Success || !(denominator > T{0})) {
      return std::nullopt;
    }
    return std::max(T{0}, eigenvalues.minCoeff()) / denominator;
  }

  void Finish(
      DetailedResult& result,
      Termination termination,
      const SE2<T>& pose,
      const Evaluation& evaluation,
      const Geometry& geometry,
      std::size_t target_size,
      std::size_t updates) const {
    auto& match = result.match;
    if (termination == Termination::kNumericalFailure || !evaluation.information.allFinite() ||
        !evaluation.gradient.allFinite() || !geometry.directional.allFinite() || !geometry.curvature.allFinite() ||
        !std::isfinite(evaluation.score)) {
      match.outcome = Outcome::kNumericalFailure;
      result.termination = Termination::kNumericalFailure;
      return;
    }
    match.reference_T_target = pose;
    match.diagnostics.score = evaluation.score / (static_cast<T>(target_size) * static_cast<T>(kOffsets.size()));
    match.diagnostics.iteration_count = updates;
    match.diagnostics.correspondence_count = evaluation.support;
    match.diagnostics.inlier_fraction = static_cast<T>(evaluation.support) / static_cast<T>(target_size);
    result.geometry_ratio = GeometryRatio(geometry.directional);
    const Matrix2<T> translation = geometry.directional.template topLeftCorner<2, 2>();
    result.translation_geometry_ratio = GeometryRatio(translation);
    if (termination == Termination::kConverged) {
      result.objective_curvature_ratio =
          GeometryRatio(geometry.curvature, evaluation.information.diagonal().maxCoeff());
    }
    result.has_shared_rotational_symmetry = geometry.has_shared_rotational_symmetry;
    result.has_sampled_rotational_symmetry = geometry.has_sampled_rotational_symmetry;
    result.rotational_information_ratio = geometry.rotational_information_ratio;
    result.termination = termination;

    if (!HasSupport(evaluation, target_size)) {
      match.outcome = Outcome::kRejected;
      result.termination = Termination::kInsufficientSupport;
    } else if (
        result.geometry_ratio.value_or(T{0}) < config_.min_geometry_ratio ||
        result.translation_geometry_ratio.value_or(T{0}) < config_.min_translation_geometry_ratio ||
        result.has_shared_rotational_symmetry || result.has_sampled_rotational_symmetry ||
        (termination == Termination::kConverged &&
         (result.objective_curvature_ratio.value_or(T{0}) < config_.min_geometry_ratio ||
          result.rotational_information_ratio.value_or(T{0}) < config_.min_geometry_ratio))) {
      match.outcome = Outcome::kDegenerate;
    } else {
      match.outcome = termination == Termination::kConverged ? Outcome::kConverged : Outcome::kNoConvergence;
    }
  }

  Ndt2dScanMatcherConfiguration_<T> config_;
};

using Ndt2dScanMatch = Ndt2dScanMatch_<DefaultScalar>;
using Ndt2dScanMatcherConfiguration = Ndt2dScanMatcherConfiguration_<DefaultScalar>;
using Ndt2dScanMatcher = Ndt2dScanMatcher_<DefaultScalar>;

}  // namespace beluga_estimation::experimental
