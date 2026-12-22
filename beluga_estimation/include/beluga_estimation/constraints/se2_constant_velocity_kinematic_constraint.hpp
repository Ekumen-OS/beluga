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

#ifndef BELUGA_ESTIMATION_CONSTRAINTS_SE2_CONSTANT_VELOCITY_KINEMATIC_CONSTRAINT_HPP
#define BELUGA_ESTIMATION_CONSTRAINTS_SE2_CONSTANT_VELOCITY_KINEMATIC_CONSTRAINT_HPP

#include <array>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>

#include <beluga_estimation/common/algebra.hpp>
#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/common/probability.hpp>
#include <beluga_estimation/common/random.hpp>
#include <beluga_estimation/common/std_future.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_estimation/core/identifier.hpp>
#include <beluga_estimation/core/locally_normal_constraint.hpp>
#include <beluga_estimation/distributions/normal_distribution.hpp>

namespace beluga_estimation {

/**
 * @brief Constant velocity kinematic constraint p(X_WBj, t_WBj_Bj | X_WBi, t_WBi_Bi).
 *
 * Models the transition:
 *   X_WBj    = X_WBi * exp(t_WBi_Bi * dt) * exp(n_x)
 *   t_WBj_Bj = t_WBi_Bi                   + n_t
 *
 * where [n_x, n_t] ~ N(0, process_noise), a 6x6 covariance over [pose tangent, velocity]
 * whose off-diagonal blocks correlate the pose and velocity noise.
 *
 * The velocity is constant in body axes, so the mean motion is a circular arc. Each velocity is
 * expressed in the body axes of its own step, and the velocity residual is the difference of their
 * components. The pose residual is a right tangent vector at the mean pose, in its body axes.
 *
 * The Jacobian of the mean pose with respect to the velocity uses a first-order approximation of the
 * SE(2) right Jacobian. It is exact for straight motion, and its relative error stays below 2% for
 * steps of up to 0.5 m and 0.25 rad.
 *
 * ## Nomenclature
 * Code variables follow the spatial quantity naming convention documented in
 * `docs/concepts/spatial-naming.md`. The frame glossary for this constraint is:
 * - `W`: world frame.
 * - `Bi`: body frame at the source step.
 * - `Bj`: body frame at the target step.
 *
 * ## Preconditions
 * - `pose_i_id` and `vel_i_id`, and `pose_j_id` and `vel_j_id`, share the same timestamp, because
 *   `dt` is derived from the pose timestamps alone. The constructor throws otherwise.
 * - `process_noise` is symmetric positive definite. The constructor throws otherwise.
 *
 * @tparam T Scalar type (float or double).
 */
template <typename T>
// NOLINTNEXTLINE(readability-identifier-naming)
class SE2ConstantVelocityKinematicConstraint_ : public LocallyNormalConstraint_<T> {
 public:
  using LocallyNormalConstraint_<T>::CalcMean;
  using LocallyNormalConstraint_<T>::CalcResidual;

  SE2ConstantVelocityKinematicConstraint_(
      Identifier id,
      Identifier pose_i_id,
      Identifier vel_i_id,
      Identifier pose_j_id,
      Identifier vel_j_id,
      const beluga_estimation::Matrix6<T>& process_noise)
      : LocallyNormalConstraint_<T>(std::move(id)),
        conditioning_ids_{std::move(pose_i_id), std::move(vel_i_id)},
        dependent_ids_{std::move(pose_j_id), std::move(vel_j_id)},
        dt_(CalculateDt(PoseIId(), PoseJId())),
        error_distribution_(beluga_estimation::Vector6<T>::Zero(), ValidateProcessNoise(process_noise)) {
    BELUGA_ESTIMATION_DEMAND(dt_ > T{0}, "dt must be positive");
    BELUGA_ESTIMATION_DEMAND(
        PoseIId().timestamp == VelIId().timestamp, "pose_i and vel_i must share the same timestamp");
    BELUGA_ESTIMATION_DEMAND(
        PoseJId().timestamp == VelJId().timestamp, "pose_j and vel_j must share the same timestamp");
  }

  [[nodiscard]] bool HasDependentVariables() const override { return true; }
  [[nodiscard]] bool HasConditioningVariables() const override { return true; }

  [[nodiscard]] std_future::span<const Identifier> DependentVariables() const override {
    return std_future::span<const Identifier>(dependent_ids_.data(), dependent_ids_.size());
  }

  [[nodiscard]] std_future::span<const Identifier> ConditioningVariables() const override {
    return std_future::span<const Identifier>(conditioning_ids_.data(), conditioning_ids_.size());
  }

  [[nodiscard]] std::size_t ResidualSize() const override {
    // Pose + velocity residuals, same dimensionality.
    return 2 * beluga_estimation::SE2<T>::DoF;
  }

  [[nodiscard]] T ComputeLogLikelihood(
      const beluga_estimation::SE2<T>& X_WBj,
      const beluga_estimation::Vector3<T>& t_WBj_Bj,
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi) const {
    beluga_estimation::Vector6<T> r;
    CalcResidual(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi, r);
    return error_distribution_.LogProbability(r);
  }

  void TakeSamples(
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi,
      view<beluga_estimation::Ref<beluga_estimation::SE2<T>>> X_WBj_samples,
      view<beluga_estimation::Ref<beluga_estimation::Vector3<T>>> t_WBj_Bj_samples,
      RandomNumberGenerator& gen) const {
    BELUGA_ESTIMATION_ASSERT(X_WBj_samples.size() == t_WBj_Bj_samples.size());
    // NOLINTBEGIN(readability-identifier-naming)
    const beluga_estimation::SE2<T> Mx_WBj = X_WBi * beluga_estimation::SE2<T>::exp(t_WBi_Bi * dt_);
    // Drawn jointly to keep the pose and velocity noise correlated.
    const std::vector<beluga_estimation::Vector6<T>> noise_samples =
        error_distribution_.Sample(X_WBj_samples.size(), gen);
    for (std::size_t i = 0; i < noise_samples.size(); ++i) {
      auto X_WBj = X_WBj_samples[i];
      auto t_WBj_Bj = t_WBj_Bj_samples[i];
      X_WBj = Mx_WBj * beluga_estimation::SE2<T>::exp(noise_samples[i].template head<3>());
      t_WBj_Bj = t_WBi_Bi + noise_samples[i].template tail<3>();
    }
    // NOLINTEND(readability-identifier-naming)
  }

  void CalcMean(
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi,
      beluga_estimation::Ref<beluga_estimation::SE2<T>> Mx_WBj,
      beluga_estimation::Ref<beluga_estimation::Vector3<T>> Mt_WBj_Bj) const {
    Mx_WBj = X_WBi * beluga_estimation::SE2<T>::exp(t_WBi_Bi * dt_);
    Mt_WBj_Bj = t_WBi_Bi;
  }

  void CalcMean(
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi,
      beluga_estimation::Ref<beluga_estimation::SE2<T>> Mx_WBj,
      beluga_estimation::Ref<beluga_estimation::Vector3<T>> Mt_WBj_Bj,
      beluga_estimation::Ref<beluga_estimation::Matrix6<T>> J) const {
    // NOLINTNEXTLINE(readability-identifier-naming)
    const beluga_estimation::SE2<T> Mx_BiBj = beluga_estimation::SE2<T>::exp(t_WBi_Bi * dt_);
    Mx_WBj = X_WBi * Mx_BiBj;
    Mt_WBj_Bj = t_WBi_Bi;
    J.setZero();
    // d(X_WBj) / d(X_WBi) = Ad(Mx_BiBj^{-1}). Ref: sola2018micro, Eq. (65) and (99).
    J.template block<3, 3>(0, 0) = Mx_BiBj.inverse().Adj();
    // d(t_WBj_Bj) / d(t_WBi_Bi) = I.
    J.template block<3, 3>(3, 3) = beluga_estimation::Matrix3<T>::Identity();
    // d(X_WBj) / d(t_WBi_Bi) = dt * Jr(t_WBi_Bi * dt), BCH: Jr(ξ) ≈ I - ad(ξ)/2.
    // Ref: sola2018micro, Eq. (70) (BCH) and App. C (SE2 specifics).
    const beluga_estimation::Vector3<T> tangent = t_WBi_Bi * dt_;
    // NOLINTNEXTLINE(readability-identifier-naming)
    beluga_estimation::Matrix3<T> Jr = beluga_estimation::Matrix3<T>::Identity();
    Jr(0, 1) = tangent(2) / T{2};
    Jr(1, 0) = -tangent(2) / T{2};
    Jr(0, 2) = -tangent(1) / T{2};
    Jr(1, 2) = tangent(0) / T{2};
    J.template block<3, 3>(0, 3) = dt_ * Jr;
  }

  void CalcCovariance(beluga_estimation::Ref<beluga_estimation::Matrix6<T>> cov) const {
    cov = error_distribution_.Covariance();
  }

  void CalcResidual(
      const beluga_estimation::SE2<T>& X_WBj,
      const beluga_estimation::Vector3<T>& t_WBj_Bj,
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi,
      beluga_estimation::Ref<beluga_estimation::Vector6<T>> r) const {
    // NOLINTNEXTLINE(readability-identifier-naming)
    const beluga_estimation::SE2<T> Mx_WBj = X_WBi * beluga_estimation::SE2<T>::exp(t_WBi_Bi * dt_);
    r.template head<3>() = (Mx_WBj.inverse() * X_WBj).log();
    r.template tail<3>() = t_WBj_Bj - t_WBi_Bi;
  }

  void CalcResidual(
      const beluga_estimation::SE2<T>& X_WBj,
      const beluga_estimation::Vector3<T>& t_WBj_Bj,
      const beluga_estimation::SE2<T>& X_WBi,
      const beluga_estimation::Vector3<T>& t_WBi_Bi,
      beluga_estimation::Ref<beluga_estimation::Vector6<T>> r,
      beluga_estimation::Ref<beluga_estimation::Matrix6<T>> J) const {
    CalcResidual(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi, r);
    J.setZero();
    // First-order BCH approximation of Jr^{-1}(r) ≈ I + ad(r)/2 for pose part.
    // Ref: sola2018micro, Eq. (79) (Log map) and App. C (SE2 specifics).
    const auto r_pose = r.template head<3>();
    // NOLINTNEXTLINE(readability-identifier-naming)
    auto J_pose = J.template block<3, 3>(0, 0);
    J_pose.setIdentity();
    const T half_theta = r_pose(2) / T{2};
    J_pose(0, 1) = -half_theta;
    J_pose(1, 0) = half_theta;
    J_pose(0, 2) = r_pose(1) / T{2};
    J_pose(1, 2) = -r_pose(0) / T{2};
    // d(t_WBj_Bj - t_WBi_Bi) / d(t_WBj_Bj) = I.
    J.template block<3, 3>(3, 3) = beluga_estimation::Matrix3<T>::Identity();
  }

  [[nodiscard]] T ComputeLogLikelihood(
      view<std_future::span<const T>> dependent_values,
      view<std_future::span<const T>> conditioning_values) const override {
    BELUGA_ESTIMATION_ASSERT(dependent_values.size() == 2 && conditioning_values.size() == 2);
    BELUGA_ESTIMATION_ASSERT(dependent_values[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(dependent_values[1].size() == 3, "velocity variable must have dimension 3");
    BELUGA_ESTIMATION_ASSERT(conditioning_values[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(conditioning_values[1].size() == 3, "velocity variable must have dimension 3");
    // NOLINTBEGIN(readability-identifier-naming)
    const auto X_WBj = beluga_estimation::Map<const beluga_estimation::SE2<T>>(dependent_values[0].data());
    const auto t_WBj_Bj = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(dependent_values[1].data());
    const auto X_WBi = beluga_estimation::Map<const beluga_estimation::SE2<T>>(conditioning_values[0].data());
    const auto t_WBi_Bi = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(conditioning_values[1].data());
    // NOLINTEND(readability-identifier-naming)
    return ComputeLogLikelihood(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi);
  }

  void TakeSamples(
      view<std_future::span<const T>> conditioning_values,
      view<view<std_future::span<T>>> sampled_dependent_values,
      RandomNumberGenerator& generator) const override {
    BELUGA_ESTIMATION_ASSERT(conditioning_values.size() == 2);
    BELUGA_ESTIMATION_ASSERT(conditioning_values[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(conditioning_values[1].size() == 3, "velocity variable must have dimension 3");
    BELUGA_ESTIMATION_ASSERT(sampled_dependent_values.size() == 2);
    // NOLINTBEGIN(readability-identifier-naming)
    const auto X_WBi = beluga_estimation::Map<const beluga_estimation::SE2<T>>(conditioning_values[0].data());
    const auto t_WBi_Bi = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(conditioning_values[1].data());
    // NOLINTEND(readability-identifier-naming)
    TakeSamples(
        X_WBi, t_WBi_Bi,
        ranges::views::transform(
            sampled_dependent_values[0],
            [](auto sample) {
              BELUGA_ESTIMATION_ASSERT(sample.size() == 4);
              return beluga_estimation::Map<beluga_estimation::SE2<T>>(sample.data());
            }),
        ranges::views::transform(
            sampled_dependent_values[1],
            [](auto sample) {
              BELUGA_ESTIMATION_ASSERT(sample.size() == 3);
              return beluga_estimation::Map<beluga_estimation::Vector3<T>>(sample.data());
            }),
        generator);
  }

  void CalcMean(
      view<std_future::span<const T>> conditioning_variables,
      std_future::span<T> mean,
      std::optional<std_future::mdspan<T, 2>> jacobian,
      std::optional<std_future::mdspan<T, 2>> hessian) const override {
    BELUGA_ESTIMATION_ASSERT(conditioning_variables.size() == 2);
    BELUGA_ESTIMATION_ASSERT(conditioning_variables[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(conditioning_variables[1].size() == 3, "velocity variable must have dimension 3");
    BELUGA_ESTIMATION_ASSERT(mean.size() == 7);
    BELUGA_ESTIMATION_DEMAND(!hessian, "hessian computation is not supported");
    // NOLINTBEGIN(readability-identifier-naming)
    const auto X_WBi = beluga_estimation::Map<const beluga_estimation::SE2<T>>(conditioning_variables[0].data());
    const auto t_WBi_Bi = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(conditioning_variables[1].data());
    // NOLINTEND(readability-identifier-naming)
    if (jacobian) {
      // NOLINTNEXTLINE(readability-identifier-naming)
      auto J = beluga_estimation::Map<beluga_estimation::Matrix6<T>>(*jacobian);
      CalcMean(
          X_WBi, t_WBi_Bi, beluga_estimation::Map<beluga_estimation::SE2<T>>(mean.data()),
          beluga_estimation::Map<beluga_estimation::Vector3<T>>(mean.data() + 4), J);
    } else {
      CalcMean(
          X_WBi, t_WBi_Bi, beluga_estimation::Map<beluga_estimation::SE2<T>>(mean.data()),
          beluga_estimation::Map<beluga_estimation::Vector3<T>>(mean.data() + 4));
    }
  }

  void CalcCovariance(
      [[maybe_unused]] view<std_future::span<const T>> conditioning_variables,
      std_future::mdspan<T, 2> covariance) const override {
    auto cov = beluga_estimation::Map<beluga_estimation::Matrix6<T>>(covariance);
    CalcCovariance(cov);
  }

  void CalcResidual(
      view<std_future::span<const T>> dependent_variables,
      view<std_future::span<const T>> conditioning_variables,
      std_future::span<T> residual,
      std::optional<std_future::mdspan<T, 2>> jacobian,
      std::optional<std_future::mdspan<T, 2>> hessian) const override {
    BELUGA_ESTIMATION_ASSERT(dependent_variables.size() == 2 && conditioning_variables.size() == 2);
    BELUGA_ESTIMATION_ASSERT(dependent_variables[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(dependent_variables[1].size() == 3, "velocity variable must have dimension 3");
    BELUGA_ESTIMATION_ASSERT(conditioning_variables[0].size() == 4);
    BELUGA_ESTIMATION_DEMAND(conditioning_variables[1].size() == 3, "velocity variable must have dimension 3");
    BELUGA_ESTIMATION_ASSERT(residual.size() == 6);
    BELUGA_ESTIMATION_DEMAND(!hessian, "hessian computation is not supported");
    // NOLINTBEGIN(readability-identifier-naming)
    const auto X_WBj = beluga_estimation::Map<const beluga_estimation::SE2<T>>(dependent_variables[0].data());
    const auto t_WBj_Bj = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(dependent_variables[1].data());
    const auto X_WBi = beluga_estimation::Map<const beluga_estimation::SE2<T>>(conditioning_variables[0].data());
    const auto t_WBi_Bi = beluga_estimation::Map<const beluga_estimation::Vector3<T>>(conditioning_variables[1].data());
    // NOLINTEND(readability-identifier-naming)
    auto r = beluga_estimation::Map<beluga_estimation::Vector6<T>>(residual.data());
    if (jacobian) {
      // NOLINTNEXTLINE(readability-identifier-naming)
      auto J = beluga_estimation::Map<beluga_estimation::Matrix6<T>>(*jacobian);
      CalcResidual(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi, r, J);
    } else {
      CalcResidual(X_WBj, t_WBj_Bj, X_WBi, t_WBi_Bi, r);
    }
  }

 private:
  [[nodiscard]] const Identifier& PoseIId() const { return conditioning_ids_[0]; }
  [[nodiscard]] const Identifier& VelIId() const { return conditioning_ids_[1]; }
  [[nodiscard]] const Identifier& PoseJId() const { return dependent_ids_[0]; }
  [[nodiscard]] const Identifier& VelJId() const { return dependent_ids_[1]; }

  static T CalculateDt(const Identifier& pose_i_id, const Identifier& pose_j_id) {
    using std::chrono::duration;
    using std::chrono::duration_cast;
    return duration_cast<duration<T>>(pose_j_id.timestamp - pose_i_id.timestamp).count();
  }

  /// Demands a valid process noise before it builds error_distribution_, whose constructor only asserts.
  static const beluga_estimation::Matrix6<T>& ValidateProcessNoise(const beluga_estimation::Matrix6<T>& process_noise) {
    BELUGA_ESTIMATION_DEMAND(IsCovarianceMatrix(process_noise), "process_noise must be symmetric positive definite");
    return process_noise;
  }

  std::array<Identifier, 2> conditioning_ids_;  // [pose_i, vel_i]
  std::array<Identifier, 2> dependent_ids_;     // [pose_j, vel_j]
  T dt_;
  /// Zero-mean process noise over [pose tangent, velocity].
  beluga_estimation::NormalDistribution_<T, 6> error_distribution_;
};

using SE2ConstantVelocityKinematicConstraint = SE2ConstantVelocityKinematicConstraint_<DefaultScalar>;

}  // namespace beluga_estimation

#endif  // BELUGA_ESTIMATION_CONSTRAINTS_SE2_CONSTANT_VELOCITY_KINEMATIC_CONSTRAINT_HPP
