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

#ifndef BELUGA_PYTHON_TRAMPOLINES_HPP
#define BELUGA_PYTHON_TRAMPOLINES_HPP

/**
 * @file
 * @brief Pybind11 trampolines for Python implementations of Beluga interfaces.
 *
 * Trampolines pass arithmetic spans and mdspans as non-owning NumPy views and
 * object-valued views as lifetime-aware lazy Python views. Visitor callbacks
 * use an ephemeral proxy so borrowed objects are invalidated when the callback
 * finishes.
 */

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <beluga_estimation/common/random.hpp>
#include <beluga_estimation/common/slice.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_estimation/core/constraint.hpp>
#include <beluga_estimation/core/distribution.hpp>
#include <beluga_estimation/core/estimate.hpp>
#include <beluga_estimation/core/euclidean_distribution.hpp>
#include <beluga_estimation/core/locally_normal_constraint.hpp>
#include <beluga_estimation/core/manifold.hpp>
#include <beluga_estimation/core/network_visitor.hpp>
#include <beluga_estimation/core/value.hpp>
#include <beluga_estimation/core/variable.hpp>
#include <beluga_python/type_casters.hpp>

namespace py = pybind11;

namespace beluga_python {

// ============================================================================
// Pybind11 Trampolines
// ============================================================================

/// @brief Pybind11 trampoline class for polymorphic beluga_estimation::Variable subclasses implemented in Python.
/// @details Dispatches virtual member function overrides to Python using pybind11 macros.
class PyVariable : public beluga_estimation::Variable {
 public:
  using beluga_estimation::Variable::Variable;

  /// @brief Dispatches the manifold query to the Python override.
  /// @return Shared pointer to the manifold associated with this variable.
  [[nodiscard]] std::shared_ptr<const beluga_estimation::Manifold> Manifold() const override {
    PYBIND11_OVERRIDE_PURE(std::shared_ptr<const beluga_estimation::Manifold>, beluga_estimation::Variable, Manifold);
  }
};

/// @brief Pybind11 trampoline class for beluga_estimation::Manifold overrides in Python.
/// @details Dispatches manifold dimension queries, group retraction/difference operations, and
/// ambient coordinate lift/embed transformations to Python implementations using in-place NumPy arrays.
class PyManifold : public beluga_estimation::Manifold {
 public:
  using beluga_estimation::Manifold::Manifold;

  /// @brief Dispatches total ambient dimension query to the Python override.
  /// @return Total ambient space dimension.
  [[nodiscard]] std::size_t AmbientSize() const override {
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::Manifold, AmbientSize);
  }

  /// @brief Dispatches sub-manifold ambient dimension query for given tangent slices to Python.
  /// @param tangent_dims View of tangent dimension slices defining the sub-manifold.
  /// @return Sub-manifold ambient space dimension.
  [[nodiscard]] std::size_t AmbientSize(
      beluga_estimation::view<const beluga_estimation::contiguous_slice> tangent_dims) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::Manifold, AmbientSize, tangent_dims);
  }

  /// @brief Dispatches tangent space dimension query to the Python override.
  /// @return Tangent space dimension.
  [[nodiscard]] std::size_t TangentSize() const override {
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::Manifold, TangentSize);
  }

  /// @brief Dispatches the Plus group retraction operation to the Python override.
  /// @details Supplies inputs as NumPy arrays and passes destination span as a non-owning array view.
  /// @param lhs Base pose ambient coordinates.
  /// @param rhs Tangent step vector.
  /// @param result Preallocated output span to receive the retracted ambient coordinates.
  /// @param jacobian Optional Jacobian matrix.
  /// @param hessian Optional Hessian tensor.
  void Plus(
      beluga_estimation::std_future::span<const double> lhs,
      beluga_estimation::std_future::span<const double> rhs,
      beluga_estimation::std_future::span<double> result,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> jacobian = std::nullopt,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> hessian = std::nullopt) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Manifold, Plus, lhs, rhs, result);
  }

  /// @brief Dispatches the Minus group difference operation to the Python override.
  /// @details Supplies inputs as NumPy arrays and passes destination span as a non-owning array view.
  /// @param lhs Target pose ambient coordinates.
  /// @param rhs Reference pose ambient coordinates.
  /// @param result Preallocated output span to receive the tangent difference vector.
  /// @param jacobian Optional Jacobian matrix.
  /// @param hessian Optional Hessian tensor.
  void Minus(
      beluga_estimation::std_future::span<const double> lhs,
      beluga_estimation::std_future::span<const double> rhs,
      beluga_estimation::std_future::span<double> result,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> jacobian = std::nullopt,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> hessian = std::nullopt) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Manifold, Minus, lhs, rhs, result);
  }

  /// @brief Dispatches ambient coordinate lifting from a sub-manifold to the full ambient space.
  /// @param sub_ambient Input sub-manifold ambient coordinates.
  /// @param tangent_dims Tangent slices defining the sub-manifold.
  /// @param full_ambient Output span to receive full ambient coordinates.
  void LiftAmbient(
      beluga_estimation::std_future::span<const double> sub_ambient,
      beluga_estimation::view<const beluga_estimation::contiguous_slice> tangent_dims,
      beluga_estimation::std_future::span<double> full_ambient) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Manifold, LiftAmbient, sub_ambient, tangent_dims, full_ambient);
  }

  /// @brief Dispatches ambient coordinate embedding from the full manifold into a sub-manifold.
  /// @param full_ambient Input full ambient coordinates.
  /// @param tangent_dims Tangent slices defining the sub-manifold.
  /// @param sub_ambient Output span to receive sub-manifold ambient coordinates.
  void EmbedAmbient(
      beluga_estimation::std_future::span<const double> full_ambient,
      beluga_estimation::view<const beluga_estimation::contiguous_slice> tangent_dims,
      beluga_estimation::std_future::span<double> sub_ambient) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Manifold, EmbedAmbient, full_ambient, tangent_dims, sub_ambient);
  }

  /// @brief Dispatches sub-manifold extraction for specified tangent slices to the Python override.
  /// @param tangent_dims Tangent slices defining the sub-manifold.
  /// @return Shared pointer to the constructed sub-manifold.
  [[nodiscard]] std::shared_ptr<const beluga_estimation::Manifold> GetSubManifold(
      beluga_estimation::view<const beluga_estimation::contiguous_slice> tangent_dims) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        std::shared_ptr<const beluga_estimation::Manifold>, beluga_estimation::Manifold, GetSubManifold, tangent_dims);
  }
};

/// @brief Pybind11 trampoline class for beluga_estimation::Distribution overrides in Python.
/// @details Dispatches domain sizing, mean/covariance computation with preallocated NumPy buffers,
/// log-probability evaluations, random sampling, and the protected NVI DoMarginalize hook.
class PyDistribution : public beluga_estimation::Distribution {
 public:
  using beluga_estimation::Distribution::Distribution;

  /// @brief Dispatches domain dimension query to the Python override.
  /// @return Domain space dimension.
  [[nodiscard]] std::size_t DomainSize() const override {
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::Distribution, DomainSize);
  }

  /// @brief Dispatches distribution mean computation into a preallocated output buffer.
  /// @param mean Preallocated output span to receive the computed mean.
  void ComputeMean(beluga_estimation::std_future::span<double> mean) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Distribution, ComputeMean, mean);
  }

  /// @brief Dispatches distribution covariance computation into a preallocated 2D output buffer.
  /// @param covariance Preallocated 2D mdspan matrix to receive the computed covariance.
  void ComputeCovariance(beluga_estimation::std_future::mdspan<double, 2> covariance) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Distribution, ComputeCovariance, covariance);
  }

  /// @brief Dispatches log-probability density calculation for a state coordinate vector.
  /// @param value Input state coordinate span.
  /// @return Evaluated log-probability density.
  [[nodiscard]] double LogProbability(beluga_estimation::std_future::span<const double> value) const override {
    PYBIND11_OVERRIDE_PURE(double, beluga_estimation::Distribution, LogProbability, value);
  }

  /// @brief Dispatches random sampling to generate state samples into output spans.
  /// @param values View of destination spans to receive sampled states.
  /// @param gen Random number generator instance.
  void Sample(
      beluga_estimation::view<beluga_estimation::std_future::span<double>> values,
      beluga_estimation::RandomNumberGenerator& gen) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::Distribution, Sample, values, gen);
  }

 protected:
  /// @brief Dispatches the protected NVI marginalization hook to the Python override.
  /// @param dims Tangent slices to retain.
  /// @return Shared pointer to the marginalized distribution.
  [[nodiscard]] std::shared_ptr<beluga_estimation::Distribution> DoMarginalize(
      beluga_estimation::view<const beluga_estimation::contiguous_slice> dims) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        std::shared_ptr<beluga_estimation::Distribution>, beluga_estimation::Distribution, DoMarginalize, dims);
  }
};

/// @brief Pybind11 trampoline class for beluga_estimation::EuclideanDistribution overrides in Python.
/// @details Specializes distribution dispatching for Euclidean spaces using Eigen vector/matrix references
/// and protected NVI marginalization.
class PyEuclideanDistribution : public beluga_estimation::EuclideanDistribution {
 public:
  using beluga_estimation::EuclideanDistribution::EuclideanDistribution;

  /// @brief Dispatches Euclidean domain dimension query.
  /// @return Domain space dimension.
  [[nodiscard]] std::size_t DomainSize() const override {
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::EuclideanDistribution, DomainSize);
  }

  /// @brief Dispatches mean calculation into an Eigen vector reference.
  /// @param mean Mutable Eigen vector reference to receive the mean.
  void ComputeMean(beluga_estimation::Ref<beluga_estimation::VectorX<double>> mean) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::EuclideanDistribution, ComputeMean, mean);
  }

  /// @brief Dispatches covariance calculation into an Eigen matrix reference.
  /// @param cov Mutable Eigen matrix reference to receive the covariance.
  void ComputeCovariance(beluga_estimation::Ref<beluga_estimation::MatrixX<double>> cov) const override {
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::EuclideanDistribution, ComputeCovariance, cov);
  }

  /// @brief Dispatches log-probability evaluation for an Eigen vector.
  /// @param value Input state vector reference.
  /// @return Evaluated log-probability density.
  [[nodiscard]] double LogProbability(
      beluga_estimation::Ref<const beluga_estimation::VectorX<double>> value) const override {
    PYBIND11_OVERRIDE_PURE(double, beluga_estimation::EuclideanDistribution, LogProbability, value);
  }

  /// @brief Dispatches sampling into a view of Eigen vector references.
  /// @param values View of mutable Eigen vector references to receive samples.
  /// @param gen Random number generator instance.
  void Sample(
      beluga_estimation::view<beluga_estimation::Ref<beluga_estimation::VectorX<double>>> values,
      beluga_estimation::RandomNumberGenerator& gen) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::EuclideanDistribution, Sample, values, gen);
  }

 protected:
  /// @brief Dispatches the protected NVI marginalization hook for Euclidean distributions.
  /// @param dims Tangent slices to retain.
  /// @return Shared pointer to the marginalized distribution.
  [[nodiscard]] std::shared_ptr<beluga_estimation::Distribution> DoMarginalize(
      beluga_estimation::view<const beluga_estimation::contiguous_slice> dims) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        std::shared_ptr<beluga_estimation::Distribution>, beluga_estimation::EuclideanDistribution, DoMarginalize,
        dims);
  }
};

/// @brief Pybind11 trampoline class for beluga_estimation::Estimate overrides in Python.
/// @details Dispatches estimate variable queries and protected NVI hooks
/// (DoMarginalize, DoGetDistribution) to Python implementations. The variable
/// list is retained as backing storage because the C++ interface returns a
/// non-owning view; a broader concurrency-safe storage policy is deferred.
class PyEstimate : public beluga_estimation::Estimate {
 public:
  using beluga_estimation::Estimate::Estimate;

  PyEstimate() = default;
  explicit PyEstimate(std::vector<std::shared_ptr<const beluga_estimation::Variable>> vars) : vars_(std::move(vars)) {}

  /// @brief Dispatches variable retrieval from persistent instance storage.
  /// @return View of shared pointers to estimated variables.
  [[nodiscard]] beluga_estimation::view<std::shared_ptr<const beluga_estimation::Variable>> GetVariables()
      const noexcept override {
    return beluga_estimation::to_view(vars_);
  }

 protected:
  /// @brief Dispatches protected NVI marginalization over variable identifiers to Python.
  /// @param variable_ids Span of variable identifiers to retain in the marginalized estimate.
  /// @return Shared pointer to the marginalized estimate.
  [[nodiscard]] std::shared_ptr<beluga_estimation::Estimate> DoMarginalize(
      beluga_estimation::std_future::span<const beluga_estimation::Identifier> variable_ids) const override {
    PYBIND11_OVERRIDE_PURE(
        std::shared_ptr<beluga_estimation::Estimate>, beluga_estimation::Estimate, DoMarginalize, variable_ids);
  }

  /// @brief Dispatches protected NVI distribution retrieval hook to Python.
  /// @return Shared pointer to the joint probability distribution over estimated variables.
  ///
  /// This override is intentionally not noexcept because the Python callback
  /// and its return-value conversion may raise.
  [[nodiscard]] std::shared_ptr<const beluga_estimation::Distribution> DoGetDistribution() const override {
    py::gil_scoped_acquire gil;
    py::function f = py::get_override(this, "DoGetDistribution");
    if (f) {
      return f().cast<std::shared_ptr<const beluga_estimation::Distribution>>();
    }
    return nullptr;
  }

 private:
  std::vector<std::shared_ptr<const beluga_estimation::Variable>> vars_;
};

/// @brief Pybind11 trampoline class for polymorphic beluga_estimation::Constraint overrides in Python.
/// @details Dispatches dependency structure queries, likelihood evaluation, and sample generation to Python overrides.
class PyConstraint : public beluga_estimation::Constraint {
 public:
  using beluga_estimation::Constraint::Constraint;

  explicit PyConstraint(beluga_estimation::Identifier id) : beluga_estimation::Constraint(std::move(id)) {}
  PyConstraint(
      beluga_estimation::Identifier id,
      std::vector<beluga_estimation::Identifier> dep,
      std::vector<beluga_estimation::Identifier> cond)
      : beluga_estimation::Constraint(std::move(id)), dep_(std::move(dep)), cond_(std::move(cond)) {}

  /// @brief Checks whether the constraint defines dependent variables.
  /// @return True if dependent variables are present.
  [[nodiscard]] bool HasDependentVariables() const override { return !dep_.empty(); }

  /// @brief Checks whether the constraint defines conditioning variables.
  /// @return True if conditioning variables are present.
  [[nodiscard]] bool HasConditioningVariables() const override { return !cond_.empty(); }

  /// @brief Dispatches dependent variable identifier query returning span over persistent storage.
  /// @return Span of dependent variable identifiers.
  [[nodiscard]] beluga_estimation::std_future::span<const beluga_estimation::Identifier> DependentVariables()
      const override {
    return {dep_.data(), static_cast<std::ptrdiff_t>(dep_.size())};
  }

  /// @brief Dispatches conditioning variable identifier query returning span over persistent storage.
  /// @return Span of conditioning variable identifiers.
  [[nodiscard]] beluga_estimation::std_future::span<const beluga_estimation::Identifier> ConditioningVariables()
      const override {
    return {cond_.data(), static_cast<std::ptrdiff_t>(cond_.size())};
  }

  /// @brief Dispatches log-likelihood evaluation given dependent and conditioning variable values.
  /// @param dependent_values View of spans containing dependent variable state values.
  /// @param conditioning_values View of spans containing conditioning variable state values.
  /// @return Computed log-likelihood value.
  [[nodiscard]] double ComputeLogLikelihood(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> dependent_values,
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_values) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        double, beluga_estimation::Constraint, ComputeLogLikelihood, dependent_values, conditioning_values);
  }

  /// @brief Dispatches random sampling of dependent variables conditioned on conditioning variables.
  /// @param conditioning_values View of spans containing conditioning variable states.
  /// @param sampled_dependent_values Nested view of output spans to receive generated samples.
  /// @param generator Random number generator instance.
  void TakeSamples(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_values,
      beluga_estimation::view<beluga_estimation::view<beluga_estimation::std_future::span<double>>>
          sampled_dependent_values,
      beluga_estimation::RandomNumberGenerator& generator) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        void, beluga_estimation::Constraint, TakeSamples, conditioning_values, sampled_dependent_values, generator);
  }

 private:
  std::vector<beluga_estimation::Identifier> dep_;
  std::vector<beluga_estimation::Identifier> cond_;
};

/// @brief Pybind11 trampoline class for beluga_estimation::LocallyNormalConstraint overrides in Python.
/// @details Extends constraint trampoline with mean, covariance, and residual error computations
/// for locally normal Gaussian constraints.
class PyLocallyNormalConstraint : public beluga_estimation::LocallyNormalConstraint {
 public:
  using beluga_estimation::LocallyNormalConstraint::LocallyNormalConstraint;

  explicit PyLocallyNormalConstraint(beluga_estimation::Identifier id)
      : beluga_estimation::LocallyNormalConstraint(std::move(id)) {}
  PyLocallyNormalConstraint(
      beluga_estimation::Identifier id,
      std::vector<beluga_estimation::Identifier> dep,
      std::vector<beluga_estimation::Identifier> cond)
      : beluga_estimation::LocallyNormalConstraint(std::move(id)), dep_(std::move(dep)), cond_(std::move(cond)) {}

  /// @brief Checks whether the constraint defines dependent variables.
  /// @return True if dependent variables are present.
  [[nodiscard]] bool HasDependentVariables() const override { return !dep_.empty(); }

  /// @brief Checks whether the constraint defines conditioning variables.
  /// @return True if conditioning variables are present.
  [[nodiscard]] bool HasConditioningVariables() const override { return !cond_.empty(); }

  /// @brief Dispatches dependent variable query returning span over persistent storage.
  /// @return Span of dependent variable identifiers.
  [[nodiscard]] beluga_estimation::std_future::span<const beluga_estimation::Identifier> DependentVariables()
      const override {
    return {dep_.data(), static_cast<std::ptrdiff_t>(dep_.size())};
  }

  /// @brief Dispatches conditioning variable query returning span over persistent storage.
  /// @return Span of conditioning variable identifiers.
  [[nodiscard]] beluga_estimation::std_future::span<const beluga_estimation::Identifier> ConditioningVariables()
      const override {
    return {cond_.data(), static_cast<std::ptrdiff_t>(cond_.size())};
  }

  /// @brief Dispatches log-likelihood evaluation given dependent and conditioning variable values.
  /// @param dependent_values View of spans containing dependent variable state values.
  /// @param conditioning_values View of spans containing conditioning variable state values.
  /// @return Computed log-likelihood value.
  [[nodiscard]] double ComputeLogLikelihood(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> dependent_values,
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_values) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        double, beluga_estimation::LocallyNormalConstraint, ComputeLogLikelihood, dependent_values,
        conditioning_values);
  }

  /// @brief Dispatches sample generation for dependent variables conditioned on conditioning variables.
  /// @param conditioning_values View of spans containing conditioning variable states.
  /// @param sampled_dependent_values Nested view of output spans to receive generated samples.
  /// @param generator Random number generator instance.
  void TakeSamples(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_values,
      beluga_estimation::view<beluga_estimation::view<beluga_estimation::std_future::span<double>>>
          sampled_dependent_values,
      beluga_estimation::RandomNumberGenerator& generator) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        void, beluga_estimation::LocallyNormalConstraint, TakeSamples, conditioning_values, sampled_dependent_values,
        generator);
  }

  /// @brief Dispatches predicted mean calculation given conditioning variable states.
  /// @param conditioning_variables View of spans containing conditioning variable states.
  /// @param mean Output span to receive predicted mean.
  /// @param jacobian Optional Jacobian matrix.
  /// @param hessian Optional Hessian tensor.
  void CalcMean(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_variables,
      beluga_estimation::std_future::span<double> mean,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> jacobian = std::nullopt,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> hessian = std::nullopt) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(void, beluga_estimation::LocallyNormalConstraint, CalcMean, conditioning_variables, mean);
  }

  /// @brief Dispatches predicted covariance calculation given conditioning variable states.
  /// @param conditioning_variables View of spans containing conditioning variable states.
  /// @param covariance Output 2D mdspan matrix to receive predicted covariance.
  void CalcCovariance(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_variables,
      beluga_estimation::std_future::mdspan<double, 2> covariance) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        void, beluga_estimation::LocallyNormalConstraint, CalcCovariance, conditioning_variables, covariance);
  }

  /// @brief Dispatches residual error calculation between dependent and conditioning variable values.
  /// @param dependent_variables View of spans containing dependent variable states.
  /// @param conditioning_variables View of spans containing conditioning variable states.
  /// @param residual Output span to receive residual vector.
  /// @param jacobian Optional Jacobian matrix.
  /// @param hessian Optional Hessian tensor.
  void CalcResidual(
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> dependent_variables,
      beluga_estimation::view<beluga_estimation::std_future::span<const double>> conditioning_variables,
      beluga_estimation::std_future::span<double> residual,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> jacobian = std::nullopt,
      std::optional<beluga_estimation::std_future::mdspan<double, 2>> hessian = std::nullopt) const override {
    ScopedViewLifetime view_lifetime;
    PYBIND11_OVERRIDE_PURE(
        void, beluga_estimation::LocallyNormalConstraint, CalcResidual, dependent_variables, conditioning_variables,
        residual);
  }

  /// @brief Dispatches residual vector dimension query.
  /// @return Dimension of the residual vector.
  [[nodiscard]] std::size_t ResidualSize() const override {
    PYBIND11_OVERRIDE_PURE(std::size_t, beluga_estimation::LocallyNormalConstraint, ResidualSize);
  }

 private:
  std::vector<beluga_estimation::Identifier> dep_;
  std::vector<beluga_estimation::Identifier> cond_;
};

/// @brief Pybind11 trampoline class for beluga_estimation::DynamicBayesianNetworkVisitor overrides in Python.
/// @details Dispatches network node visits (Variable, Constraint, AbstractValue) to Python callbacks
/// (VisitVariable, VisitConstraint, VisitValue) while guarding each visited node with an EphemeralProxy
/// lifecycle token that is invalidated immediately upon callback completion to prevent stale reuse.
class PyDynamicBayesianNetworkVisitor : public beluga_estimation::DynamicBayesianNetworkVisitor {
 public:
  using beluga_estimation::DynamicBayesianNetworkVisitor::DynamicBayesianNetworkVisitor;

  /// @brief Wraps the visited variable in an EphemeralProxy guard and dispatches to VisitVariable in Python.
  /// @param variable Reference to visited variable.
  void Visit(const beluga_estimation::Variable& variable) override {
    py::gil_scoped_acquire gil;
    py::function f = py::get_override(this, "VisitVariable");
    if (!f) {
      return;
    }

    py::object ephem_cls = py::module_::import("beluga_python.core").attr("EphemeralProxy");
    py::list token;
    token.append(true);
    auto shared_var = std::shared_ptr<beluga_estimation::Variable>(
        const_cast<beluga_estimation::Variable*>(&variable), [](beluga_estimation::Variable*) {});
    py::object py_var = py::cast(shared_var);
    py::object proxy = ephem_cls(py_var, token);
    try {
      f(proxy);
    } catch (...) {
      token[0] = false;
      throw;
    }
    token[0] = false;
  }

  /// @brief Wraps the visited constraint in an EphemeralProxy guard and dispatches to VisitConstraint in Python.
  /// @param constraint Reference to visited constraint.
  void Visit(const beluga_estimation::Constraint& constraint) override {
    py::gil_scoped_acquire gil;
    py::function f = py::get_override(this, "VisitConstraint");
    if (!f) {
      return;
    }

    py::object ephem_cls = py::module_::import("beluga_python.core").attr("EphemeralProxy");
    py::list token;
    token.append(true);
    auto shared_c = std::shared_ptr<beluga_estimation::Constraint>(
        const_cast<beluga_estimation::Constraint*>(&constraint), [](beluga_estimation::Constraint*) {});
    py::object py_c = py::cast(shared_c);
    py::object proxy = ephem_cls(py_c, token);
    try {
      f(proxy);
    } catch (...) {
      token[0] = false;
      throw;
    }
    token[0] = false;
  }

  /// @brief Wraps the visited abstract value in an EphemeralProxy guard and dispatches to VisitValue in Python.
  /// @param value Reference to visited abstract value.
  void Visit(const beluga_estimation::AbstractValue& value) override {
    py::gil_scoped_acquire gil;
    py::function f = py::get_override(this, "VisitValue");
    if (!f) {
      return;
    }

    py::object ephem_cls = py::module_::import("beluga_python.core").attr("EphemeralProxy");
    py::list token;
    token.append(true);
    auto shared_v = std::shared_ptr<beluga_estimation::AbstractValue>(
        const_cast<beluga_estimation::AbstractValue*>(&value), [](beluga_estimation::AbstractValue*) {});
    py::object py_v = py::cast(shared_v);
    py::object proxy = ephem_cls(py_v, token);
    try {
      f(proxy);
    } catch (...) {
      token[0] = false;
      throw;
    }
    token[0] = false;
  }
};

}  // namespace beluga_python

#endif  // BELUGA_PYTHON_TRAMPOLINES_HPP
