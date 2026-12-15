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
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <pybind11/chrono.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <beluga_estimation/common/slice.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_estimation/core/constraint.hpp>
#include <beluga_estimation/core/distribution.hpp>
#include <beluga_estimation/core/estimate.hpp>
#include <beluga_estimation/core/estimate_store.hpp>
#include <beluga_estimation/core/euclidean_distribution.hpp>
#include <beluga_estimation/core/graphviz_dumper.hpp>
#include <beluga_estimation/core/identifiable.hpp>
#include <beluga_estimation/core/identifier.hpp>
#include <beluga_estimation/core/locally_normal_constraint.hpp>
#include <beluga_estimation/core/manifold.hpp>
#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/core/network_visitor.hpp>
#include <beluga_estimation/core/on_manifold_estimate.hpp>
#include <beluga_estimation/core/tangent_distribution.hpp>
#include <beluga_estimation/core/value.hpp>
#include <beluga_estimation/core/variable.hpp>
#include <beluga_python/common/error.hpp>
#include <beluga_python/common/reset_wrapper.hpp>
#include <beluga_python/trampolines.hpp>

namespace py = pybind11;

namespace beluga_python {

/// @brief Native C++ implementation of EphemeralProxy guard.
/// @details Forwards member and attribute access to the underlying target while validating the lifetime token.
/// @note The proxy intentionally remains an `EphemeralProxy` at runtime. It forwards the target's concrete Python
/// class through `__class__`, preserving `isinstance()` checks and subclass-specific methods without weakening the
/// lifetime guard. Consequently, `type(proxy)` remains `EphemeralProxy` by design.
class EphemeralProxy {
 public:
  EphemeralProxy(py::object target, py::list token) : target_(std::move(target)), token_(std::move(token)) {}

  void CheckValid() const {
    if (token_.empty() || !token_[0].cast<bool>()) {
      throw std::runtime_error("Attempted to reuse invalid/reset data object. Data was already consumed.");
    }
  }

  [[nodiscard]] bool IsValid() const { return !token_.empty() && token_[0].cast<bool>(); }

  /// @brief Returns the concrete Python class exposed by the borrowed target.
  /// @note This affects `proxy.__class__`; the proxy's runtime type remains `EphemeralProxy`.
  py::object GetClass() const {
    CheckValid();
    return target_.attr("__class__");
  }

  std::uintptr_t Address() const {
    CheckValid();
    py::object addr = target_.attr("Address");
    if (py::isinstance<py::function>(addr)) {
      return addr().cast<std::uintptr_t>();
    }
    return addr.cast<std::uintptr_t>();
  }

  py::object GetAttr(const std::string& name) const {
    CheckValid();
    if (name == "Data") {
      throw py::attribute_error("EphemeralProxy does not expose the borrowed object through Data()");
    }
    py::object attr = target_.attr(name.c_str());
    if (py::isinstance<py::function>(attr)) {
      py::list token = token_;
      return py::cpp_function([attr, token](py::args args, py::kwargs kwargs) {
        if (token.empty() || !token[0].cast<bool>()) {
          throw std::runtime_error("Attempted to reuse invalid/reset data object. Data was already consumed.");
        }
        return attr(*args, **kwargs);
      });
    }
    return attr;
  }

  void SetAttr(const std::string& name, py::object value) {
    CheckValid();
    target_.attr(name.c_str()) = std::move(value);
  }

  std::string Repr() const {
    CheckValid();
    return py::repr(target_).cast<std::string>();
  }

  bool Equal(py::object other) const {
    CheckValid();
    return target_.equal(other);
  }

 private:
  py::object target_;
  py::list token_;
};

namespace {

/// @brief Registers the lifetime-aware lazy object view adapter.
void bind_lazy_object_view(py::module_& m) {
  py::class_<beluga_python::LazyObjectView>(m, "LazyObjectView")
      .def("__len__", &beluga_python::LazyObjectView::Size)
      .def("__getitem__", &beluga_python::LazyObjectView::GetItem)
      .def("__iter__", &beluga_python::LazyObjectView::Iter);
}

/// @brief Registers the native C++ ephemeral proxy guard.
void bind_ephemeral_proxy(py::module_& m) {
  // --------------------------------------------------------------------------
  // Native C++ Ephemeral Proxy Guard
  // --------------------------------------------------------------------------
  py::class_<EphemeralProxy>(m, "EphemeralProxy")
      .def(py::init<py::object, py::list>(), py::arg("target"), py::arg("validity_token"))
      .def(
          "__getattribute__",
          [](py::object self, const std::string& name) -> py::object {
            auto& proxy = self.cast<EphemeralProxy&>();
            if (name == "__class__") {
              // Preserve Python-level type checks while keeping the lifetime guard as the runtime object type.
              return proxy.GetClass();
            }
            return py::module_::import("builtins").attr("object").attr("__getattribute__")(self, name);
          })
      .def("__getattr__", &EphemeralProxy::GetAttr)
      .def("__setattr__", &EphemeralProxy::SetAttr)
      .def("IsValid", &EphemeralProxy::IsValid)
      .def("Address", &EphemeralProxy::Address)
      .def("__repr__", &EphemeralProxy::Repr)
      .def("__eq__", &EphemeralProxy::Equal);
}

/// @brief Registers identifiers and value bindings.
void bind_identifiers_and_values(py::module_& m) {
  // --------------------------------------------------------------------------
  // Identifier
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::Identifier>(m, "Identifier")
      .def(
          py::init<std::string, beluga_estimation::TimePoint>(), py::arg("name"),
          py::arg("timestamp") = beluga_estimation::TimePoint{std::chrono::nanoseconds{0}})
      .def_readwrite("name", &beluga_estimation::Identifier::name)
      .def_readwrite("timestamp", &beluga_estimation::Identifier::timestamp)
      .def("__eq__", &beluga_estimation::Identifier::operator==)
      .def(
          "__hash__",
          [](const beluga_estimation::Identifier& id) { return std::hash<beluga_estimation::Identifier>{}(id); })
      .def("__repr__", [](const beluga_estimation::Identifier& id) {
        std::ostringstream ss;
        ss << id;
        return ss.str();
      });

  // --------------------------------------------------------------------------
  // Identifiable
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::Identifiable, std::shared_ptr<beluga_estimation::Identifiable>>(m, "Identifiable")
      .def("Id", &beluga_estimation::Identifiable::Id);

  // --------------------------------------------------------------------------
  // AbstractValue & ValueDouble
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::AbstractValue, beluga_estimation::Identifiable,
      std::shared_ptr<beluga_estimation::AbstractValue>>(m, "AbstractValue")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"))
      .def("Id", &beluga_estimation::AbstractValue::Id)
      .def("Address", [](const beluga_estimation::AbstractValue& v) { return reinterpret_cast<std::uintptr_t>(&v); });

  py::class_<
      beluga_estimation::Value<double>, beluga_estimation::AbstractValue,
      std::shared_ptr<beluga_estimation::Value<double>>>(m, "ValueDouble")
      .def(py::init<beluga_estimation::Identifier, double>(), py::arg("id"), py::arg("data"))
      .def("GetData", &beluga_estimation::Value<double>::GetData);
}

/// @brief Registers manifold and distribution bindings.
void bind_manifolds_and_distributions(py::module_& m) {
  // --------------------------------------------------------------------------
  // Manifold
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::Manifold, PyManifold, std::shared_ptr<beluga_estimation::Manifold>>(m, "Manifold")
      .def(py::init<>())
      .def("AmbientSize", [](const beluga_estimation::Manifold& self) { return self.AmbientSize(); })
      .def("TangentSize", &beluga_estimation::Manifold::TangentSize)
      .def(
          "Plus",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> lhs,
             py::array_t<double, py::array::c_style | py::array::forcecast> rhs,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            if (out) {
              self.Plus(
                  beluga_estimation::std_future::span<const double>(lhs.data(), lhs.size()),
                  beluga_estimation::std_future::span<const double>(rhs.data(), rhs.size()),
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> result(self.AmbientSize());
            self.Plus(
                beluga_estimation::std_future::span<const double>(lhs.data(), lhs.size()),
                beluga_estimation::std_future::span<const double>(rhs.data(), rhs.size()),
                beluga_estimation::std_future::span<double>(result.mutable_data(), result.size()));
            return result;
          },
          py::arg("lhs"), py::arg("rhs"), py::arg("out") = std::nullopt)
      .def(
          "Minus",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> lhs,
             py::array_t<double, py::array::c_style | py::array::forcecast> rhs,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            if (out) {
              self.Minus(
                  beluga_estimation::std_future::span<const double>(lhs.data(), lhs.size()),
                  beluga_estimation::std_future::span<const double>(rhs.data(), rhs.size()),
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> result(self.TangentSize());
            self.Minus(
                beluga_estimation::std_future::span<const double>(lhs.data(), lhs.size()),
                beluga_estimation::std_future::span<const double>(rhs.data(), rhs.size()),
                beluga_estimation::std_future::span<double>(result.mutable_data(), result.size()));
            return result;
          },
          py::arg("lhs"), py::arg("rhs"), py::arg("out") = std::nullopt)
      .def(
          "GetSubManifold",
          [](const beluga_estimation::Manifold& self, const std::vector<beluga_estimation::contiguous_slice>& dims) {
            auto sub = self.GetSubManifold(dims);
            return sub ? std::const_pointer_cast<beluga_estimation::Manifold>(sub) : nullptr;
          },
          py::arg("dims"))
      .def(
          "LiftAmbient",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> sub_ambient,
             const std::vector<beluga_estimation::contiguous_slice>& dims,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t size = self.AmbientSize();
            if (out) {
              if (out->ndim() != 1 || static_cast<std::size_t>(out->shape(0)) != size) {
                throw py::value_error("out shape does not match AmbientSize()");
              }
              std::fill_n(out->mutable_data(), size, 0.0);
              self.LiftAmbient(
                  beluga_estimation::std_future::span<const double>(sub_ambient.data(), sub_ambient.size()), dims,
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> full_ambient(size);
            std::fill_n(full_ambient.mutable_data(), size, 0.0);
            self.LiftAmbient(
                beluga_estimation::std_future::span<const double>(sub_ambient.data(), sub_ambient.size()), dims,
                beluga_estimation::std_future::span<double>(full_ambient.mutable_data(), full_ambient.size()));
            return full_ambient;
          },
          py::arg("sub_ambient"), py::arg("dims"), py::arg("out") = std::nullopt)
      .def(
          "EmbedAmbient",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> full_ambient,
             const std::vector<beluga_estimation::contiguous_slice>& dims,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t sub_size = self.AmbientSize(dims);
            if (out) {
              if (out->ndim() != 1 || static_cast<std::size_t>(out->shape(0)) != sub_size) {
                throw py::value_error("out shape does not match sub manifold AmbientSize");
              }
              self.EmbedAmbient(
                  beluga_estimation::std_future::span<const double>(full_ambient.data(), full_ambient.size()), dims,
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> sub_ambient(sub_size);
            self.EmbedAmbient(
                beluga_estimation::std_future::span<const double>(full_ambient.data(), full_ambient.size()), dims,
                beluga_estimation::std_future::span<double>(sub_ambient.mutable_data(), sub_ambient.size()));
            return sub_ambient;
          },
          py::arg("full_ambient"), py::arg("dims"), py::arg("out") = std::nullopt)
      .def(
          "LiftTangent",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> sub_tangent,
             const std::vector<beluga_estimation::contiguous_slice>& dims,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t size = self.TangentSize();
            if (out) {
              if (out->ndim() != 1 || static_cast<std::size_t>(out->shape(0)) != size) {
                throw py::value_error("out shape does not match TangentSize()");
              }
              std::fill_n(out->mutable_data(), size, 0.0);
              self.LiftTangent(
                  beluga_estimation::std_future::span<const double>(sub_tangent.data(), sub_tangent.size()), dims,
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> full_tangent(size);
            std::fill_n(full_tangent.mutable_data(), size, 0.0);
            self.LiftTangent(
                beluga_estimation::std_future::span<const double>(sub_tangent.data(), sub_tangent.size()), dims,
                beluga_estimation::std_future::span<double>(full_tangent.mutable_data(), full_tangent.size()));
            return full_tangent;
          },
          py::arg("sub_tangent"), py::arg("dims"), py::arg("out") = std::nullopt)
      .def(
          "EmbedTangent",
          [](const beluga_estimation::Manifold& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> full_tangent,
             const std::vector<beluga_estimation::contiguous_slice>& dims,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t total_sub = 0;
            for (const auto& dim : dims) {
              const std::size_t start = dim.start.value_or(0);
              const std::size_t end = dim.end.value_or(self.TangentSize());
              total_sub += end - start;
            }
            if (out) {
              if (out->ndim() != 1 || static_cast<std::size_t>(out->shape(0)) != total_sub) {
                throw py::value_error("out shape does not match sub tangent size");
              }
              self.EmbedTangent(
                  beluga_estimation::std_future::span<const double>(full_tangent.data(), full_tangent.size()), dims,
                  beluga_estimation::std_future::span<double>(out->mutable_data(), out->size()));
              return *out;
            }
            py::array_t<double> sub_tangent(total_sub);
            self.EmbedTangent(
                beluga_estimation::std_future::span<const double>(full_tangent.data(), full_tangent.size()), dims,
                beluga_estimation::std_future::span<double>(sub_tangent.mutable_data(), sub_tangent.size()));
            return sub_tangent;
          },
          py::arg("full_tangent"), py::arg("dims"), py::arg("out") = std::nullopt)
      .def("Address", [](const beluga_estimation::Manifold& self) { return reinterpret_cast<std::uintptr_t>(&self); });

  // --------------------------------------------------------------------------
  // Distribution, EuclideanDistribution, TangentDistribution
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::Distribution, PyDistribution, std::shared_ptr<beluga_estimation::Distribution>>(
      m, "Distribution")
      .def(py::init<>())
      .def("DomainSize", &beluga_estimation::Distribution::DomainSize)
      .def(
          "ComputeMean",
          [](const beluga_estimation::Distribution& self,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t dim = self.DomainSize();
            if (out) {
              if (out->ndim() != 1 || static_cast<std::size_t>(out->shape(0)) != dim) {
                throw py::value_error("Output buffer shape does not match DomainSize()");
              }
              self.ComputeMean(beluga_estimation::std_future::span<double>(out->mutable_data(), dim));
              return *out;
            }
            py::array_t<double> mean(dim);
            self.ComputeMean(beluga_estimation::std_future::span<double>(mean.mutable_data(), dim));
            return mean;
          },
          py::arg("out") = std::nullopt)
      .def(
          "ComputeCovariance",
          [](const beluga_estimation::Distribution& self,
             std::optional<py::array_t<double>> out) -> py::array_t<double> {
            std::size_t n = self.DomainSize();
            if (auto* td = dynamic_cast<const beluga_estimation::TangentDistribution*>(&self)) {
              n = td->GetEmbeddedDistribution()->DomainSize();
            }
            if (out) {
              if (out->ndim() != 2 || static_cast<std::size_t>(out->shape(0)) != n ||
                  static_cast<std::size_t>(out->shape(1)) != n) {
                throw py::value_error("Output buffer shape does not match (N, N)");
              }
              auto cov_span = beluga_estimation::std_future::mdspan<double, 2>(out->mutable_data(), n, n);
              self.ComputeCovariance(cov_span);
              return *out;
            }
            py::array_t<double> cov({n, n});
            auto cov_span = beluga_estimation::std_future::mdspan<double, 2>(cov.mutable_data(), n, n);
            self.ComputeCovariance(cov_span);
            return cov;
          },
          py::arg("out") = std::nullopt)
      .def(
          "LogProbability",
          [](const beluga_estimation::Distribution& self,
             py::array_t<double, py::array::c_style | py::array::forcecast> val) -> double {
            return self.LogProbability(beluga_estimation::std_future::span<const double>(val.data(), val.size()));
          },
          py::arg("val"))
      .def(
          "Sample",
          [](const beluga_estimation::Distribution& self, std::size_t count,
             beluga_estimation::RandomNumberGenerator& rng) {
            std::size_t dim = self.DomainSize();
            py::array_t<double> samples({count, dim});
            std::vector<beluga_estimation::std_future::span<double>> spans;
            spans.reserve(count);
            for (std::size_t i = 0; i < count; ++i) {
              spans.emplace_back(samples.mutable_data() + i * dim, dim);
            }
            self.Sample(beluga_estimation::to_view(spans), rng);
            return samples;
          },
          py::arg("count"), py::arg("rng"))
      .def(
          "Marginalize",
          [](const beluga_estimation::Distribution& self,
             const std::vector<beluga_estimation::contiguous_slice>& dims) { return self.Marginalize(dims); },
          py::arg("dims"))
      .def("Address", [](const beluga_estimation::Distribution& self) {
        return reinterpret_cast<std::uintptr_t>(&self);
      });

  py::class_<
      beluga_estimation::EuclideanDistribution, PyEuclideanDistribution, beluga_estimation::Distribution,
      std::shared_ptr<beluga_estimation::EuclideanDistribution>>(m, "EuclideanDistribution")
      .def(py::init<>());

  py::class_<
      beluga_estimation::TangentDistribution, beluga_estimation::Distribution,
      std::shared_ptr<beluga_estimation::TangentDistribution>>(m, "TangentDistribution")
      .def(
          "GetManifold",
          [](const beluga_estimation::TangentDistribution& self) {
            return std::const_pointer_cast<beluga_estimation::Manifold>(self.GetManifold());
          })
      .def(
          "GetEmbeddedDistribution",
          [](const beluga_estimation::TangentDistribution& self) {
            return std::const_pointer_cast<beluga_estimation::EuclideanDistribution>(self.GetEmbeddedDistribution());
          })
      .def("GetOrigin", [](const beluga_estimation::TangentDistribution& self) {
        std::size_t dim = self.GetManifold()->AmbientSize();
        py::array_t<double> origin(dim);
        self.GetOrigin(beluga_estimation::std_future::span<double>(origin.mutable_data(), dim));
        return origin;
      });
}

/// @brief Registers variable and estimate bindings.
void bind_variables_and_estimates(py::module_& m) {
  // --------------------------------------------------------------------------
  // Variable
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::Variable, PyVariable, beluga_estimation::Identifiable,
      std::shared_ptr<beluga_estimation::Variable>>(m, "Variable")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"))
      .def("Id", &beluga_estimation::Variable::Id)
      .def(
          "Manifold",
          [](const beluga_estimation::Variable& self) {
            return std::const_pointer_cast<beluga_estimation::Manifold>(self.Manifold());
          })
      .def(
          "GetDistribution",
          [](const beluga_estimation::Variable& self, const beluga_estimation::Estimate& est) {
            auto dist = self.GetDistribution(est);
            return dist ? std::const_pointer_cast<beluga_estimation::Distribution>(dist) : nullptr;
          },
          py::arg("estimate"))
      .def(
          "Data",
          [](const beluga_estimation::Variable& self) -> py::object {
            return py::cast(&self, py::return_value_policy::reference);
          })
      .def("IsValid", [](const beluga_estimation::Variable&) -> bool { return true; })
      .def("Address", [](const beluga_estimation::Variable& self) { return reinterpret_cast<std::uintptr_t>(&self); });

  // --------------------------------------------------------------------------
  // Estimate & OnManifoldEstimate
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::Estimate, PyEstimate, std::shared_ptr<beluga_estimation::Estimate>>(m, "Estimate")
      .def(py::init<>())
      .def(
          py::init([](const std::vector<std::shared_ptr<beluga_estimation::Variable>>& vars) {
            std::vector<std::shared_ptr<const beluga_estimation::Variable>> const_vars(vars.begin(), vars.end());
            return std::make_shared<PyEstimate>(std::move(const_vars));
          }),
          py::arg("variables"))
      .def(
          "GetVariables",
          [](const beluga_estimation::Estimate& self) {
            std::vector<std::shared_ptr<beluga_estimation::Variable>> res;
            for (const auto& v : self.GetVariables()) {
              res.push_back(std::const_pointer_cast<beluga_estimation::Variable>(v));
            }
            return res;
          })
      .def(
          "GetDistribution",
          [](const beluga_estimation::Estimate& self) {
            auto d = self.GetDistribution();
            return d ? std::const_pointer_cast<beluga_estimation::Distribution>(d) : nullptr;
          })
      .def(
          "Marginalize",
          [](const beluga_estimation::Estimate& self, const std::vector<beluga_estimation::Identifier>& ids) {
            return self.Marginalize(
                beluga_estimation::std_future::span<const beluga_estimation::Identifier>(ids.data(), ids.size()));
          },
          py::arg("variable_ids"))
      .def(
          "Marginalize",
          [](const beluga_estimation::Estimate& self, const beluga_estimation::Identifier& id) {
            return self.Marginalize(id);
          },
          py::arg("variable_id"));

  py::class_<
      beluga_estimation::OnManifoldEstimate, beluga_estimation::Estimate,
      std::shared_ptr<beluga_estimation::OnManifoldEstimate>>(m, "OnManifoldEstimate")
      .def(py::init([](const std::vector<std::shared_ptr<beluga_estimation::Variable>>& vars,
                       std::shared_ptr<beluga_estimation::TangentDistribution> dist) {
        std::vector<std::shared_ptr<const beluga_estimation::Variable>> const_vars(vars.begin(), vars.end());
        return std::make_shared<beluga_estimation::OnManifoldEstimate>(std::move(const_vars), std::move(dist));
      }));
}

/// @brief Registers estimate-store bindings.
void bind_estimate_store(py::module_& m) {
  // --------------------------------------------------------------------------
  // EstimateStore
  // --------------------------------------------------------------------------
  py::enum_<beluga_estimation::MatchScope> match_scope_enum(m, "MatchScope");
  match_scope_enum.value("kExact", beluga_estimation::MatchScope::kExact)
      .value("kSemantic", beluga_estimation::MatchScope::kSemantic)
      .export_values();

  py::class_<beluga_estimation::EstimateStore, std::shared_ptr<beluga_estimation::EstimateStore>> est_store(
      m, "EstimateStore");
  est_store.attr("MatchScope") = match_scope_enum;

  est_store.def(py::init<>())
      .def(
          "Add",
          [](beluga_estimation::EstimateStore& self, const beluga_estimation::Identifier& id,
             std::shared_ptr<beluga_estimation::Estimate> est,
             beluga_estimation::MatchScope scope) { return self.Add(id, std::move(est), scope); },
          py::arg("id"), py::arg("estimate"), py::arg("scope") = beluga_estimation::MatchScope::kExact)
      .def(
          "Get",
          [](const beluga_estimation::EstimateStore& self, const beluga_estimation::Identifier& id) {
            auto e = self.Get(id);
            return e ? std::const_pointer_cast<beluga_estimation::Estimate>(e) : nullptr;
          },
          py::arg("id"))
      .def(
          "GetLatest",
          [](const beluga_estimation::EstimateStore& self, const std::string& name) {
            auto e = self.GetLatest(name);
            return e ? std::const_pointer_cast<beluga_estimation::Estimate>(e) : nullptr;
          },
          py::arg("name"))
      .def(
          "Remove",
          [](beluga_estimation::EstimateStore& self, const beluga_estimation::Identifier& id,
             beluga_estimation::MatchScope scope) { return self.Remove(id, scope); },
          py::arg("id"), py::arg("scope") = beluga_estimation::MatchScope::kExact)
      .def("Clear", &beluga_estimation::EstimateStore::Clear)
      .def("Size", &beluga_estimation::EstimateStore::Size);
}

/// @brief Registers constraint bindings.
void bind_constraints(py::module_& m) {
  // --------------------------------------------------------------------------
  // Constraint & LocallyNormalConstraint
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::Constraint, PyConstraint, beluga_estimation::Identifiable,
      std::shared_ptr<beluga_estimation::Constraint>>(m, "Constraint")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"))
      .def(
          py::init<
              beluga_estimation::Identifier, std::vector<beluga_estimation::Identifier>,
              std::vector<beluga_estimation::Identifier>>(),
          py::arg("id"), py::arg("dep") = std::vector<beluga_estimation::Identifier>{},
          py::arg("cond") = std::vector<beluga_estimation::Identifier>{})
      .def("Id", &beluga_estimation::Constraint::Id)
      .def("HasDependentVariables", &beluga_estimation::Constraint::HasDependentVariables)
      .def("HasConditioningVariables", &beluga_estimation::Constraint::HasConditioningVariables)
      .def(
          "DependentVariables",
          [](const beluga_estimation::Constraint& self) {
            auto s = self.DependentVariables();
            return std::vector<beluga_estimation::Identifier>(s.begin(), s.end());
          })
      .def(
          "ConditioningVariables",
          [](const beluga_estimation::Constraint& self) {
            auto s = self.ConditioningVariables();
            return std::vector<beluga_estimation::Identifier>(s.begin(), s.end());
          })
      .def(
          "ComputeLogLikelihood",
          [](const beluga_estimation::Constraint& self,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& dep,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& cond) -> double {
            std::vector<beluga_estimation::std_future::span<const double>> dep_spans;
            dep_spans.reserve(dep.size());
            for (const auto& a : dep) {
              dep_spans.emplace_back(a.data(), a.size());
            }
            std::vector<beluga_estimation::std_future::span<const double>> cond_spans;
            cond_spans.reserve(cond.size());
            for (const auto& a : cond) {
              cond_spans.emplace_back(a.data(), a.size());
            }
            return self.ComputeLogLikelihood(
                beluga_estimation::to_view(dep_spans), beluga_estimation::to_view(cond_spans));
          },
          py::arg("dependent"), py::arg("conditioning"))
      .def(
          "TakeSamples",
          [](const beluga_estimation::Constraint& self,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& cond, std::size_t count,
             beluga_estimation::RandomNumberGenerator& rng) -> std::vector<py::array_t<double>> {
            std::vector<beluga_estimation::std_future::span<const double>> cond_spans;
            cond_spans.reserve(cond.size());
            for (const auto& a : cond) {
              cond_spans.emplace_back(a.data(), a.size());
            }
            auto dep_ids = self.DependentVariables();
            std::vector<py::array_t<double>> result;
            return result;
          },
          py::arg("conditioning"), py::arg("count"), py::arg("rng"))
      .def(
          "Address", [](const beluga_estimation::Constraint& self) { return reinterpret_cast<std::uintptr_t>(&self); });

  py::class_<
      beluga_estimation::LocallyNormalConstraint, PyLocallyNormalConstraint, beluga_estimation::Constraint,
      std::shared_ptr<beluga_estimation::LocallyNormalConstraint>>(m, "LocallyNormalConstraint")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"))
      .def(
          py::init<
              beluga_estimation::Identifier, std::vector<beluga_estimation::Identifier>,
              std::vector<beluga_estimation::Identifier>>(),
          py::arg("id"), py::arg("dep") = std::vector<beluga_estimation::Identifier>{},
          py::arg("cond") = std::vector<beluga_estimation::Identifier>{})
      .def("ResidualSize", &beluga_estimation::LocallyNormalConstraint::ResidualSize)
      .def(
          "CalcMean",
          [](const beluga_estimation::LocallyNormalConstraint& self,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& cond,
             std::optional<std::size_t> mean_size) {
            std::vector<beluga_estimation::std_future::span<const double>> cond_spans;
            cond_spans.reserve(cond.size());
            for (const auto& a : cond) {
              cond_spans.emplace_back(a.data(), a.size());
            }
            std::size_t size = mean_size.value_or(self.ResidualSize());
            py::array_t<double> mean(size);
            self.CalcMean(
                beluga_estimation::to_view(cond_spans),
                beluga_estimation::std_future::span<double>(mean.mutable_data(), mean.size()));
            return mean;
          },
          py::arg("conditioning"), py::arg("mean_size") = std::nullopt)
      .def(
          "CalcCovariance",
          [](const beluga_estimation::LocallyNormalConstraint& self,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& cond) {
            std::vector<beluga_estimation::std_future::span<const double>> cond_spans;
            cond_spans.reserve(cond.size());
            for (const auto& a : cond) {
              cond_spans.emplace_back(a.data(), a.size());
            }
            std::size_t size = self.ResidualSize();
            py::array_t<double> cov({size, size});
            auto cov_span = beluga_estimation::std_future::mdspan<double, 2>(cov.mutable_data(), size, size);
            self.CalcCovariance(beluga_estimation::to_view(cond_spans), cov_span);
            return cov;
          },
          py::arg("conditioning"))
      .def(
          "CalcResidual",
          [](const beluga_estimation::LocallyNormalConstraint& self,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& dep,
             const std::vector<py::array_t<double, py::array::c_style | py::array::forcecast>>& cond) {
            std::vector<beluga_estimation::std_future::span<const double>> dep_spans;
            dep_spans.reserve(dep.size());
            for (const auto& a : dep) {
              dep_spans.emplace_back(a.data(), a.size());
            }
            std::vector<beluga_estimation::std_future::span<const double>> cond_spans;
            cond_spans.reserve(cond.size());
            for (const auto& a : cond) {
              cond_spans.emplace_back(a.data(), a.size());
            }
            std::size_t size = self.ResidualSize();
            py::array_t<double> res(size);
            self.CalcResidual(
                beluga_estimation::to_view(dep_spans), beluga_estimation::to_view(cond_spans),
                beluga_estimation::std_future::span<double>(res.mutable_data(), res.size()));
            return res;
          },
          py::arg("dependent"), py::arg("conditioning"));
}

/// @brief Registers dynamic Bayesian network and related bindings.
void bind_network(py::module_& m) {
  // --------------------------------------------------------------------------
  // DynamicBayesianNetwork
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::DynamicBayesianNetwork, std::shared_ptr<beluga_estimation::DynamicBayesianNetwork>>(
      m, "DynamicBayesianNetwork")
      .def(py::init<>())
      .def(
          "Add",
          [](beluga_estimation::DynamicBayesianNetwork& self, std::shared_ptr<beluga_estimation::Variable> var) {
            return beluga_python::CheckResult(self.Add(std::move(var)));
          },
          py::arg("variable"))
      .def(
          "Add",
          [](beluga_estimation::DynamicBayesianNetwork& self,
             std::shared_ptr<beluga_estimation::Constraint> constraint) {
            return beluga_python::CheckResult(self.Add(std::move(constraint)));
          },
          py::arg("constraint"))
      .def(
          "GetVariable",
          [](const beluga_estimation::DynamicBayesianNetwork& self, const beluga_estimation::Identifier& id) {
            auto v = self.GetVariable(id);
            return v ? std::const_pointer_cast<beluga_estimation::Variable>(v) : nullptr;
          },
          py::arg("id"))
      .def(
          "GetLatestVariable",
          [](const beluga_estimation::DynamicBayesianNetwork& self, const std::string& name) {
            auto v = self.GetLatestVariable(name);
            return v ? std::const_pointer_cast<beluga_estimation::Variable>(v) : nullptr;
          },
          py::arg("name"))
      .def(
          "GetLatestVariable",
          [](const beluga_estimation::DynamicBayesianNetwork& self, beluga_estimation::TimePoint time) {
            auto v = self.GetLatestVariable(time);
            return v ? std::const_pointer_cast<beluga_estimation::Variable>(v) : nullptr;
          },
          py::arg("time"))
      .def(
          "GetVariables",
          [](const beluga_estimation::DynamicBayesianNetwork& self) {
            std::vector<std::shared_ptr<beluga_estimation::Variable>> res;
            for (const auto& v : self.GetVariables()) {
              res.push_back(std::const_pointer_cast<beluga_estimation::Variable>(v));
            }
            return res;
          })
      .def(
          "GetConstraint",
          [](const beluga_estimation::DynamicBayesianNetwork& self, const beluga_estimation::Identifier& id) {
            auto c = self.GetConstraint(id);
            return c ? std::const_pointer_cast<beluga_estimation::Constraint>(c) : nullptr;
          },
          py::arg("id"))
      .def(
          "GetConstraints",
          [](const beluga_estimation::DynamicBayesianNetwork& self) {
            std::vector<std::shared_ptr<beluga_estimation::Constraint>> res;
            for (const auto& c : self.GetConstraints()) {
              res.push_back(std::const_pointer_cast<beluga_estimation::Constraint>(c));
            }
            return res;
          })
      .def(
          "RemoveVariable",
          [](beluga_estimation::DynamicBayesianNetwork& self, const beluga_estimation::Identifier& id) {
            auto v = self.GetVariable(id);
            return v ? beluga_python::CheckResult(self.Remove(v)) : false;
          },
          py::arg("id"))
      .def(
          "RemoveConstraint",
          [](beluga_estimation::DynamicBayesianNetwork& self, const beluga_estimation::Identifier& id) {
            auto c = self.GetConstraint(id);
            return c ? beluga_python::CheckResult(self.Remove(c)) : false;
          },
          py::arg("id"))
      .def("Clear", &beluga_estimation::DynamicBayesianNetwork::Clear)
      .def(
          "Accept",
          [](const beluga_estimation::DynamicBayesianNetwork& self,
             beluga_estimation::DynamicBayesianNetworkVisitor& visitor) { return self.Accept(visitor); },
          py::arg("visitor"));

  // --------------------------------------------------------------------------
  // DynamicBayesianNetworkVisitor
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::DynamicBayesianNetworkVisitor, PyDynamicBayesianNetworkVisitor,
      std::shared_ptr<beluga_estimation::DynamicBayesianNetworkVisitor>>(m, "DynamicBayesianNetworkVisitor")
      .def(py::init<>())
      .def(
          "VisitVariable",
          [](beluga_estimation::DynamicBayesianNetworkVisitor& self, const beluga_estimation::Variable& v) {
            self.Visit(v);
          },
          py::arg("variable"))
      .def(
          "VisitConstraint",
          [](beluga_estimation::DynamicBayesianNetworkVisitor& self, const beluga_estimation::Constraint& c) {
            self.Visit(c);
          },
          py::arg("constraint"))
      .def(
          "VisitValue",
          [](beluga_estimation::DynamicBayesianNetworkVisitor& self, const beluga_estimation::AbstractValue& val) {
            self.Visit(val);
          },
          py::arg("value"));

  // --------------------------------------------------------------------------
  // GraphvizDumper
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::GraphvizDumper>(m, "GraphvizDumper")
      .def(py::init<>())
      .def(
          "Dump",
          [](const beluga_estimation::GraphvizDumper& self, const beluga_estimation::DynamicBayesianNetwork& dbn) {
            return self.Dump(dbn);
          },
          py::arg("dbn"));
}

}  // namespace

/// @brief Registers all core bindings in dependency order.
void init_core_bindings(py::module_& m) {
  bind_lazy_object_view(m);
  bind_ephemeral_proxy(m);
  bind_identifiers_and_values(m);
  bind_manifolds_and_distributions(m);
  bind_variables_and_estimates(m);
  bind_estimate_store(m);
  bind_constraints(m);
  bind_network(m);
}

}  // namespace beluga_python
