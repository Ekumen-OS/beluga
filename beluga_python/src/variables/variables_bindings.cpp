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

#include <memory>
#include <utility>

#include <pybind11/pybind11.h>

#include <beluga_estimation/core/distribution.hpp>
#include <beluga_estimation/core/euclidean_distribution.hpp>
#include <beluga_estimation/core/identifier.hpp>
#include <beluga_estimation/core/on_manifold_estimate.hpp>
#include <beluga_estimation/core/variable.hpp>
#include <beluga_estimation/manifolds/se2_manifold.hpp>
#include <beluga_estimation/variables/euclidean_variable.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

namespace py = pybind11;

namespace beluga_python {

class Euclidean2VariableCompat final : public beluga_estimation::EuclideanVariable {
 public:
  explicit Euclidean2VariableCompat(beluga_estimation::Identifier id)
      : beluga_estimation::EuclideanVariable(std::move(id), beluga_estimation::NDim<2>{}) {}
};

class Euclidean3VariableCompat final : public beluga_estimation::EuclideanVariable {
 public:
  explicit Euclidean3VariableCompat(beluga_estimation::Identifier id)
      : beluga_estimation::EuclideanVariable(std::move(id), beluga_estimation::NDim<3>{}) {}
};

/// @brief Registers concrete state-variable implementations and constructors.
void init_variables_bindings(py::module_& m) {
  using EuclideanVariable = beluga_estimation::EuclideanVariable;

  auto euclidean_variable =
      py::class_<EuclideanVariable, beluga_estimation::Variable, std::shared_ptr<EuclideanVariable>>(
          m, "EuclideanVariable")
          .def(py::init<beluga_estimation::Identifier, std::size_t>(), py::arg("id"), py::arg("ndim"))
          .def(
              "GetDistribution",
              [](const EuclideanVariable& self, const beluga_estimation::OnManifoldEstimate& est) {
                auto d = self.GetDistribution(est);
                return d ? std::const_pointer_cast<beluga_estimation::EuclideanDistribution>(d) : nullptr;
              },
              py::arg("estimate"));

  py::class_<Euclidean2VariableCompat, EuclideanVariable, std::shared_ptr<Euclidean2VariableCompat>>(
      m, "Euclidean2Variable")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"));

  py::class_<Euclidean3VariableCompat, EuclideanVariable, std::shared_ptr<Euclidean3VariableCompat>>(
      m, "Euclidean3Variable")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"));

  // --------------------------------------------------------------------------
  // SE2Variable
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::SE2Variable, beluga_estimation::Variable, std::shared_ptr<beluga_estimation::SE2Variable>>(
      m, "SE2Variable")
      .def(py::init<beluga_estimation::Identifier>(), py::arg("id"))
      .def(
          "Manifold",
          [](const beluga_estimation::SE2Variable& self) {
            return std::const_pointer_cast<beluga_estimation::SE2Manifold>(
                std::static_pointer_cast<const beluga_estimation::SE2Manifold>(self.Manifold()));
          })
      .def(
          "GetDistribution",
          [](const beluga_estimation::SE2Variable& self, const beluga_estimation::OnManifoldEstimate& est) {
            auto d = self.GetDistribution(est);
            return d ? std::const_pointer_cast<beluga_estimation::Distribution>(
                           std::static_pointer_cast<const beluga_estimation::Distribution>(d))
                     : nullptr;
          },
          py::arg("estimate"));
}

}  // namespace beluga_python
