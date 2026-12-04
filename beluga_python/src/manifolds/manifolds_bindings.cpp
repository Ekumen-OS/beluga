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
#include <vector>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <beluga_estimation/core/manifold.hpp>
#include <beluga_estimation/manifolds/euclidean_manifold.hpp>
#include <beluga_estimation/manifolds/product_manifold.hpp>
#include <beluga_estimation/manifolds/se2_manifold.hpp>

namespace py = pybind11;

namespace beluga_python {

/// @brief Registers concrete manifold implementations and their constructors.
void init_manifolds_bindings(py::module_& m) {
  // --------------------------------------------------------------------------
  // EuclideanManifold (dynamic size)
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::EuclideanManifold, beluga_estimation::Manifold,
      std::shared_ptr<beluga_estimation::EuclideanManifold>>(m, "EuclideanManifold")
      .def(py::init<std::size_t>(), py::arg("ndim"));

  // --------------------------------------------------------------------------
  // Euclidean2Manifold (static 2D)
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::Euclidean2Manifold, beluga_estimation::Manifold,
      std::shared_ptr<beluga_estimation::Euclidean2Manifold>>(m, "Euclidean2Manifold")
      .def_static("Instance", []() {
        return std::const_pointer_cast<beluga_estimation::Euclidean2Manifold>(
            beluga_estimation::Euclidean2Manifold::Instance());
      });

  // --------------------------------------------------------------------------
  // Euclidean3Manifold (static 3D)
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::Euclidean3Manifold, beluga_estimation::Manifold,
      std::shared_ptr<beluga_estimation::Euclidean3Manifold>>(m, "Euclidean3Manifold")
      .def_static("Instance", []() {
        return std::const_pointer_cast<beluga_estimation::Euclidean3Manifold>(
            beluga_estimation::Euclidean3Manifold::Instance());
      });

  // --------------------------------------------------------------------------
  // SE2Manifold
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::SE2Manifold, beluga_estimation::Manifold, std::shared_ptr<beluga_estimation::SE2Manifold>>(
      m, "SE2Manifold")
      .def_static("Instance", []() {
        return std::const_pointer_cast<beluga_estimation::SE2Manifold>(beluga_estimation::SE2Manifold::Instance());
      });

  // --------------------------------------------------------------------------
  // ProductManifold
  // --------------------------------------------------------------------------
  py::class_<
      beluga_estimation::ProductManifold, beluga_estimation::Manifold,
      std::shared_ptr<beluga_estimation::ProductManifold>>(m, "ProductManifold")
      .def(py::init([](const std::vector<std::shared_ptr<beluga_estimation::Manifold>>& sub_manifolds) {
        beluga_estimation::ProductManifoldBuilder_<double> builder;
        for (const auto& sm : sub_manifolds) {
          builder.Add(sm);
        }
        return builder.Build();
      }))
      .def("NumSubManifolds", &beluga_estimation::ProductManifold::NumSubManifolds);
}

}  // namespace beluga_python
