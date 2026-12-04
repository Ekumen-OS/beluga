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

#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace beluga_python {

void init_common_bindings(py::module_& m);
void init_core_bindings(py::module_& m);
void init_variables_bindings(py::module_& m);
void init_manifolds_bindings(py::module_& m);

}  // namespace beluga_python

PYBIND11_MODULE(beluga_python, m) {
  m.doc() = "Python bindings for the Beluga localization and mapping framework.";

  auto m_common = m.def_submodule("common", "Common foundational types and error handling.");
  auto m_core = m.def_submodule("core", "Core probabilistic types and Dynamic Bayesian Network representations.");
  auto m_variables = m.def_submodule("variables", "State variables defined over manifolds.");
  auto m_manifolds = m.def_submodule("manifolds", "Manifold representations and operations.");

  beluga_python::init_common_bindings(m_common);
  beluga_python::init_core_bindings(m_core);
  beluga_python::init_variables_bindings(m_variables);
  beluga_python::init_manifolds_bindings(m_manifolds);
}
