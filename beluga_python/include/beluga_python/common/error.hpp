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

#ifndef BELUGA_PYTHON_COMMON_ERROR_HPP
#define BELUGA_PYTHON_COMMON_ERROR_HPP

/**
 * @file
 * @brief Error conversion helpers for the Python bindings.
 *
 * C++ error results are handled at explicit binding boundaries and converted
 * into the typed Python exception hierarchy registered by common_bindings.cpp.
 * Python exceptions raised by callbacks propagate through non-noexcept C++
 * paths; C++ virtual functions that invoke Python must not be declared noexcept.
 */

#include <beluga_estimation/common/error.hpp>
#include <beluga_estimation/common/result.hpp>

namespace beluga_python {

/// @brief Raises the Python exception corresponding to a Beluga C++ error.
/// @param error Error returned by the Beluga implementation.
/// @throws pybind11::error_already_set Always, after setting the translated Python exception.
[[noreturn]] void RaiseBelugaError(const beluga_estimation::Error& error);

/// @brief Converts a successful result to a truth value and raises failures.
/// @param result Result returned by the Beluga implementation.
/// @return true when the result contains no error.
/// @throws pybind11::error_already_set If the result contains an error.
inline bool CheckResult(beluga_estimation::Result result) {
  if (!result) {
    RaiseBelugaError(result.error());
  }
  return true;
}

}  // namespace beluga_python

#endif  // BELUGA_PYTHON_COMMON_ERROR_HPP
