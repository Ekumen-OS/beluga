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

#include <beluga_estimation/common/error.hpp>
#include <beluga_estimation/common/result.hpp>

namespace beluga_python {

[[noreturn]] void RaiseBelugaError(const beluga_estimation::Error& error);

inline bool CheckResult(beluga_estimation::Result result) {
  if (!result) {
    RaiseBelugaError(result.error());
  }
  return true;
}

}  // namespace beluga_python
