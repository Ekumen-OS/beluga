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

/**
 * @file
 * @brief Lifetime guards for C++ and Python objects crossing the binding boundary.
 */

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>

#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace beluga_python {

/// @brief Ephemeral data guard that wraps a shared pointer and invalidates it upon consumption or reset.
/// @details Prevents accidental reuse or stale access across C++/Python boundaries by tracking a validity flag
/// and releasing ownership of the underlying resource when consumed or explicitly reset.
/// @tparam T Type of the underlying resource managed by the wrapper.
template <typename T>
class ResetOnUseWrapper {
 public:
  /// @brief Constructs a wrapper guarding the provided shared pointer.
  /// @param data Shared pointer to the resource to guard.
  explicit ResetOnUseWrapper(std::shared_ptr<T> data) : data_(std::move(data)), valid_(data_ != nullptr) {}

  /// @brief Accesses the guarded resource by mutable reference.
  /// @return Mutable reference to the guarded resource.
  /// @throws std::runtime_error If the wrapper has been reset or consumed.
  T& Get() {
    CheckValid();
    return *data_;
  }

  /// @brief Accesses the guarded resource by constant reference.
  /// @return Constant reference to the guarded resource.
  /// @throws std::runtime_error If the wrapper has been reset or consumed.
  const T& Get() const {
    CheckValid();
    return *data_;
  }

  /// @brief Consumes the guarded resource, invalidating the wrapper.
  /// @return The shared pointer to the resource.
  /// @throws std::runtime_error If the wrapper has already been reset or consumed.
  std::shared_ptr<T> Consume() {
    CheckValid();
    auto res = std::move(data_);
    valid_ = false;
    return res;
  }

  /// @brief Resets and invalidates the wrapper, releasing ownership of the guarded data.
  void Reset() noexcept {
    data_.reset();
    valid_ = false;
  }

  /// @brief Checks whether the guarded data is currently valid and unconsumed.
  /// @return True if data is non-null and valid, false otherwise.
  [[nodiscard]] bool IsValid() const noexcept { return valid_ && (data_ != nullptr); }

  /// @brief Returns the memory address of the guarded C++ object as an integer.
  /// @return Pointer address as std::uintptr_t.
  /// @throws std::runtime_error If the wrapper has been reset or consumed.
  [[nodiscard]] std::uintptr_t Address() const {
    CheckValid();
    return reinterpret_cast<std::uintptr_t>(data_.get());
  }

  /// @brief Asserts that the wrapper holds valid data.
  /// @throws std::runtime_error If data has been consumed or reset.
  void CheckValid() const {
    if (!valid_ || !data_) {
      throw std::runtime_error("Attempted to reuse invalid/reset data object. Data was already consumed.");
    }
  }

 private:
  std::shared_ptr<T> data_;
  bool valid_{false};
};

/// @brief Python-facing type-erased reset wrapper for Python objects passed into C++ algorithms.
/// @details Encapsulates a pybind11 Python object handle and invalidates it upon consumption or reset to prevent
/// stale reuse across execution boundaries.
class PyResetOnUseWrapper {
 public:
  /// @brief Constructs a wrapper guarding the provided Python object.
  /// @param obj Python object to guard.
  explicit PyResetOnUseWrapper(py::object obj) : obj_(std::move(obj)), valid_(!obj_.is_none()) {}

  /// @brief Retrieves the guarded Python object.
  /// @return The guarded Python object.
  /// @throws std::runtime_error If the wrapper has been reset or consumed.
  py::object Data() {
    CheckValid();
    return obj_;
  }

  /// @brief Consumes and extracts the guarded Python object, invalidating the wrapper.
  /// @return The consumed Python object.
  /// @throws std::runtime_error If the wrapper has already been reset or consumed.
  py::object Consume() {
    CheckValid();
    auto res = std::move(obj_);
    valid_ = false;
    return res;
  }

  /// @brief Resets and invalidates the wrapper, setting the stored object to None.
  void Reset() noexcept {
    obj_ = py::none();
    valid_ = false;
  }

  /// @brief Checks whether the guarded Python object is valid and non-None.
  /// @return True if valid, false otherwise.
  [[nodiscard]] bool IsValid() const noexcept { return valid_ && !obj_.is_none(); }

  /// @brief Returns the memory address of the guarded Python object as an integer.
  /// @return Memory address as std::uintptr_t.
  /// @throws std::runtime_error If the wrapper has been reset or consumed.
  [[nodiscard]] std::uintptr_t Address() const {
    CheckValid();
    if (py::hasattr(obj_, "address")) {
      py::object addr = obj_.attr("address");
      if (py::isinstance<py::function>(addr)) {
        return addr().cast<std::uintptr_t>();
      }
      return addr.cast<std::uintptr_t>();
    }
    return reinterpret_cast<std::uintptr_t>(obj_.ptr());
  }

  /// @brief Asserts that the wrapper holds a valid Python object.
  /// @throws std::runtime_error If object has been consumed or reset.
  void CheckValid() const {
    if (!valid_ || obj_.is_none()) {
      throw std::runtime_error("Attempted to reuse invalid/reset data object. Data was already consumed.");
    }
  }

 private:
  py::object obj_;
  bool valid_{false};
};

}  // namespace beluga_python
