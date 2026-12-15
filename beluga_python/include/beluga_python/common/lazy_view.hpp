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

#ifndef BELUGA_PYTHON_COMMON_LAZY_VIEW_HPP
#define BELUGA_PYTHON_COMMON_LAZY_VIEW_HPP

/**
 * @file
 * @brief Lifetime-aware lazy Python views over C++ object ranges.
 */

#include <atomic>
#include <cstddef>
#include <functional>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <utility>

#include <pybind11/pybind11.h>

namespace beluga_python {

namespace py = pybind11;

/// @brief Shared validity state for a temporary C++-to-Python view.
class ViewLifetime {
 public:
  /// @brief Invalidates all Python views sharing this state.
  void Invalidate() noexcept { valid_.store(false, std::memory_order_release); }

  /// @brief Reports whether the source range can still be accessed.
  [[nodiscard]] bool IsValid() const noexcept { return valid_.load(std::memory_order_acquire); }

 private:
  std::atomic<bool> valid_{true};
};

using ViewLifetimeToken = std::shared_ptr<ViewLifetime>;

/// @brief Active lifetime scope used while dispatching a C++ view to Python.
class ScopedViewLifetime {
 public:
  ScopedViewLifetime() : previous_(current_), token_(std::make_shared<ViewLifetime>()) { current_ = token_; }

  ScopedViewLifetime(const ScopedViewLifetime&) = delete;
  ScopedViewLifetime& operator=(const ScopedViewLifetime&) = delete;

  ~ScopedViewLifetime() {
    token_->Invalidate();
    current_ = std::move(previous_);
  }

  /// @brief Returns the currently active view lifetime, if any.
  [[nodiscard]] static ViewLifetimeToken Current() { return current_; }

 private:
  inline static thread_local ViewLifetimeToken current_;
  ViewLifetimeToken previous_;
  ViewLifetimeToken token_;
};

/// @brief Read-only, indexable and iterable Python view over object-valued C++ ranges.
class LazyObjectView {
 public:
  using Getter = std::function<py::object(std::size_t)>;

  LazyObjectView(std::size_t size, Getter getter, ViewLifetimeToken lifetime)
      : state_(std::make_shared<State>(size, std::move(getter), std::move(lifetime))) {}

  /// @brief Returns the number of elements without materializing them.
  [[nodiscard]] py::ssize_t Size() const {
    CheckValid();
    if (state_->size > static_cast<std::size_t>(PY_SSIZE_T_MAX)) {
      throw std::overflow_error("View is too large for a Python sequence");
    }
    return static_cast<py::ssize_t>(state_->size);
  }

  /// @brief Returns one element on demand.
  py::object GetItem(py::ssize_t index) const {
    CheckValid();
    const auto size = Size();
    if (index < 0) {
      index += size;
    }
    if (index < 0 || index >= size) {
      throw py::index_error("view index out of range");
    }
    return state_->getter(static_cast<std::size_t>(index));
  }

  /// @brief Returns an iterator that resolves elements on demand.
  py::iterator Iter() const {
    CheckValid();
    return py::make_iterator(Iterator{state_, 0}, Iterator{state_, state_->size});
  }

 private:
  struct State {
    State(std::size_t size, Getter getter, ViewLifetimeToken lifetime)
        : size(size), getter(std::move(getter)), lifetime(std::move(lifetime)) {}

    std::size_t size;
    Getter getter;
    ViewLifetimeToken lifetime;
  };

  struct Iterator {
    using iterator_category = std::forward_iterator_tag;
    using value_type = py::object;
    using difference_type = std::ptrdiff_t;
    using pointer = void;
    using reference = py::object;

    std::shared_ptr<State> state;
    std::size_t index;

    py::object operator*() const {
      CheckValid();
      return state->getter(index);
    }

    Iterator& operator++() {
      ++index;
      return *this;
    }

    friend bool operator==(const Iterator& lhs, const Iterator& rhs) {
      return lhs.state == rhs.state && lhs.index == rhs.index;
    }

    friend bool operator!=(const Iterator& lhs, const Iterator& rhs) { return !(lhs == rhs); }

   private:
    void CheckValid() const {
      if (!state->lifetime || !state->lifetime->IsValid()) {
        throw std::runtime_error("Attempted to reuse invalid view data after its callback completed");
      }
    }
  };

  void CheckValid() const {
    if (!state_->lifetime || !state_->lifetime->IsValid()) {
      throw std::runtime_error("Attempted to reuse invalid view data after its callback completed");
    }
  }

  std::shared_ptr<State> state_;
};

}  // namespace beluga_python

#endif  // BELUGA_PYTHON_COMMON_LAZY_VIEW_HPP
