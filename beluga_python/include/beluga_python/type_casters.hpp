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

#ifndef BELUGA_PYTHON_TYPE_CASTERS_HPP
#define BELUGA_PYTHON_TYPE_CASTERS_HPP

/**
 * @file
 * @brief Pybind11 return adapters for Beluga span and view types.
 *
 * Arithmetic spans and mdspans are exposed as non-owning NumPy arrays. The
 * returned arrays do not extend the lifetime of the C++ storage. Object views
 * are exposed lazily while a C++ callback lifetime is active and fall back to
 * Python lists outside that scope.
 */

#include <cstddef>
#include <type_traits>
#include <vector>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <beluga_estimation/common/std_future.hpp>
#include <beluga_estimation/common/views.hpp>
#include <beluga_python/common/lazy_view.hpp>

namespace pybind11::detail {

/**
 * @brief Exposes spans as NumPy arrays or Python lists.
 *
 * Arithmetic spans are returned as non-owning NumPy arrays. Non-arithmetic
 * spans are materialized as Python lists because there is no generic Python
 * view adapter for their element lifetime in this binding.
 */
template <typename T, auto N>
struct type_caster<ranges::span<T, N>> {
  using type = ranges::span<T, N>;
  using value_type = std::remove_const_t<T>;

  PYBIND11_TYPE_CASTER(type, const_name("span"));

  /// @brief Rejects Python-to-C++ conversion; this caster is return-only.
  bool load(handle, bool) { return false; }

  /// @brief Creates a non-owning NumPy array or a materialized Python list.
  static handle cast(const type& source, return_value_policy, handle) {
    if constexpr (std::is_arithmetic_v<value_type>) {
      if (source.empty()) {
        pybind11::array_t<value_type> result(0);
        if constexpr (std::is_const_v<T>) {
          result.attr("setflags")(false);
        }
        return result.release();
      }
      pybind11::capsule base(source.data(), [](void*) {});
      pybind11::array_t<value_type> result(static_cast<pybind11::ssize_t>(source.size()), source.data(), base);
      if constexpr (std::is_const_v<T>) {
        result.attr("setflags")(false);
      }
      return result.release();
    } else {
      pybind11::list result;
      for (const auto& item : source) {
        result.append(pybind11::cast(item));
      }
      return result.release();
    }
  }
};

/**
 * @brief Exposes mdspans as non-owning NumPy arrays.
 *
 * NumPy shape and byte strides are copied from the mdspan mapping. The array
 * keeps only a no-op capsule and therefore does not own or extend the source
 * storage lifetime.
 */
template <typename T, std::size_t N>
struct type_caster<beluga_estimation::std_future::mdspan<T, N>> {
  using type = beluga_estimation::std_future::mdspan<T, N>;
  using value_type = std::remove_const_t<T>;

  PYBIND11_TYPE_CASTER(type, const_name("mdspan"));

  /// @brief Rejects Python-to-C++ conversion; this caster is return-only.
  bool load(handle, bool) { return false; }

  /// @brief Creates a NumPy view with the source extents and strides.
  static handle cast(const type& source, return_value_policy, handle) {
    static_assert(std::is_arithmetic_v<value_type>);
    std::vector<pybind11::ssize_t> shape;
    std::vector<pybind11::ssize_t> strides;
    bool empty = false;
    shape.reserve(N);
    strides.reserve(N);
    for (std::size_t i = 0; i < N; ++i) {
      shape.push_back(static_cast<pybind11::ssize_t>(source.extent(i)));
      strides.push_back(static_cast<pybind11::ssize_t>(source.mapping().stride(i) * sizeof(value_type)));
      empty = empty || source.extent(i) == 0;
    }
    if (empty) {
      pybind11::array_t<value_type> result(shape, strides);
      if constexpr (std::is_const_v<T>) {
        result.attr("setflags")(false);
      }
      return result.release();
    }
    pybind11::capsule base(source.data_handle(), [](void*) {});
    pybind11::array_t<value_type> result(shape, strides, source.data_handle(), base);
    if constexpr (std::is_const_v<T>) {
      result.attr("setflags")(false);
    }
    return result.release();
  }
};

/**
 * @brief Converts sized random-access views to lazy Python views.
 *
 * The lazy adapter resolves elements on demand and is invalidated when the
 * active C++ callback scope ends. Conversion outside such a scope keeps the
 * list fallback so that the source range cannot outlive an unknown owner.
 */
template <typename T>
struct type_caster<ranges::any_view<T, ranges::category::random_access | ranges::category::sized>> {
  using type = ranges::any_view<T, ranges::category::random_access | ranges::category::sized>;

  PYBIND11_TYPE_CASTER(type, const_name("view"));

  /// @brief Rejects Python-to-C++ conversion; this caster is return-only.
  bool load(handle, bool) { return false; }

  /// @brief Creates a lazy view during callbacks or materializes a safe fallback list.
  static handle cast(const type& source, return_value_policy, handle) {
    if (auto lifetime = beluga_python::ScopedViewLifetime::Current()) {
      auto view = source;
      const auto size = view.size();
      auto getter = [view = std::move(view)](std::size_t index) mutable -> pybind11::object {
        auto iterator = view.begin();
        std::advance(iterator, static_cast<std::ptrdiff_t>(index));
        return pybind11::cast(*iterator);
      };
      return pybind11::cast(beluga_python::LazyObjectView(size, std::move(getter), std::move(lifetime))).release();
    }

    pybind11::list result;
    auto view = source;
    for (const auto& item : view) {
      result.append(pybind11::cast(item));
    }
    return result.release();
  }
};

}  // namespace pybind11::detail

#endif  // BELUGA_PYTHON_TYPE_CASTERS_HPP
