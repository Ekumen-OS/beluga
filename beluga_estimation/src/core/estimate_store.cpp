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

#include <algorithm>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>

#include <immer/flex_vector.hpp>
#include <immer/map.hpp>
#include <range/v3/view/map.hpp>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/core/estimate.hpp>
#include <beluga_estimation/core/estimate_store.hpp>
#include <beluga_estimation/core/identifier.hpp>

namespace beluga_estimation {

// Orders Identifier by (name, timestamp) with transparent string_view lookup.
//
// Used by EstimateStore where semantic (name-based) operations need all
// entries with the same name to be contiguous. The name-first ordering
// clusters all timestamps for a given name together, enabling O(log n)
// find(name).
struct NameAwareIdentifierCompare {
  using is_transparent = void;

  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.name, a.timestamp) < std::tie(b.name, b.timestamp);
  }

  bool operator()(const Identifier& a, std::string_view b) const { return a.name < b; }

  bool operator()(std::string_view a, const Identifier& b) const { return a < b.name; }
};

namespace {

// Returns the first entry of `store` that is not before `key`.
//
// `store` is a list of (identifier, estimate) entries sorted by
// NameAwareIdentifierCompare. `key` is an Identifier, or a name to find the
// first entry with that name.
template <typename Store, typename Key>
auto LowerBound(const Store& store, const Key& key) {
  return std::lower_bound(store.begin(), store.end(), key, [](const auto& entry, const auto& value) {
    return NameAwareIdentifierCompare{}(entry.first, value);
  });
}

// Returns the first entry of `store` that is after `key`. See LowerBound.
template <typename Store, typename Key>
auto UpperBound(const Store& store, const Key& key) {
  return std::upper_bound(store.begin(), store.end(), key, [](const auto& value, const auto& entry) {
    return NameAwareIdentifierCompare{}(value, entry.first);
  });
}

}  // namespace

// -----------------------------------------------------------------------------
// PIMPL state
// -----------------------------------------------------------------------------

template <typename T>
class EstimateStore_<T>::Implementation {
 public:
  // Per-name statistics tracked by the store.
  struct EstimateStats {
    std::size_t count = 0;  ///< Number of entries with this estimate name.
  };

  // The underlying storage for estimates, keyed by their identifiers.
  //
  // The list is sorted by NameAwareIdentifierCompare, which allows for efficient
  // retrieval of the latest estimate for a given name by iterating in reverse
  // order. Estimates are clustered by name, then timestamps, which makes for
  // faster estimate based I/O at the expense of slower variable based lookups.
  // immer has no ordered map, so the list is a sorted flex_vector.
  immer::flex_vector<std::pair<Identifier, std::shared_ptr<const Estimate_<T>>>> store_;

  // Per-estimate kind stats, indexed by estimate name.
  immer::map<std::string, EstimateStats> stats_;
};

// -----------------------------------------------------------------------------
// Public interface
// -----------------------------------------------------------------------------

template <typename T>
EstimateStore_<T>::EstimateStore_() : impl_(std::make_unique<Implementation>()) {}

template <typename T>
EstimateStore_<T>::~EstimateStore_() = default;

template <typename T>
bool EstimateStore_<T>::Add(Identifier id, std::shared_ptr<const Estimate_<T>> estimate, MatchScope scope) {
  BELUGA_ESTIMATION_DEMAND(estimate != nullptr, "estimate must not be null");

  auto& store = impl_->store_;

  bool removed_others = false;

  if (scope == MatchScope::kSemantic) {
    // Leverage name-based identifier clustering in store
    const auto first = static_cast<std::size_t>(LowerBound(store, id.name) - store.begin());
    const auto last = static_cast<std::size_t>(UpperBound(store, id.name) - store.begin());
    if (last > first) {
      store = store.erase(first, last);
      removed_others = true;
    }
    // All entries with this name have been removed; reset the stats.
    impl_->stats_ = impl_->stats_.erase(id.name);
  }

  const auto it = LowerBound(store, id);
  const bool inserted_new = it == store.end() || it->first != id;
  const auto position = static_cast<std::size_t>(it - store.begin());
  if (inserted_new) {
    // Count before the insert moves `id`.
    impl_->stats_ = impl_->stats_.update(id.name, [](auto stat) {
      ++stat.count;
      return stat;
    });
    store = store.insert(position, std::make_pair(std::move(id), std::move(estimate)));
  } else {
    store = store.set(position, std::make_pair(std::move(id), std::move(estimate)));
  }

  return removed_others || !inserted_new;
}

template <typename T>
std::shared_ptr<const Estimate_<T>> EstimateStore_<T>::Get(const Identifier& id) const {
  const auto& store = impl_->store_;
  auto it = LowerBound(store, id);
  return (it != store.end() && it->first == id) ? it->second : nullptr;
}

template <typename T>
std::shared_ptr<const Estimate_<T>> EstimateStore_<T>::GetLatest(std::string_view name) const {
  const auto& store = impl_->store_;
  for (auto it = store.rbegin(); it != store.rend(); ++it) {
    if (it->first.name == name) {
      return it->second;
    }
  }
  return nullptr;
}

template <typename T>
std::shared_ptr<const Estimate_<T>> EstimateStore_<T>::GetLatestForVariable(const Identifier& variable_id) const {
  // With more than one semantically distinct estimate name, the result is always ambiguous.
  if (impl_->stats_.size() > 1) {
    return nullptr;
  }

  const auto& store = impl_->store_;
  for (auto it = store.rbegin(); it != store.rend(); ++it) {
    for (const auto& var : it->second->GetVariables()) {
      if (var->Id() == variable_id) {
        return it->second;
      }
    }
  }
  return nullptr;
}

template <typename T>
std::size_t EstimateStore_<T>::GetNumEstimateNames() const noexcept {
  return impl_->stats_.size();
}

template <typename T>
single_pass_view<std::string> EstimateStore_<T>::GetEstimateNames() const {
  return impl_->stats_ | ranges::views::keys;
}

template <typename T>
std::size_t EstimateStore_<T>::Remove(const Identifier& id, MatchScope scope) {
  auto& store = impl_->store_;

  if (scope == MatchScope::kExact) {
    auto it = LowerBound(store, id);
    if (it == store.end() || it->first != id) {
      return 0;
    }
    auto name = it->first.name;  // Copy before erase
    store = store.erase(static_cast<std::size_t>(it - store.begin()));
    auto stat = impl_->stats_.at(name);
    if (--stat.count == 0) {
      impl_->stats_ = impl_->stats_.erase(name);
    } else {
      impl_->stats_ = impl_->stats_.set(name, stat);
    }
    return 1;
  }

  // Semantic: remove all entries with the same name (any timestamp).
  const auto first = static_cast<std::size_t>(LowerBound(store, id.name) - store.begin());
  const auto last = static_cast<std::size_t>(UpperBound(store, id.name) - store.begin());

  const std::size_t removed_count = last - first;
  if (removed_count > 0) {
    store = store.erase(first, last);
    impl_->stats_ = impl_->stats_.erase(id.name);
  }

  return removed_count;
}

template <typename T>
void EstimateStore_<T>::Clear() noexcept {
  impl_->store_ = {};
  impl_->stats_ = {};
}

template <typename T>
std::size_t EstimateStore_<T>::Size() const noexcept {
  return impl_->store_.size();
}

// -----------------------------------------------------------------------------
// Explicit instantiations
// -----------------------------------------------------------------------------

template class EstimateStore_<double>;
template class EstimateStore_<float>;

}  // namespace beluga_estimation
