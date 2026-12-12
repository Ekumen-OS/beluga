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
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <fmt/format.h>

#include <immer/flex_vector.hpp>
#include <immer/map.hpp>
#include <range/v3/algorithm/equal.hpp>
#include <range/v3/view/empty.hpp>
#include <range/v3/view/filter.hpp>
#include <range/v3/view/for_each.hpp>
#include <range/v3/view/iota.hpp>
#include <range/v3/view/map.hpp>
#include <range/v3/view/transform.hpp>

#include <beluga_estimation/common/assert.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_estimation/core/network.hpp>
#include <beluga_estimation/core/network_visitor.hpp>

namespace beluga_estimation {

namespace {

// Orders Identifier by (timestamp, name) with transparent TimePoint lookup.
//
// Used by DBN indices and the topological-sort ready queue where chronological
// traversal is the primary access pattern. Entries are clustered by timestamp
// first, so all elements at the same time point are contiguous, and
// lower_bound/upper_bound with a TimePoint argument finds the correct
// chronological position regardless of name.
struct TimeAwareIdentifierCompare {
  using is_transparent = void;

  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.timestamp, a.name) < std::tie(b.timestamp, b.name);
  }

  bool operator()(const Identifier& a, const TimePoint& b) const { return a.timestamp < b; }

  bool operator()(const TimePoint& a, const Identifier& b) const { return a < b.timestamp; }
};

// Inserts `id` at its position in `ids`, which is sorted by
// TimeAwareIdentifierCompare. Does nothing if `id` is already there.
//
// immer has no ordered container, so the DBN indices are sorted flex_vectors.
// Most ids arrive in time order and go at the end; a late id is inserted at
// its position.
immer::flex_vector<Identifier> WithSortedId(immer::flex_vector<Identifier> ids, const Identifier& id) {
  const TimeAwareIdentifierCompare compare;
  if (ids.empty() || compare(ids.back(), id)) {
    return std::move(ids).push_back(id);
  }
  const auto it = std::lower_bound(ids.begin(), ids.end(), id, compare);
  if (it != ids.end() && *it == id) {
    return ids;
  }
  const auto position = static_cast<std::size_t>(it - ids.begin());
  return std::move(ids).insert(position, id);
}

// Removes `id` from `ids`, which is sorted by TimeAwareIdentifierCompare.
// Does nothing if `id` is not there.
immer::flex_vector<Identifier> WithoutSortedId(immer::flex_vector<Identifier> ids, const Identifier& id) {
  const auto it = std::lower_bound(ids.begin(), ids.end(), id, TimeAwareIdentifierCompare{});
  if (it == ids.end() || *it != id) {
    return ids;
  }
  const auto position = static_cast<std::size_t>(it - ids.begin());
  return std::move(ids).erase(position);
}

// @brief Computes the index range covered by a time interval.
//
// @tparam Index A time-aware index over identifiers, sorted by
//   TimeAwareIdentifierCompare, with random access iterators (e.g.,
//   `immer::flex_vector<Identifier>`).
// @param index The index to query.
// @param interval The time interval to map.
// @return The half-open iterator range `[first, last)` covered by @p interval.
template <typename Index>
auto make_index_range(const Index& index, const TimeInterval& interval) {
  const TimeAwareIdentifierCompare compare;
  const auto lower = [&](const TimePoint& time) { return std::lower_bound(index.begin(), index.end(), time, compare); };
  const auto upper = [&](const TimePoint& time) { return std::upper_bound(index.begin(), index.end(), time, compare); };
  auto first = interval.lower_bound.has_value() ? (interval.lower_bound->closed ? lower(interval.lower_bound->value)
                                                                                : upper(interval.lower_bound->value))
                                                : index.begin();
  auto last = interval.upper_bound.has_value() ? (interval.upper_bound->closed ? upper(interval.upper_bound->value)
                                                                               : lower(interval.upper_bound->value))
                                               : index.end();
  // An empty interval, e.g. (t, t), puts `last` before `first`.
  return std::make_pair(first, std::max(first, last));
}

// Returns the ids of `ids` in the iterator range `[first, last)`. The result
// shares structure with `ids`, so it is cheap to make.
immer::flex_vector<Identifier> Slice(
    const immer::flex_vector<Identifier>& ids,
    immer::flex_vector<Identifier>::const_iterator first,
    immer::flex_vector<Identifier>::const_iterator last) {
  const auto first_position = static_cast<std::size_t>(first - ids.begin());
  const auto count = static_cast<std::size_t>(last - first);
  return ids.drop(first_position).take(count);
}

// @brief Resolves the identifiers of an index into the elements they refer to.
//
// The view keeps its own copies of @p ids and @p elements. Both copies are O(1),
// and later writes to the network do not invalidate the view.
template <typename Elements>
auto ResolveIndex(immer::flex_vector<Identifier> ids, Elements elements) {
  const auto size = ids.size();
  return ranges::views::iota(std::size_t{0}, size) |
         ranges::views::transform(
             [ids = std::move(ids), elements = std::move(elements)](std::size_t i) { return elements.at(ids[i]); });
}

// Removes every occurrence of `id`, keeping the order of the remaining ids.
immer::flex_vector<Identifier> WithoutId(immer::flex_vector<Identifier> ids, const Identifier& id) {
  for (std::size_t index = 0; index < ids.size();) {
    if (ids[index] == id) {
      ids = std::move(ids).erase(index);
    } else {
      ++index;
    }
  }
  return ids;
}

}  // namespace

template <typename T>
class DynamicBayesianNetwork_<T>::Implementation {
 public:
  immer::map<Identifier, immer::flex_vector<Identifier>> incoming_adjacency_list_;
  immer::map<Identifier, immer::flex_vector<Identifier>> outgoing_adjacency_list_;

  immer::map<Identifier, std::shared_ptr<const Variable_<T>>> variables_;
  immer::map<Identifier, std::shared_ptr<const Constraint_<T>>> constraints_;
  immer::map<Identifier, std::shared_ptr<const AbstractValue>> values_;

  immer::map<std::string, immer::flex_vector<Identifier>> variable_indices_;
  immer::map<std::string, immer::flex_vector<Identifier>> constraint_indices_;
  immer::map<std::string, immer::flex_vector<Identifier>> value_indices_;
};

template <typename T>
DynamicBayesianNetwork_<T>::DynamicBayesianNetwork_() {
  impl_ = std::make_unique<Implementation>();
}

template <typename T>
DynamicBayesianNetwork_<T>::~DynamicBayesianNetwork_() = default;

// Variable implementations
template <typename T>
std::shared_ptr<const Variable_<T>> DynamicBayesianNetwork_<T>::GetVariable(const Identifier& id) const {
  auto it = impl_->variables_.find(id);
  return it != nullptr ? *it : nullptr;
}

template <typename T>
std::shared_ptr<const Variable_<T>> DynamicBayesianNetwork_<T>::GetLatestVariable(std::string_view name) const {
  const auto* index = impl_->variable_indices_.find(std::string{name});
  if (index == nullptr || index->empty()) {
    return nullptr;
  }
  auto var_it = impl_->variables_.find(index->back());
  return var_it != nullptr ? *var_it : nullptr;
}

template <typename T>
std::shared_ptr<const Variable_<T>> DynamicBayesianNetwork_<T>::GetLatestVariable(TimePoint time) const {
  return GetLatestVariable(DynamicBayesianNetwork_<T>::kDefaultName, time);
}

template <typename T>
std::shared_ptr<const Variable_<T>> DynamicBayesianNetwork_<T>::GetLatestVariable(std::string_view name, TimePoint time)
    const {
  const auto* index = impl_->variable_indices_.find(std::string{name});
  if (index == nullptr) {
    return nullptr;
  }
  auto it = std::upper_bound(index->begin(), index->end(), time, TimeAwareIdentifierCompare{});
  if (it == index->begin()) {
    return nullptr;
  }
  auto var_it = impl_->variables_.find(*std::prev(it));
  return var_it != nullptr ? *var_it : nullptr;
}

template <typename T>
std::shared_ptr<const Variable_<T>> DynamicBayesianNetwork_<T>::GetEarliestVariable(std::string_view name) const {
  const auto* index = impl_->variable_indices_.find(std::string{name});
  if (index == nullptr || index->empty()) {
    return nullptr;
  }
  auto var_it = impl_->variables_.find(index->front());
  return var_it != nullptr ? *var_it : nullptr;
}

template <typename T>
single_pass_view<std::shared_ptr<const Variable_<T>>> DynamicBayesianNetwork_<T>::GetVariables() const {
  return impl_->variables_ | ranges::views::values;
}

template <typename T>
single_pass_view<std::shared_ptr<const Variable_<T>>> DynamicBayesianNetwork_<T>::GetVariables(
    std::string_view name) const {
  const auto* index = impl_->variable_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  return ResolveIndex(*index, impl_->variables_);
}

template <typename T>
single_pass_view<std::shared_ptr<const Variable_<T>>> DynamicBayesianNetwork_<T>::GetVariables(
    const TimeInterval& interval) const {
  return GetVariables(DynamicBayesianNetwork_<T>::kDefaultName, interval);
}

template <typename T>
single_pass_view<std::shared_ptr<const Variable_<T>>> DynamicBayesianNetwork_<T>::GetVariables(
    std::string_view name,
    const TimeInterval& interval) const {
  const auto* index = impl_->variable_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  const auto [first, last] = make_index_range(*index, interval);
  return ResolveIndex(Slice(*index, first, last), impl_->variables_);
}

// Constraint implementations
template <typename T>
std::shared_ptr<const Constraint_<T>> DynamicBayesianNetwork_<T>::GetConstraint(const Identifier& id) const {
  auto it = impl_->constraints_.find(id);
  return it != nullptr ? *it : nullptr;
}

template <typename T>
std::shared_ptr<const Constraint_<T>> DynamicBayesianNetwork_<T>::GetLatestConstraint(std::string_view name) const {
  const auto* index = impl_->constraint_indices_.find(std::string{name});
  if (index == nullptr || index->empty()) {
    return nullptr;
  }
  auto constraint_it = impl_->constraints_.find(index->back());
  return constraint_it != nullptr ? *constraint_it : nullptr;
}

template <typename T>
std::shared_ptr<const Constraint_<T>> DynamicBayesianNetwork_<T>::GetLatestConstraint(TimePoint time) const {
  return GetLatestConstraint(DynamicBayesianNetwork_<T>::kDefaultName, time);
}

template <typename T>
std::shared_ptr<const Constraint_<T>> DynamicBayesianNetwork_<T>::GetLatestConstraint(
    std::string_view name,
    TimePoint time) const {
  const auto* index = impl_->constraint_indices_.find(std::string{name});
  if (index == nullptr) {
    return nullptr;
  }
  auto it = std::upper_bound(index->begin(), index->end(), time, TimeAwareIdentifierCompare{});
  if (it == index->begin()) {
    return nullptr;
  }
  auto constraint_it = impl_->constraints_.find(*std::prev(it));
  return constraint_it != nullptr ? *constraint_it : nullptr;
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConstraints() const {
  return impl_->constraints_ | ranges::views::values;
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConstraints(
    std::string_view name) const {
  const auto* index = impl_->constraint_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  return ResolveIndex(*index, impl_->constraints_);
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConstraints(
    const TimeInterval& interval) const {
  return GetConstraints(DynamicBayesianNetwork_<T>::kDefaultName, interval);
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConstraints(
    std::string_view name,
    const TimeInterval& interval) const {
  const auto* index = impl_->constraint_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  const auto [first, last] = make_index_range(*index, interval);
  return ResolveIndex(Slice(*index, first, last), impl_->constraints_);
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConditionedConstraints(
    std_future::span<const Identifier> variable_ids) const {
  return ranges::views::for_each(
      variable_ids, [this, seen = std::unordered_set<Identifier>{}](const Identifier& variable_id) mutable {
        return ranges::yield_from(
            GetConditionedConstraints(variable_id) |
            ranges::views::filter([&seen](const auto& constraint) { return seen.insert(constraint->Id()).second; }));
      });
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConditioningConstraints(
    std_future::span<const Identifier> variable_ids) const {
  return ranges::views::for_each(
      variable_ids, [this, seen = std::unordered_set<Identifier>{}](const Identifier& variable_id) mutable {
        return ranges::yield_from(
            GetConditioningConstraints(variable_id) |
            ranges::views::filter([&seen](const auto& constraint) { return seen.insert(constraint->Id()).second; }));
      });
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConditionedConstraints(
    const Identifier& variable_id) const {
  auto it = impl_->outgoing_adjacency_list_.find(variable_id);
  if (it == nullptr) {
    return {};
  }
  return *it | ranges::views::transform([this](const Identifier& cid) { return impl_->constraints_.at(cid); });
}

template <typename T>
single_pass_view<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::GetConditioningConstraints(
    const Identifier& variable_id) const {
  auto it = impl_->incoming_adjacency_list_.find(variable_id);
  if (it == nullptr) {
    return {};
  }
  return *it | ranges::views::transform([this](const Identifier& cid) { return impl_->constraints_.at(cid); });
}

template <typename T>
bool DynamicBayesianNetwork_<T>::HasConditioningConstraints(const Identifier& variable_id) const {
  auto it = impl_->incoming_adjacency_list_.find(variable_id);
  return it != nullptr && !it->empty();
}

template <typename T>
bool DynamicBayesianNetwork_<T>::HasConditionedConstraints(const Identifier& variable_id) const {
  auto it = impl_->outgoing_adjacency_list_.find(variable_id);
  return it != nullptr && !it->empty();
}

// Value implementations
template <typename T>
std::shared_ptr<const AbstractValue> DynamicBayesianNetwork_<T>::GetValue(const Identifier& id) const {
  auto it = impl_->values_.find(id);
  return it != nullptr ? *it : nullptr;
}

template <typename T>
std::shared_ptr<const AbstractValue> DynamicBayesianNetwork_<T>::GetLatestValue(std::string_view name) const {
  const auto* index = impl_->value_indices_.find(std::string{name});
  if (index == nullptr || index->empty()) {
    return nullptr;
  }
  auto value_it = impl_->values_.find(index->back());
  return value_it != nullptr ? *value_it : nullptr;
}

template <typename T>
std::shared_ptr<const AbstractValue> DynamicBayesianNetwork_<T>::GetLatestValue(TimePoint time) const {
  return GetLatestValue(DynamicBayesianNetwork_<T>::kDefaultName, time);
}

template <typename T>
std::shared_ptr<const AbstractValue> DynamicBayesianNetwork_<T>::GetLatestValue(std::string_view name, TimePoint time)
    const {
  const auto* index = impl_->value_indices_.find(std::string{name});
  if (index == nullptr) {
    return nullptr;
  }
  auto it = std::upper_bound(index->begin(), index->end(), time, TimeAwareIdentifierCompare{});
  if (it == index->begin()) {
    return nullptr;
  }
  auto value_it = impl_->values_.find(*std::prev(it));
  return value_it != nullptr ? *value_it : nullptr;
}

template <typename T>
single_pass_view<std::shared_ptr<const AbstractValue>> DynamicBayesianNetwork_<T>::GetValues() const {
  return impl_->values_ | ranges::views::values;
}

template <typename T>
single_pass_view<std::shared_ptr<const AbstractValue>> DynamicBayesianNetwork_<T>::GetValues(
    std::string_view name) const {
  const auto* index = impl_->value_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  return ResolveIndex(*index, impl_->values_);
}

template <typename T>
single_pass_view<std::shared_ptr<const AbstractValue>> DynamicBayesianNetwork_<T>::GetValues(
    const TimeInterval& interval) const {
  return GetValues(DynamicBayesianNetwork_<T>::kDefaultName, interval);
}

template <typename T>
single_pass_view<std::shared_ptr<const AbstractValue>> DynamicBayesianNetwork_<T>::GetValues(
    std::string_view name,
    const TimeInterval& interval) const {
  const auto* index = impl_->value_indices_.find(std::string{name});
  if (index == nullptr) {
    return {};
  }
  const auto [first, last] = make_index_range(*index, interval);
  return ResolveIndex(Slice(*index, first, last), impl_->values_);
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Add(std::shared_ptr<const Variable_<T>> variable) {
  const auto& id = variable->Id();
  if (impl_->variables_.count(id) > 0) {
    return Err(Error::kFailure, fmt::format("variable '{}' already exists in the network", id.name));
  }
  impl_->incoming_adjacency_list_ = impl_->incoming_adjacency_list_.set(id, {});
  impl_->outgoing_adjacency_list_ = impl_->outgoing_adjacency_list_.set(id, {});
  impl_->variable_indices_ = impl_->variable_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->variable_indices_ =
      impl_->variable_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->variables_ = impl_->variables_.set(id, variable);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Add(std::shared_ptr<const Constraint_<T>> constraint) {
  const auto& id = constraint->Id();
  if (impl_->constraints_.count(id) > 0) {
    return Err(Error::kFailure, fmt::format("constraint '{}' already exists in the network", id.name));
  }
  // Validate every referenced variable before touching any adjacency list, so
  // that a failed demand leaves the graph untouched.
  if (constraint->HasConditioningVariables()) {
    for (const auto& variable_id : constraint->ConditioningVariables()) {
      BELUGA_ESTIMATION_DEMAND(impl_->variables_.count(variable_id) != 0, "conditioning variable does not exist");
    }
  }
  if (constraint->HasDependentVariables()) {
    for (const auto& variable_id : constraint->DependentVariables()) {
      BELUGA_ESTIMATION_DEMAND(impl_->variables_.count(variable_id) != 0, "dependent variable does not exist");
    }
  }
  if (constraint->HasConditioningVariables()) {
    for (const auto& variable_id : constraint->ConditioningVariables()) {
      impl_->outgoing_adjacency_list_ =
          impl_->outgoing_adjacency_list_.update(variable_id, [&id](auto ids) { return std::move(ids).push_back(id); });
    }
  }
  if (constraint->HasDependentVariables()) {
    for (const auto& variable_id : constraint->DependentVariables()) {
      impl_->incoming_adjacency_list_ =
          impl_->incoming_adjacency_list_.update(variable_id, [&id](auto ids) { return std::move(ids).push_back(id); });
    }
  }
  impl_->constraint_indices_ = impl_->constraint_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->constraint_indices_ =
      impl_->constraint_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->constraints_ = impl_->constraints_.set(id, constraint);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Add(std::shared_ptr<const AbstractValue> value) {
  const auto& id = value->Id();
  if (impl_->values_.count(id) > 0) {
    return Err(Error::kFailure, fmt::format("value '{}' already exists in the network", id.name));
  }
  impl_->value_indices_ = impl_->value_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->value_indices_ =
      impl_->value_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->values_ = impl_->values_.set(id, value);
  return Ok();
}

template <typename T>
Result_<std::shared_ptr<const Variable_<T>>> DynamicBayesianNetwork_<T>::MaybeAdd(
    std::shared_ptr<const Variable_<T>> variable) {
  const auto& id = variable->Id();
  auto it = impl_->variables_.find(id);
  if (it != nullptr) {
    // The stored variable must be exactly the kind that was proposed; a
    // disagreement means two parts of the system disagree about what it is.
    if (typeid(**it) != typeid(*variable)) {
      return Err(Error::kFailure, fmt::format("variable '{}' already exists with a different type", id.name));
    }
    return *it;
  }
  impl_->incoming_adjacency_list_ = impl_->incoming_adjacency_list_.set(id, {});
  impl_->outgoing_adjacency_list_ = impl_->outgoing_adjacency_list_.set(id, {});
  impl_->variable_indices_ = impl_->variable_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->variable_indices_ =
      impl_->variable_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->variables_ = impl_->variables_.set(id, variable);
  return variable;
}

template <typename T>
Result_<std::shared_ptr<const Constraint_<T>>> DynamicBayesianNetwork_<T>::MaybeAdd(
    std::shared_ptr<const Constraint_<T>> constraint) {
  const auto& id = constraint->Id();
  auto it = impl_->constraints_.find(id);
  if (it != nullptr) {
    // The stored constraint must cover the same variables as the proposed one;
    // a disagreement means two parts of the system disagree about what it is.
    const bool equivalent = ranges::equal((*it)->ConditioningVariables(), constraint->ConditioningVariables()) &&
                            ranges::equal((*it)->DependentVariables(), constraint->DependentVariables());
    if (!equivalent) {
      return Err(Error::kFailure, fmt::format("constraint '{}' already exists with different variables", id.name));
    }
    return *it;
  }
  // Validate every referenced variable before touching any adjacency list, so
  // that a failed demand leaves the graph untouched.
  if (constraint->HasConditioningVariables()) {
    for (const auto& variable_id : constraint->ConditioningVariables()) {
      BELUGA_ESTIMATION_DEMAND(impl_->variables_.count(variable_id) != 0, "conditioning variable does not exist");
    }
  }
  if (constraint->HasDependentVariables()) {
    for (const auto& variable_id : constraint->DependentVariables()) {
      BELUGA_ESTIMATION_DEMAND(impl_->variables_.count(variable_id) != 0, "dependent variable does not exist");
    }
  }
  if (constraint->HasConditioningVariables()) {
    for (const auto& variable_id : constraint->ConditioningVariables()) {
      impl_->outgoing_adjacency_list_ =
          impl_->outgoing_adjacency_list_.update(variable_id, [&id](auto ids) { return std::move(ids).push_back(id); });
    }
  }
  if (constraint->HasDependentVariables()) {
    for (const auto& variable_id : constraint->DependentVariables()) {
      impl_->incoming_adjacency_list_ =
          impl_->incoming_adjacency_list_.update(variable_id, [&id](auto ids) { return std::move(ids).push_back(id); });
    }
  }
  impl_->constraint_indices_ = impl_->constraint_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->constraint_indices_ =
      impl_->constraint_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->constraints_ = impl_->constraints_.set(id, constraint);
  return constraint;
}

template <typename T>
Result_<std::shared_ptr<const AbstractValue>> DynamicBayesianNetwork_<T>::MaybeAdd(
    std::shared_ptr<const AbstractValue> value) {
  const auto& id = value->Id();
  auto it = impl_->values_.find(id);
  if (it != nullptr) {
    // The stored value must be exactly the kind that was proposed.
    if (typeid(**it) != typeid(*value)) {
      return Err(Error::kFailure, fmt::format("value '{}' already exists with a different type", id.name));
    }
    return *it;
  }
  impl_->value_indices_ = impl_->value_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->value_indices_ =
      impl_->value_indices_.update(id.name, [&id](auto ids) { return WithSortedId(std::move(ids), id); });
  impl_->values_ = impl_->values_.set(id, value);
  return value;
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Update(std::shared_ptr<const Variable_<T>> variable) {
  const auto& id = variable->Id();
  if (impl_->variables_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("variable '{}' does not exist in the network", id.name));
  }
  impl_->variables_ = impl_->variables_.set(id, variable);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Update(std::shared_ptr<const Constraint_<T>> constraint) {
  const auto& id = constraint->Id();
  if (impl_->constraints_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("constraint '{}' does not exist in the network", id.name));
  }
  auto prev_constraint = impl_->constraints_.at(id);
  const bool equivalent_constraint =
      ranges::equal(prev_constraint->ConditioningVariables(), constraint->ConditioningVariables()) &&
      ranges::equal(prev_constraint->DependentVariables(), constraint->DependentVariables());
  BELUGA_ESTIMATION_DEMAND(equivalent_constraint, "constraints are not equivalent");
  impl_->constraints_ = impl_->constraints_.set(id, constraint);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Update(std::shared_ptr<const AbstractValue> value) {
  const auto& id = value->Id();
  if (impl_->values_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("value '{}' does not exist in the network", id.name));
  }
  impl_->values_ = impl_->values_.set(id, value);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Remove(std::shared_ptr<const Variable_<T>> variable) {
  const auto& id = variable->Id();
  if (impl_->variables_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("variable '{}' does not exist in the network", id.name));
  }
  BELUGA_ESTIMATION_DEMAND(impl_->incoming_adjacency_list_.at(id).empty(), "variable has incoming constraints");
  BELUGA_ESTIMATION_DEMAND(impl_->outgoing_adjacency_list_.at(id).empty(), "variable has outgoing constraints");
  impl_->incoming_adjacency_list_ = impl_->incoming_adjacency_list_.erase(id);
  impl_->outgoing_adjacency_list_ = impl_->outgoing_adjacency_list_.erase(id);
  impl_->variable_indices_ = impl_->variable_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->variable_indices_ =
      impl_->variable_indices_.update(id.name, [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->variables_ = impl_->variables_.erase(id);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Remove(std::shared_ptr<const Constraint_<T>> constraint) {
  const auto& id = constraint->Id();
  if (impl_->constraints_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("constraint '{}' does not exist in the network", id.name));
  }
  if (constraint->HasConditioningVariables()) {
    for (const auto& variable_id : constraint->ConditioningVariables()) {
      // Invariant: a constraint's referenced variables exist for as long as the
      // constraint does, since Remove(Variable) refuses to delete connected
      // variables.
      BELUGA_ESTIMATION_ASSERT(impl_->outgoing_adjacency_list_.count(variable_id) != 0);
      impl_->outgoing_adjacency_list_ = impl_->outgoing_adjacency_list_.update(
          variable_id, [&id](auto ids) { return WithoutId(std::move(ids), id); });
    }
  }
  if (constraint->HasDependentVariables()) {
    for (const auto& variable_id : constraint->DependentVariables()) {
      BELUGA_ESTIMATION_ASSERT(impl_->incoming_adjacency_list_.count(variable_id) != 0);
      impl_->incoming_adjacency_list_ = impl_->incoming_adjacency_list_.update(
          variable_id, [&id](auto ids) { return WithoutId(std::move(ids), id); });
    }
  }
  impl_->constraint_indices_ = impl_->constraint_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->constraint_indices_ =
      impl_->constraint_indices_.update(id.name, [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->constraints_ = impl_->constraints_.erase(id);
  return Ok();
}

template <typename T>
Result DynamicBayesianNetwork_<T>::Remove(std::shared_ptr<const AbstractValue> value) {
  const auto& id = value->Id();
  if (impl_->values_.count(id) == 0) {
    return Err(Error::kFailure, fmt::format("value '{}' does not exist in the network", id.name));
  }
  impl_->value_indices_ = impl_->value_indices_.update(
      std::string{DynamicBayesianNetwork_<T>::kDefaultName},
      [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->value_indices_ =
      impl_->value_indices_.update(id.name, [&id](auto ids) { return WithoutSortedId(std::move(ids), id); });
  impl_->values_ = impl_->values_.erase(id);
  return Ok();
}

template <typename T>
void DynamicBayesianNetwork_<T>::Clear() {
  impl_->incoming_adjacency_list_ = {};
  impl_->outgoing_adjacency_list_ = {};
  impl_->variable_indices_ = {};
  impl_->constraint_indices_ = {};
  impl_->value_indices_ = {};
  impl_->variables_ = {};
  impl_->constraints_ = {};
  impl_->values_ = {};
}

template <typename T>
bool DynamicBayesianNetwork_<T>::Accept(DynamicBayesianNetworkVisitor_<T>& visitor) const {
  std::unordered_map<Identifier, std::size_t> in_degree;
  std::set<Identifier, TimeAwareIdentifierCompare> ready_queue;

  for (const auto& [id, _] : impl_->variables_) {
    in_degree[id] = impl_->incoming_adjacency_list_.at(id).size();
    if (in_degree[id] == 0) {
      ready_queue.insert(id);
    }
  }

  for (const auto& [id, constraint] : impl_->constraints_) {
    in_degree[id] = constraint->HasConditioningVariables() ? constraint->ConditioningVariables().size() : 0;
    if (in_degree[id] == 0) {
      ready_queue.insert(id);
    }
  }

  for (const auto& [id, _] : impl_->values_) {
    ready_queue.insert(id);
  }

  std::size_t visited_count = 0;

  while (!ready_queue.empty()) {
    auto it = ready_queue.begin();
    Identifier current = *it;
    ready_queue.erase(it);
    visited_count++;

    if (auto val_it = impl_->values_.find(current); val_it != nullptr) {
      visitor.Visit(**val_it);
    } else if (auto var_it = impl_->variables_.find(current); var_it != nullptr) {
      visitor.Visit(**var_it);
      for (const auto& target_constraint : impl_->outgoing_adjacency_list_.at(current)) {
        if (--in_degree[target_constraint] == 0) {
          ready_queue.insert(target_constraint);
        }
      }
    } else if (auto const_it = impl_->constraints_.find(current); const_it != nullptr) {
      visitor.Visit(**const_it);
      if ((*const_it)->HasDependentVariables()) {
        for (const auto& target_var : (*const_it)->DependentVariables()) {
          if (--in_degree[target_var] == 0) {
            ready_queue.insert(target_var);
          }
        }
      }
    }
  }

  return visited_count < impl_->variables_.size() + impl_->constraints_.size() + impl_->values_.size();
}

template class DynamicBayesianNetwork_<double>;
template class DynamicBayesianNetwork_<float>;

}  // namespace beluga_estimation
