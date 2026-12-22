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
#include <chrono>
#include <cstddef>
#include <map>
#include <memory>
#include <ostream>
#include <random>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <benchmark/benchmark.h>

#include <immer/flex_vector.hpp>
#include <immer/map.hpp>
#include <immer/map_transient.hpp>

#include <beluga_estimation/core/identifier.hpp>
#include <beluga_estimation/core/network.hpp>

// Snapshot, write and lookup costs of the DBN and estimate store containers,
// std vs immer.

namespace {

using beluga_estimation::DynamicBayesianNetwork;
using beluga_estimation::Identifier;
using beluga_estimation::TimePoint;

struct Payload {
  double x;
  double y;
  double theta;
};

using PayloadPtr = std::shared_ptr<const Payload>;

// Ids added to the DBN in one tick.
struct TickIds {
  Identifier variable;
  Identifier value;
  Identifier constraint;
  Identifier previous_variable;
};

// Variable added to the DBN in one tick.
Identifier MakeVariableId(int tick) {
  return Identifier{"pose", TimePoint(std::chrono::seconds(tick))};
}

TickIds MakeTickIds(int tick) {
  const auto at = [](int seconds) { return TimePoint(std::chrono::seconds(seconds)); };
  return {
      MakeVariableId(tick), Identifier{"measurement", at(tick)}, Identifier{"kinematic", at(tick)},
      MakeVariableId(tick - 1)};
}

PayloadPtr MakePayload(int tick) {
  const auto value = static_cast<double>(tick);
  return std::make_shared<const Payload>(Payload{value, value, value});
}

// Name of the index that holds every element.
constexpr std::string_view kDefaultName = DynamicBayesianNetwork::kDefaultName;

// Time order of the DBN indices: timestamp first, then name.
// Same order as TimeAwareIdentifierCompare in network.cpp.
struct TimeAwareIdentifierCompare {
  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.timestamp, a.name) < std::tie(b.timestamp, b.name);
  }
};

// Order of the estimate store: name first, then timestamp.
// Same order as NameAwareIdentifierCompare in estimate_store.cpp.
struct NameAwareIdentifierCompare {
  bool operator()(const Identifier& a, const Identifier& b) const {
    return std::tie(a.name, a.timestamp) < std::tie(b.name, b.timestamp);
  }
};

// DBN containers before the port.
struct StdContainers {
  using Map = std::unordered_map<Identifier, PayloadPtr>;
  using Adjacency = std::unordered_map<Identifier, std::vector<Identifier>>;
  using Indices = std::unordered_map<std::string, std::set<Identifier, TimeAwareIdentifierCompare>>;
  Map variables;
  Map constraints;
  Map values;
  Adjacency incoming;
  Adjacency outgoing;
  Indices variable_indices;
  Indices constraint_indices;
  Indices value_indices;

  // Same writes as the DBN Add() calls for one tick.
  void InsertTick(int tick) {
    const auto ids = MakeTickIds(tick);
    variable_indices[std::string{kDefaultName}].insert(ids.variable);
    variable_indices[ids.variable.name].insert(ids.variable);
    variables.emplace(ids.variable, MakePayload(tick));
    incoming.emplace(ids.variable, std::vector<Identifier>{});
    outgoing.emplace(ids.variable, std::vector<Identifier>{});
    value_indices[std::string{kDefaultName}].insert(ids.value);
    value_indices[ids.value.name].insert(ids.value);
    values.emplace(ids.value, MakePayload(tick));
    constraint_indices[std::string{kDefaultName}].insert(ids.constraint);
    constraint_indices[ids.constraint.name].insert(ids.constraint);
    constraints.emplace(ids.constraint, MakePayload(tick));
    incoming[ids.variable].push_back(ids.constraint);
    if (tick > 0) {
      outgoing[ids.previous_variable].push_back(ids.constraint);
    }
  }

  void InsertTicks(int first, int count) {
    for (int tick = first; tick < first + count; ++tick) {
      InsertTick(tick);
    }
  }

  // Undoes InsertTick for the latest tick.
  void RemoveTick(int tick) {
    const auto ids = MakeTickIds(tick);
    if (tick > 0) {
      outgoing[ids.previous_variable].pop_back();
    }
    constraint_indices[std::string{kDefaultName}].erase(ids.constraint);
    constraint_indices[ids.constraint.name].erase(ids.constraint);
    constraints.erase(ids.constraint);
    value_indices[std::string{kDefaultName}].erase(ids.value);
    value_indices[ids.value.name].erase(ids.value);
    values.erase(ids.value);
    incoming.erase(ids.variable);
    outgoing.erase(ids.variable);
    variable_indices[std::string{kDefaultName}].erase(ids.variable);
    variable_indices[ids.variable.name].erase(ids.variable);
    variables.erase(ids.variable);
  }

  const PayloadPtr* FindVariable(const Identifier& id) const {
    const auto it = variables.find(id);
    return it != variables.end() ? &it->second : nullptr;
  }
};

// DBN containers after the port.
struct ImmerContainers {
  using Map = immer::map<Identifier, PayloadPtr>;
  using Adjacency = immer::map<Identifier, immer::flex_vector<Identifier>>;
  using Indices = immer::map<std::string, immer::flex_vector<Identifier>>;
  Map variables;
  Map constraints;
  Map values;
  Adjacency incoming;
  Adjacency outgoing;
  Indices variable_indices;
  Indices constraint_indices;
  Indices value_indices;

  static auto Append(const Identifier& id) {
    return [&id](immer::flex_vector<Identifier> list) { return std::move(list).push_back(id); };
  }

  // Sorted insertion into a time index. Same as WithSortedId in network.cpp.
  static auto SortedInsert(const Identifier& id) {
    return [&id](immer::flex_vector<Identifier> list) {
      const TimeAwareIdentifierCompare compare;
      if (list.empty() || compare(list.back(), id)) {
        return std::move(list).push_back(id);
      }
      const auto it = std::lower_bound(list.begin(), list.end(), id, compare);
      if (it != list.end() && *it == id) {
        return list;
      }
      const auto position = static_cast<std::size_t>(it - list.begin());
      return std::move(list).insert(position, id);
    };
  }

  // Sorted removal from a time index. Same as WithoutSortedId in network.cpp.
  static auto SortedErase(const Identifier& id) {
    return [&id](immer::flex_vector<Identifier> list) {
      const auto it = std::lower_bound(list.begin(), list.end(), id, TimeAwareIdentifierCompare{});
      if (it == list.end() || *it != id) {
        return list;
      }
      const auto position = static_cast<std::size_t>(it - list.begin());
      return std::move(list).erase(position);
    };
  }

  void InsertTick(int tick) {
    const auto ids = MakeTickIds(tick);
    variable_indices = variable_indices.update(std::string{kDefaultName}, SortedInsert(ids.variable));
    variable_indices = variable_indices.update(ids.variable.name, SortedInsert(ids.variable));
    variables = variables.set(ids.variable, MakePayload(tick));
    incoming = incoming.set(ids.variable, {});
    outgoing = outgoing.set(ids.variable, {});
    value_indices = value_indices.update(std::string{kDefaultName}, SortedInsert(ids.value));
    value_indices = value_indices.update(ids.value.name, SortedInsert(ids.value));
    values = values.set(ids.value, MakePayload(tick));
    constraint_indices = constraint_indices.update(std::string{kDefaultName}, SortedInsert(ids.constraint));
    constraint_indices = constraint_indices.update(ids.constraint.name, SortedInsert(ids.constraint));
    constraints = constraints.set(ids.constraint, MakePayload(tick));
    incoming = incoming.update(ids.variable, Append(ids.constraint));
    if (tick > 0) {
      outgoing = outgoing.update(ids.previous_variable, Append(ids.constraint));
    }
  }

  void InsertTicks(int first, int count) {
    for (int tick = first; tick < first + count; ++tick) {
      InsertTick(tick);
    }
  }

  // The same writes as InsertTicks, batched through transients.
  void InsertTicksTransient(int first, int count) {
    auto transient_variables = variables.transient();
    auto transient_constraints = constraints.transient();
    auto transient_values = values.transient();
    auto transient_incoming = incoming.transient();
    auto transient_outgoing = outgoing.transient();
    auto transient_variable_indices = variable_indices.transient();
    auto transient_constraint_indices = constraint_indices.transient();
    auto transient_value_indices = value_indices.transient();
    for (int tick = first; tick < first + count; ++tick) {
      const auto ids = MakeTickIds(tick);
      transient_variable_indices.update(std::string{kDefaultName}, SortedInsert(ids.variable));
      transient_variable_indices.update(ids.variable.name, SortedInsert(ids.variable));
      transient_variables.set(ids.variable, MakePayload(tick));
      transient_incoming.set(ids.variable, {});
      transient_outgoing.set(ids.variable, {});
      transient_value_indices.update(std::string{kDefaultName}, SortedInsert(ids.value));
      transient_value_indices.update(ids.value.name, SortedInsert(ids.value));
      transient_values.set(ids.value, MakePayload(tick));
      transient_constraint_indices.update(std::string{kDefaultName}, SortedInsert(ids.constraint));
      transient_constraint_indices.update(ids.constraint.name, SortedInsert(ids.constraint));
      transient_constraints.set(ids.constraint, MakePayload(tick));
      transient_incoming.update(ids.variable, Append(ids.constraint));
      if (tick > 0) {
        transient_outgoing.update(ids.previous_variable, Append(ids.constraint));
      }
    }
    variables = transient_variables.persistent();
    constraints = transient_constraints.persistent();
    values = transient_values.persistent();
    incoming = transient_incoming.persistent();
    outgoing = transient_outgoing.persistent();
    variable_indices = transient_variable_indices.persistent();
    constraint_indices = transient_constraint_indices.persistent();
    value_indices = transient_value_indices.persistent();
  }

  void RemoveTick(int tick) {
    const auto ids = MakeTickIds(tick);
    if (tick > 0) {
      outgoing = outgoing.update(ids.previous_variable, [](immer::flex_vector<Identifier> list) {
        const auto size = list.size();
        return std::move(list).take(size - 1);
      });
    }
    constraint_indices = constraint_indices.update(std::string{kDefaultName}, SortedErase(ids.constraint));
    constraint_indices = constraint_indices.update(ids.constraint.name, SortedErase(ids.constraint));
    constraints = constraints.erase(ids.constraint);
    value_indices = value_indices.update(std::string{kDefaultName}, SortedErase(ids.value));
    value_indices = value_indices.update(ids.value.name, SortedErase(ids.value));
    values = values.erase(ids.value);
    incoming = incoming.erase(ids.variable);
    outgoing = outgoing.erase(ids.variable);
    variable_indices = variable_indices.update(std::string{kDefaultName}, SortedErase(ids.variable));
    variable_indices = variable_indices.update(ids.variable.name, SortedErase(ids.variable));
    variables = variables.erase(ids.variable);
  }

  [[nodiscard]] const PayloadPtr* FindVariable(const Identifier& id) const { return variables.find(id); }
};

// Estimate store container before the port, written with one estimate per
// tick. The estimate of a tick has the id of the tick's variable.
struct StdEstimateStore {
  std::map<Identifier, PayloadPtr, NameAwareIdentifierCompare> store;
  std::unordered_map<std::string, std::size_t> stats;  // Entries per estimate name.

  // Same write as EstimateStore Add() with kExact.
  void InsertTick(int tick) {
    auto id = MakeVariableId(tick);
    auto& count = stats[id.name];
    if (store.insert_or_assign(std::move(id), MakePayload(tick)).second) {
      ++count;
    }
  }

  void InsertTicks(int first, int count) {
    for (int tick = first; tick < first + count; ++tick) {
      InsertTick(tick);
    }
  }

  // Undoes InsertTick for the latest tick.
  void RemoveTick(int tick) {
    const auto id = MakeVariableId(tick);
    if (store.erase(id) > 0 && --stats[id.name] == 0) {
      stats.erase(id.name);
    }
  }

  // Finds the estimate of variable `id`.
  [[nodiscard]] const PayloadPtr* FindVariable(const Identifier& id) const {
    const auto it = store.find(id);
    return it != store.end() ? &it->second : nullptr;
  }
};

// Estimate store container after the port.
struct ImmerEstimateStore {
  using Entry = std::pair<Identifier, PayloadPtr>;
  immer::flex_vector<Entry> store;
  immer::map<std::string, std::size_t> stats;  // Entries per estimate name.

  // Same as LowerBound in estimate_store.cpp.
  [[nodiscard]] auto LowerBound(const Identifier& id) const {
    return std::lower_bound(store.begin(), store.end(), id, [](const Entry& entry, const Identifier& value) {
      return NameAwareIdentifierCompare{}(entry.first, value);
    });
  }

  // Same write as EstimateStore Add() with kExact.
  void InsertTick(int tick) {
    auto id = MakeVariableId(tick);
    const auto it = LowerBound(id);
    const auto position = static_cast<std::size_t>(it - store.begin());
    if (it == store.end() || it->first != id) {
      stats = stats.update(id.name, [](std::size_t count) { return count + 1; });
      store = store.insert(position, Entry{std::move(id), MakePayload(tick)});
    } else {
      store = store.set(position, Entry{std::move(id), MakePayload(tick)});
    }
  }

  void InsertTicks(int first, int count) {
    for (int tick = first; tick < first + count; ++tick) {
      InsertTick(tick);
    }
  }

  // Undoes InsertTick for the latest tick.
  void RemoveTick(int tick) {
    const auto id = MakeVariableId(tick);
    const auto it = LowerBound(id);
    if (it != store.end() && it->first == id) {
      store = store.erase(static_cast<std::size_t>(it - store.begin()));
      auto count = stats.at(id.name);
      if (--count == 0) {
        stats = stats.erase(id.name);
      } else {
        stats = stats.set(id.name, count);
      }
    }
  }

  // Finds the estimate of variable `id`.
  [[nodiscard]] const PayloadPtr* FindVariable(const Identifier& id) const {
    const auto it = LowerBound(id);
    return it != store.end() && it->first == id ? &it->second : nullptr;
  }
};

template <typename Containers>
Containers MakeContainers(int size) {
  Containers containers;
  containers.InsertTicks(0, size);
  return containers;
}

template <typename Containers>
void Snapshot(benchmark::State& state) {
  const auto live = MakeContainers<Containers>(static_cast<int>(state.range(0)));
  for (auto _ : state) {
    Containers snapshot = live;
    benchmark::DoNotOptimize(snapshot);
  }
}

// Ticks inserted per timed iteration.
constexpr int kTicksPerIteration = 100;

template <typename Containers, void (Containers::*Insert)(int, int)>
void TickInsert(benchmark::State& state) {
  const auto size = static_cast<int>(state.range(0));
  auto live = MakeContainers<Containers>(size);
  for (auto _ : state) {
    (live.*Insert)(size, kTicksPerIteration);
    benchmark::ClobberMemory();
    state.PauseTiming();
    for (int tick = size + kTicksPerIteration - 1; tick >= size; --tick) {
      live.RemoveTick(tick);
    }
    state.ResumeTiming();
  }
  state.SetItemsProcessed(state.iterations() * kTicksPerIteration);
}

template <typename Containers>
void Lookup(benchmark::State& state) {
  const auto size = static_cast<int>(state.range(0));
  const auto live = MakeContainers<Containers>(size);
  std::vector<Identifier> probes;
  probes.reserve(static_cast<std::size_t>(size));
  for (int tick = 0; tick < size; ++tick) {
    probes.push_back(MakeTickIds(tick).variable);
  }
  std::shuffle(probes.begin(), probes.end(), std::mt19937{0});
  std::size_t next = 0;
  for (auto _ : state) {
    const PayloadPtr* found = live.FindVariable(probes[next]);
    benchmark::DoNotOptimize(found);
    next = (next + 1) % probes.size();
  }
}

void RegisterSizes(benchmark::internal::Benchmark* benchmark) {
  benchmark->Arg(1000)->Arg(10000)->Arg(100000);
}

}  // namespace

BENCHMARK_TEMPLATE(Snapshot, StdContainers)->Name("BM_Snapshot_Std")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Snapshot, ImmerContainers)->Name("BM_Snapshot_Immer")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(TickInsert, StdContainers, &StdContainers::InsertTicks)
    ->Name("BM_TickInsert_Std")
    ->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(TickInsert, ImmerContainers, &ImmerContainers::InsertTicks)
    ->Name("BM_TickInsert_Immer")
    ->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(TickInsert, ImmerContainers, &ImmerContainers::InsertTicksTransient)
    ->Name("BM_TickInsertTransient_Immer")
    ->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Lookup, StdContainers)->Name("BM_Lookup_Std")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Lookup, ImmerContainers)->Name("BM_Lookup_Immer")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Snapshot, StdEstimateStore)->Name("BM_Snapshot_EstimateStore_Std")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Snapshot, ImmerEstimateStore)->Name("BM_Snapshot_EstimateStore_Immer")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(TickInsert, StdEstimateStore, &StdEstimateStore::InsertTicks)
    ->Name("BM_TickInsert_EstimateStore_Std")
    ->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(TickInsert, ImmerEstimateStore, &ImmerEstimateStore::InsertTicks)
    ->Name("BM_TickInsert_EstimateStore_Immer")
    ->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Lookup, StdEstimateStore)->Name("BM_Lookup_EstimateStore_Std")->Apply(RegisterSizes);
BENCHMARK_TEMPLATE(Lookup, ImmerEstimateStore)->Name("BM_Lookup_EstimateStore_Immer")->Apply(RegisterSizes);
