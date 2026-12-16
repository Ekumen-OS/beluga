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
#include <memory>
#include <ostream>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>

#include <benchmark/benchmark.h>

#include <immer/flex_vector.hpp>
#include <immer/map.hpp>
#include <immer/map_transient.hpp>

#include <beluga_estimation/core/identifier.hpp>

// Snapshot, write and lookup costs of the DBN containers, std vs immer.

namespace {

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

TickIds MakeTickIds(int tick) {
  const auto at = [](int seconds) { return TimePoint(std::chrono::seconds(seconds)); };
  return {
      Identifier{"pose", at(tick)}, Identifier{"measurement", at(tick)}, Identifier{"kinematic", at(tick)},
      Identifier{"pose", at(tick - 1)}};
}

PayloadPtr MakePayload(int tick) {
  const auto value = static_cast<double>(tick);
  return std::make_shared<const Payload>(Payload{value, value, value});
}

// DBN containers before the port.
struct StdContainers {
  using Map = std::unordered_map<Identifier, PayloadPtr>;
  using Adjacency = std::unordered_map<Identifier, std::vector<Identifier>>;
  Map variables;
  Map constraints;
  Map values;
  Adjacency incoming;
  Adjacency outgoing;

  // Same writes as the DBN Add() calls for one tick.
  void InsertTick(int tick) {
    const auto ids = MakeTickIds(tick);
    variables.emplace(ids.variable, MakePayload(tick));
    incoming.emplace(ids.variable, std::vector<Identifier>{});
    outgoing.emplace(ids.variable, std::vector<Identifier>{});
    values.emplace(ids.value, MakePayload(tick));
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
    constraints.erase(ids.constraint);
    values.erase(ids.value);
    incoming.erase(ids.variable);
    outgoing.erase(ids.variable);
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
  Map variables;
  Map constraints;
  Map values;
  Adjacency incoming;
  Adjacency outgoing;

  static auto Append(const Identifier& id) {
    return [&id](immer::flex_vector<Identifier> list) { return std::move(list).push_back(id); };
  }

  void InsertTick(int tick) {
    const auto ids = MakeTickIds(tick);
    variables = variables.set(ids.variable, MakePayload(tick));
    incoming = incoming.set(ids.variable, {});
    outgoing = outgoing.set(ids.variable, {});
    values = values.set(ids.value, MakePayload(tick));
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
    for (int tick = first; tick < first + count; ++tick) {
      const auto ids = MakeTickIds(tick);
      transient_variables.set(ids.variable, MakePayload(tick));
      transient_incoming.set(ids.variable, {});
      transient_outgoing.set(ids.variable, {});
      transient_values.set(ids.value, MakePayload(tick));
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
  }

  void RemoveTick(int tick) {
    const auto ids = MakeTickIds(tick);
    if (tick > 0) {
      outgoing = outgoing.update(ids.previous_variable, [](immer::flex_vector<Identifier> list) {
        const auto size = list.size();
        return std::move(list).take(size - 1);
      });
    }
    constraints = constraints.erase(ids.constraint);
    values = values.erase(ids.value);
    incoming = incoming.erase(ids.variable);
    outgoing = outgoing.erase(ids.variable);
    variables = variables.erase(ids.variable);
  }

  [[nodiscard]] const PayloadPtr* FindVariable(const Identifier& id) const { return variables.find(id); }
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
