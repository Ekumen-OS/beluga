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

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <immer/flex_vector.hpp>
#include <immer/map.hpp>

#include <beluga_estimation/core/identifier.hpp>

namespace {

using beluga_estimation::Identifier;
using beluga_estimation::TimePoint;

struct Payload {
  int value;
};

using PayloadPtr = std::shared_ptr<const Payload>;
using LiveMap = immer::map<Identifier, PayloadPtr>;
using AdjacencyMap = immer::map<Identifier, immer::flex_vector<Identifier>>;

Identifier MakeId(const std::string& name, int seconds) {
  return Identifier{name, TimePoint(std::chrono::seconds(seconds))};
}

PayloadPtr MakePayload(int value) {
  return std::make_shared<const Payload>(Payload{value});
}

// A map of `count` entries "var@i" -> Payload{i}.
LiveMap MakeLiveMap(int count) {
  LiveMap map;
  for (int i = 0; i < count; ++i) {
    map = map.set(MakeId("var", i), MakePayload(i));
  }
  return map;
}

std::vector<int> ValuesOf(const immer::flex_vector<Identifier>& ids) {
  std::vector<int> result;
  for (const auto& id : ids) {
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(id.timestamp.time_since_epoch());
    result.push_back(static_cast<int>(seconds.count()));
  }
  return result;
}

TEST(SnapshotIsolationTest, SnapshotUnaffectedByAddReplaceErase) {
  constexpr int kCount = 100;
  auto live = MakeLiveMap(kCount);
  const auto snapshot = live;

  live = live.set(MakeId("new", 0), MakePayload(1000));  // add
  live = live.set(MakeId("var", 10), MakePayload(-10));  // replace
  live = live.erase(MakeId("var", 20));                  // erase

  ASSERT_EQ(snapshot.size(), static_cast<std::size_t>(kCount));
  for (int i = 0; i < kCount; ++i) {
    const auto* found = snapshot.find(MakeId("var", i));
    ASSERT_NE(found, nullptr) << "missing key var@" << i;
    EXPECT_EQ((*found)->value, i);
  }
  EXPECT_EQ(snapshot.find(MakeId("new", 0)), nullptr);

  // Live map reflects the changes.
  EXPECT_EQ(live.size(), static_cast<std::size_t>(kCount));  // +1 added, -1 erased
  ASSERT_NE(live.find(MakeId("new", 0)), nullptr);
  EXPECT_EQ((*live.find(MakeId("new", 0)))->value, 1000);
  ASSERT_NE(live.find(MakeId("var", 10)), nullptr);
  EXPECT_EQ((*live.find(MakeId("var", 10)))->value, -10);
  EXPECT_EQ(live.find(MakeId("var", 20)), nullptr);
}

TEST(SnapshotIsolationTest, ReplacedPayloadIsNotSeenBySnapshot) {
  auto live = MakeLiveMap(1);
  const auto snapshot = live;
  const auto key = MakeId("var", 0);
  const auto original = *snapshot.find(key);

  live = live.set(key, MakePayload(42));

  EXPECT_EQ(*snapshot.find(key), original);
  EXPECT_EQ((*snapshot.find(key))->value, 0);
  EXPECT_NE(*live.find(key), original);
  EXPECT_EQ((*live.find(key))->value, 42);
}

TEST(SnapshotIsolationTest, UntouchedEntrySharedBetweenLiveAndSnapshot) {
  auto live = MakeLiveMap(1000);
  const auto key = MakeId("var", 500);
  const auto payload = *live.find(key);

  const auto snapshot = live;
  // A snapshot does not copy the stored shared_ptrs.
  const auto use_count_after_snapshot = payload.use_count();

  live = live.set(MakeId("var", 7), MakePayload(-7));
  live = live.set(MakeId("new", 0), MakePayload(1000));
  live = live.erase(MakeId("var", 8));

  const auto* live_found = live.find(key);
  const auto* snapshot_found = snapshot.find(key);
  ASSERT_NE(live_found, nullptr);
  ASSERT_NE(snapshot_found, nullptr);
  EXPECT_EQ(live_found->get(), payload.get());
  EXPECT_EQ(snapshot_found->get(), payload.get());
  EXPECT_EQ(live_found->get(), snapshot_found->get());

  EXPECT_GE(payload.use_count(), 2);  // local + live
  EXPECT_LE(payload.use_count(), 3);  // local + live + snapshot
  EXPECT_EQ(live_found->use_count(), snapshot_found->use_count());
  EXPECT_EQ(use_count_after_snapshot, 2);
}

TEST(SnapshotIsolationTest, SnapshotCopyDoesNotCopyPayloads) {
  const auto live = MakeLiveMap(1000);
  const auto key = MakeId("var", 123);
  const auto payload = *live.find(key);
  const auto before = payload.use_count();

  const auto snapshot = live;
  const auto another_snapshot = snapshot;

  EXPECT_EQ(payload.use_count(), before);
  EXPECT_EQ(snapshot.find(key)->get(), payload.get());
  EXPECT_EQ(another_snapshot.find(key)->get(), payload.get());
}

TEST(SnapshotIsolationTest, AdjacencyVectorsIsolatedFromAppendAndMiddleErase) {
  const auto a = MakeId("a", 0);
  const auto b = MakeId("b", 0);
  const auto untouched = MakeId("c", 0);

  const auto make_vector = [](int first) {
    immer::flex_vector<Identifier> ids;
    for (int i = 0; i < 4; ++i) {
      ids = ids.push_back(MakeId("n", first + i));
    }
    return ids;
  };

  AdjacencyMap live;
  live = live.set(a, make_vector(0));           // [0, 1, 2, 3]
  live = live.set(b, make_vector(10));          // [10, 11, 12, 13]
  live = live.set(untouched, make_vector(20));  // [20, 21, 22, 23]
  const auto snapshot = live;

  // Append to a's vector.
  live = live.update(a, [](immer::flex_vector<Identifier> ids) { return ids.push_back(MakeId("n", 99)); });
  // Erase the middle element of b's vector.
  live = live.update(b, [](immer::flex_vector<Identifier> ids) { return ids.erase(1); });

  // Snapshot is unchanged.
  ASSERT_NE(snapshot.find(a), nullptr);
  ASSERT_NE(snapshot.find(b), nullptr);
  ASSERT_NE(snapshot.find(untouched), nullptr);
  EXPECT_THAT(ValuesOf(*snapshot.find(a)), ::testing::ElementsAre(0, 1, 2, 3));
  EXPECT_THAT(ValuesOf(*snapshot.find(b)), ::testing::ElementsAre(10, 11, 12, 13));
  EXPECT_THAT(ValuesOf(*snapshot.find(untouched)), ::testing::ElementsAre(20, 21, 22, 23));

  // Live map reflects the changes, keeping the order.
  ASSERT_NE(live.find(a), nullptr);
  ASSERT_NE(live.find(b), nullptr);
  ASSERT_NE(live.find(untouched), nullptr);
  EXPECT_THAT(ValuesOf(*live.find(a)), ::testing::ElementsAre(0, 1, 2, 3, 99));
  EXPECT_THAT(ValuesOf(*live.find(b)), ::testing::ElementsAre(10, 12, 13));
  EXPECT_THAT(ValuesOf(*live.find(untouched)), ::testing::ElementsAre(20, 21, 22, 23));
}

}  // namespace
