# Technical Specification: Fix CI Failure for Lyrical ROS Support in beluga_estimation

## 1. Overview & Root Cause Analysis

### 1.1 Context
In PR #645 (`LaBruma/lyrical-support-for-develop`), support is being introduced to build and test `beluga_estimation` and `beluga_estimation_ros` under the ROS Lyrical distribution (Ubuntu 26.04 / GCC 15 toolchain). While tests pass locally under earlier environments (e.g., ROS Jazzy on Ubuntu 24.04 with GCC 14), remote CI fails in the `build-test (lyrical)` job during CTest execution in step 8 (`./src/beluga/tools/build-and-test.sh`).

### 1.2 Root Cause Analysis
Investigation of the remote CI failure logs (`https://github.com/Ekumen-OS/beluga/actions/runs/50952317746/job/157615511413`) reveals that the failure is **not** a race condition or timing issue. Exactly 8 unit tests in `beluga_estimation` abort with a C++ standard library assertion failure:

```text
The following tests FAILED:
	470 - ExtendedKalmanFilterTest.MixedManifoldBootstrapFromSinglePriors (Subprocess aborted)
	471 - ExtendedKalmanFilterTest.MixedManifoldBootstrapFromMultiplePriors (Subprocess aborted)
	472 - ExtendedKalmanFilterTest.MixedManifoldPredictThenUpdate (Subprocess aborted)
	473 - ExtendedKalmanFilterTest.MixedManifoldPredictThenPartialUpdate (Subprocess aborted)
	474 - ExtendedKalmanFilterTest.MixedManifoldPredictThenUpdateRepeatedly (Subprocess aborted)
	774 - MockEstimateTest.CanInstantiateMock (Subprocess aborted)
	835 - GenericTangentDistribution.MarginalizeEmptyReturnsNull (Subprocess aborted)
	869 - DiracMixtureDynamicTest.MarginalizeEmptyReturnsNullptr (Subprocess aborted)
```

In every case, the process aborts at:
```text
/usr/include/c++/15/bits/unique_ptr.h:455: 
typename std::add_lvalue_reference<_Tp>::type std::unique_ptr<_Tp, _Dp>::operator*() const 
Assertion 'get() != pointer()' failed.
```

In GCC 15's libstdc++, standard library assertions (`_GLIBCXX_ASSERTIONS`) are enabled by default. In `<bits/unique_ptr.h>`, `std::unique_ptr::operator*()` and `operator->()` assert `get() != pointer()` before dereferencing.

In `beluga_estimation/include/beluga_estimation/common/views.hpp`, `beluga_estimation::view<T>` and `single_pass_view<T>` are defined as direct type aliases:
```cpp
template <typename T>
using view = ranges::any_view<T, ranges::category::random_access | ranges::category::sized>;

template <typename T>
using single_pass_view = ranges::any_view<T, ranges::category::input>;
```

In `range-v3`, `ranges::any_view`'s default constructor defaults its internal PIMPL unique pointer (`pimpl_`) to `nullptr`. When a default-constructed `any_view` is queried or iterated:
- Calling `.empty()` or `ranges::empty(v)` calls `.begin() == .end()`, which executes `pimpl_->begin_cursor()`.
- Calling `.size()` or `ranges::size(v)` executes `pimpl_->size()`.
- Range-based `for` loop calls `begin()`.

Because `pimpl_` is `nullptr`, `unique_ptr::operator*()` aborts on GCC 15.

This manifests in the 8 failing tests as follows:
1. **Tests 470–474 (`ExtendedKalmanFilterTest` bootstrap from priors)**:
   In `beluga_estimation/include/beluga_estimation/compute/operations/solvers/ekf.hpp` (lines 683, 692), bootstrap calls:
   ```cpp
   prior_constraint->CalcMean({}, to_view(prior_mean_block));
   prior_constraint->CalcCovariance({}, to_view(prior_covariance_block));
   ```
   Passing `{}` instantiates a default-constructed `view<std_future::span<const T>>`. Prior constraints (such as `NormalPriorConstraint_::CalcMean` and `SE2NormalPosePriorConstraint_::CalcMean`) assert:
   ```cpp
   BELUGA_ESTIMATION_ASSERT(conditioning_variables.size() == 0);
   // or
   BELUGA_ESTIMATION_ASSERT(conditioning_variables.empty());
   ```
   Calling `.size()` or `.empty()` dereferences the null `pimpl_`, aborting the process.
2. **Test 774 (`MockEstimateTest.CanInstantiateMock`)**:
   `mock.GetVariables()` returns `view<std::shared_ptr<const Variable_<double>>>{}`. Line 48 calls `EXPECT_TRUE(vars.empty())`. Calling `.empty()` dereferences the null `pimpl_`.
3. **Test 835 (`GenericTangentDistribution.MarginalizeEmptyReturnsNull`)**:
   Calls `dist.Marginalize(view<const contiguous_slice>{})`. `DoMarginalize` calls `disjoint(dims)`, which calls `if (slices.size() > 1)`. Calling `.size()` dereferences the null `pimpl_`.
4. **Test 869 (`DiracMixtureDynamicTest.MarginalizeEmptyReturnsNullptr`)**:
   Calls `dist.Marginalize(view<const contiguous_slice>{})`. `DoMarginalize` calls `disjoint(dims)`, which calls `slices.size() > 1` on the null `pimpl_`.

### 1.3 Architectural Goal & Design Philosophy
Following **A Philosophy of Software Design (Define Errors Out of Existence & Deep Modules)**:
Rather than adding manual null/empty guards or ad-hoc workarounds across multiple tests and call sites, we eliminate the invalid state at the abstraction root. A view type must model a valid empty collection when default-constructed.

We refine `beluga_estimation::view<T>` and `single_pass_view<T>` so their default constructors initialize with `ranges::views::empty<T>`. This ensures:
- Default-constructed views have `.size() == 0`, `.empty() == true`, and `.begin() == .end()`.
- No null pointer dereference occurs when querying or iterating empty views.
- The change is minimal, surgical, and contained strictly within `beluga_estimation`.

---

## 2. File Structure Changes

| File Path | Action | Description |
|---|---|---|
| `beluga_estimation/include/beluga_estimation/common/views.hpp` | Modify | Redefine `view<T>` and `single_pass_view<T>` as classes deriving from `ranges::any_view` with default constructors initialized to `ranges::views::empty<T>`. Include `<range/v3/view/empty.hpp>`. |
| `beluga_estimation/test/common/views_test.cpp` | Modify | Add unit tests verifying default-constructed `view<T>` and `single_pass_view<T>` behave as valid empty ranges (`size() == 0`, `empty() == true`, iterable). |

No other files require modification.

---

## 3. Interfaces & Signatures

### 3.1 `beluga_estimation/include/beluga_estimation/common/views.hpp`

Include `<range/v3/view/empty.hpp>`:
```cpp
#include <range/v3/view/empty.hpp>
```

Replace the alias definitions:
```cpp
/**
 * @brief Type-erased, random access, sized view.
 *
 * This is the primary view type used throughout Beluga for generic collections.
 * It supports random access and size queries, making it suitable for algorithms
 * that need indexed access or parallelization.
 *
 * A default-constructed view represents a valid empty range with size 0.
 */
template <typename T>
class view : public ranges::any_view<T, ranges::category::random_access | ranges::category::sized> {
  using Base = ranges::any_view<T, ranges::category::random_access | ranges::category::sized>;

 public:
  /// @brief Default constructor creating a valid, empty view.
  view() : Base(ranges::views::empty<T>) {}

  /// @brief Inherit all constructors from Base (ranges::any_view).
  using Base::Base;

  /// @brief Copy and move constructors.
  view(const view&) = default;
  view(view&&) noexcept = default;

  /// @brief Allow construction from Base.
  view(const Base& other) : Base(other) {}
  view(Base&& other) noexcept : Base(std::move(other)) {}

  /// @brief Copy and move assignment.
  view& operator=(const view&) = default;
  view& operator=(view&&) noexcept = default;

  /// @brief Assignment from Base.
  view& operator=(const Base& other) {
    Base::operator=(other);
    return *this;
  }
  view& operator=(Base&& other) noexcept {
    Base::operator=(std::move(other));
    return *this;
  }

  /// @brief Assignment from arbitrary compatible range.
  template <typename Rng, std::enable_if_t<!std::is_same_v<std::decay_t<Rng>, view> && !std::is_same_v<std::decay_t<Rng>, Base>, int> = 0>
  view& operator=(Rng&& rng) {
    Base::operator=(std::forward<Rng>(rng));
    return *this;
  }
};

/**
 * @brief Type-erased, forward-only view.
 *
 * Use this for single-pass iteration where random access is not needed.
 * More efficient than `view` for sequential-only algorithms.
 *
 * A default-constructed single_pass_view represents a valid empty range with size 0.
 */
template <typename T>
class single_pass_view : public ranges::any_view<T, ranges::category::input> {
  using Base = ranges::any_view<T, ranges::category::input>;

 public:
  /// @brief Default constructor creating a valid, empty single-pass view.
  single_pass_view() : Base(ranges::views::empty<T>) {}

  /// @brief Inherit all constructors from Base (ranges::any_view).
  using Base::Base;

  /// @brief Copy and move constructors.
  single_pass_view(const single_pass_view&) = default;
  single_pass_view(single_pass_view&&) noexcept = default;

  /// @brief Allow construction from Base.
  single_pass_view(const Base& other) : Base(other) {}
  single_pass_view(Base&& other) noexcept : Base(std::move(other)) {}

  /// @brief Copy and move assignment.
  single_pass_view& operator=(const single_pass_view&) = default;
  single_pass_view& operator=(single_pass_view&&) noexcept = default;

  /// @brief Assignment from Base.
  single_pass_view& operator=(const Base& other) {
    Base::operator=(other);
    return *this;
  }
  single_pass_view& operator=(Base&& other) noexcept {
    Base::operator=(std::move(other));
    return *this;
  }

  /// @brief Assignment from arbitrary compatible range.
  template <typename Rng, std::enable_if_t<!std::is_same_v<std::decay_t<Rng>, single_pass_view> && !std::is_same_v<std::decay_t<Rng>, Base>, int> = 0>
  single_pass_view& operator=(Rng&& rng) {
    Base::operator=(std::forward<Rng>(rng));
    return *this;
  }
};
```

---

## 4. Edge Cases & Safety Invariants

1. **Default Construction Invariant**:
   For any type `T`, `beluga_estimation::view<T>{}` and `beluga_estimation::single_pass_view<T>{}`:
   - `v.empty()` MUST return `true`.
   - `ranges::empty(v)` MUST return `true`.
   - `v.size()` MUST return `0`.
   - `ranges::size(v)` MUST return `0`.
   - `v.begin() == v.end()` MUST be `true`.
   - A range-for loop over `v` MUST execute 0 times and terminate cleanly without accessing uninitialized pointers.
2. **Implicit Value-Initialization via `{}`**:
   Passing `{}` as an argument to a function expecting `view<T>` or `single_pass_view<T>` (such as `prior_constraint->CalcMean({}, ...)` or `CalcResidual({}, ...)`) MUST invoke the default constructor and construct a safe empty view.
3. **Copy and Move Semantics**:
   Copying or moving a `view<T>` or `single_pass_view<T>` preserves the underlying range state and satisfies standard value-type semantics.
4. **Const and Span Value Types**:
   Works identically for value types, pointer types, and span types such as `view<const contiguous_slice>`, `view<std_future::span<const double>>`, and `view<std::shared_ptr<const Variable_<double>>>`.

---

## 5. Testing Strategy

### 5.1 New Automated Unit Tests (`beluga_estimation/test/common/views_test.cpp`)
Add a new test suite `DefaultConstructedView`:
1. `DefaultConstructedViewIsEmpty`:
   - Construct `beluga_estimation::view<int> v;`.
   - Assert `EXPECT_TRUE(v.empty())`.
   - Assert `EXPECT_EQ(v.size(), 0U)`.
   - Assert `EXPECT_EQ(ranges::size(v), 0U)`.
   - Assert `EXPECT_TRUE(v.begin() == v.end())`.
   - Iterate with `for (auto x : v) { FAIL(); }`.
2. `DefaultConstructedViewOfSpans`:
   - Construct `beluga_estimation::view<beluga_estimation::std_future::span<const double>> v;`.
   - Assert `EXPECT_TRUE(v.empty())`.
   - Assert `EXPECT_EQ(v.size(), 0U)`.
3. `DefaultConstructedSinglePassView`:
   - Construct `beluga_estimation::single_pass_view<int> spv;`.
   - Assert `EXPECT_TRUE(spv.empty())`.
   - Iterate with `for (auto x : spv) { FAIL(); }`.

### 5.2 Verification of Existing Regressions
Verify that all 8 tests that previously aborted under GCC 15 pass:
1. `ExtendedKalmanFilterTest.MixedManifoldBootstrapFromSinglePriors`
2. `ExtendedKalmanFilterTest.MixedManifoldBootstrapFromMultiplePriors`
3. `ExtendedKalmanFilterTest.MixedManifoldPredictThenUpdate`
4. `ExtendedKalmanFilterTest.MixedManifoldPredictThenPartialUpdate`
5. `ExtendedKalmanFilterTest.MixedManifoldPredictThenUpdateRepeatedly`
6. `MockEstimateTest.CanInstantiateMock`
7. `GenericTangentDistribution.MarginalizeEmptyReturnsNull`
8. `DiracMixtureDynamicTest.MarginalizeEmptyReturnsNullptr`

---

### 📦 SDD Handoff Package
- **Spec Path:** `.sdd/specs/spec-BEL-20.md`
- **Branch:** `jtlorente/01a29dab-76ce-703b-8ed2-4cb9e8bdf0d3`
- **Target Branch:** `LaBruma/lyrical-support-for-develop`
- **Issue Key:** `BEL-20`
