# Technical Specification: Enable clang-tidy on beluga_estimation for Jazzy (BEL-19)

## 1. Overview & Context

This specification defines the exact remediation plan to resolve all static analysis (`clang-tidy-18`) violations in `beluga_estimation` when enabled for ROS 2 Jazzy in `tools/run-clang-tidy.sh` (PR [#625](https://github.com/Ekumen-OS/beluga/pull/625)).

### Alignment with BEL-18 Precedent
In [BEL-18](mention://issue/01a236a5-ab7b-70b4-b621-ed950007f3d5), static analysis fixes were implemented for `beluga_estimation_ros` under the following architectural decisions:
1. **Zero Rule Relaxation:** Fix issues directly in code without modifying repository-wide `.clang-tidy` rules (`WarningsAsErrors: '*'`), maintaining consistency with core packages (`beluga`, `beluga_amcl`, `beluga_ros`).
2. **Preserve Mathematical & Physical Notation:** In domain-specific kinematics, state estimation, and sensor transforms, preserve standard mathematical notation (such as Jacobians $J$, rotation matrices $R$, covariances $S_{ww}$) using targeted `// NOLINTNEXTLINE(readability-identifier-naming)` annotations.
3. **Canonical Header Guards:** Replace all `#pragma once` occurrences with repository-standard `#ifndef ... #define ... #endif` guards.

---

## 2. CI Failure Audit & Quantitative Analysis

From GitHub Actions CI Run [#48688393692](https://github.com/Ekumen-OS/beluga/actions/runs/48688393692) (Job [#149657442120](https://github.com/Ekumen-OS/beluga/actions/runs/48688393692/job/149657442120)), a total of **10,953 error lines** were generated across translation units, resolving to **2,143 unique violation locations** spanning **166 files** in `beluga_estimation`.

### Violation Distribution by Check
| Check Name | Unique Violations | Total Occurrences | Category |
|---|---|---|---|
| `misc-const-correctness` | 926 | 1,124 | Const-correctness on local variables |
| `modernize-use-nodiscard` | 295 | 2,282 | Missing `[[nodiscard]]` on getters / query methods |
| `readability-identifier-naming` | 244 | 3,554 | Template parameters, class trailing underscores, math notation |
| `readability-uppercase-literal-suffix` | 223 | 240 | Lowercase literal suffixes (`0u`, `0.5f` -> `0U`, `0.5F`) |
| `llvm-header-guard` | 109 | 1,453 | Headers using `#pragma once` without `#ifndef` macro guards |
| `bugprone-unchecked-optional-access` | 108 | 271 | Unchecked `*opt` or `opt->` accesses on `std::optional` |
| `google-readability-avoid-underscore-in-googletest-name` | 50 | 50 | Underscores in GoogleTest test suite or test case names |
| `google-default-arguments` | 26 | 186 | Default arguments declared on virtual or override methods |
| `google-explicit-constructor` | 20 | 1,000 | Single-argument constructors in `algebra.hpp` missing `explicit` |
| `google-build-using-namespace` | 18 | 18 | `using namespace ...` in global/file scope within tests |
| `modernize-avoid-c-arrays` | 15 | 122 | C-style arrays in tests and SFINAE traits |
| `performance-unnecessary-copy-initialization` | 15 | 15 | Unnecessary copies of const references |
| `modernize-use-auto` | 14 | 18 | Explicit redundant types instead of `auto` |
| `misc-unused-parameters` | 12 | 85 | Unused parameters in virtual overrides / callbacks |
| `modernize-use-emplace` | 10 | 10 | `push_back` instead of `emplace_back` |
| `performance-enum-size` | 7 | 111 | Enums missing small explicit base type (e.g. `: std::uint8_t`) |
| `performance-inefficient-vector-operation` | 7 | 7 | Vector push loops without prior `.reserve()` |
| `clang-diagnostic-error` | 6 | 6 | Non-constexpr `std::log()` inside `constexpr` variable declaration |
| `misc-unused-using-decls` | 5 | 5 | Redundant unused using-declarations |
| `bugprone-reserved-identifier` | 4 | 4 | Global scope `using ::testing::_;` |
| `modernize-pass-by-value` | 4 | 4 | Pass const reference and copy instead of value + move |
| `modernize-concat-nested-namespaces` | 3 | 111 | Nested namespaces `namespace A { namespace B {` |
| `readability-redundant-member-init` | 3 | 180 | Redundant default constructor calls in member init list |
| `readability-use-anyofallof` | 2 | 5 | Hand-rolled loops replaceable with `std::any_of`/`std::all_of` |
| `google-readability-todo` | 2 | 7 | TODO comments missing username format |
| `readability-avoid-nested-conditional-operator` | 2 | 2 | Nested ternary operators |
| `readability-convert-member-functions-to-static` | 2 | 2 | Member functions that do not access `this` |
| `readability-make-member-function-const` | 2 | 2 | Member functions that do not mutate member state |
| `bugprone-exception-escape` | 2 | 8 | Exception escape from noexcept destructor/move op |
| `misc-no-recursion` | 1 | 60 | Recursive function in `network.cpp` |
| `modernize-use-override` | 1 | 4 | Missing `override` specifier |
| `readability-else-after-return` | 1 | 3 | Redundant `else` after `return` |
| `bugprone-use-after-move` | 1 | 1 | Use after move in test |
| `performance-for-range-copy` | 1 | 1 | Range-for loop copying elements by value |
| `readability-isolate-declaration` | 1 | 1 | Multiple variable declarations on one line |
| `readability-implicit-bool-conversion` | 1 | 1 | Pointer-to-bool implicit conversion |

---

## 3. Detailed Architectural & Remediation Strategy

### 3.1 Category A: Header Guard Standardization (`llvm-header-guard`)
- **Problem:** All 89 production headers in `beluga_estimation/include/` and 21 test headers in `beluga_estimation/test/` rely solely on `#pragma once`.
- **Standard Format:**
  For file `beluga_estimation/include/beluga_estimation/<path>/<name>.hpp`:
  ```cpp
  #ifndef BELUGA_ESTIMATION_<PATH>_<NAME>_HPP
  #define BELUGA_ESTIMATION_<PATH>_<NAME>_HPP

  // header content ...

  #endif  // BELUGA_ESTIMATION_<PATH>_<NAME>_HPP
  ```
- **Test Headers:**
  For headers inside `beluga_estimation/test/` (e.g. `test/common/test_data_plugins.hpp`), conform to BEL-18 by applying the guard with exception tag:
  ```cpp
  #ifndef BELUGA_ESTIMATION_TEST_<PATH>_<NAME>_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
  #define BELUGA_ESTIMATION_TEST_<PATH>_<NAME>_HPP  // NOLINT(llvm-header-guard,-warnings-as-errors)
  ...
  #endif  // BELUGA_ESTIMATION_TEST_<PATH>_<NAME>_HPP
  ```

### 3.2 Category B: Identifier Naming Remediation (`readability-identifier-naming`)
The 3,554 naming error occurrences divide into four distinct architectural groups:

1. **Template Parameters in `algebra.hpp` (~2,600 occurrences across translation units):**
   - **Root Cause:** `template <typename Scalar_, int Options_>` in `beluga_estimation/include/beluga_estimation/common/algebra.hpp` uses trailing underscores on template parameters, violating `TemplateParameterCase: CamelCase`.
   - **User Guidance & Resolution:** In accordance with explicit user instructions on BEL-19, do not rename `Scalar_` and `Options_` to `Scalar` and `Options`. Retain the existing template parameter names (`Scalar_` and `Options_`) to preserve established Eigen and Sophus conventions. To satisfy clang-tidy without modifying the codebase's mathematical/library conventions or altering repository-wide `.clang-tidy` rules, apply `// NOLINTNEXTLINE(readability-identifier-naming)` directly above each of the 26 `template <typename Scalar_, ...>` declarations in `algebra.hpp`.

2. **Core Architectural Template Base Classes with Trailing Underscores (683 occurrences):**
   - **Root Cause:** In Beluga estimation, templated classes use the naming convention `Something_<T>` (e.g., `Distribution_<T>`, `Manifold_<T>`, `Constraint_<T>`, `Variable_<T>`, `Estimate_<T>`), with an alias for double: `using Something = Something_<DefaultScalar>;`. Clang-tidy flags trailing underscores under `ClassCase: CamelCase`.
   - **Resolution:** Retain the project's established type architecture (explicitly confirmed by user on BEL-19) and add `// NOLINTNEXTLINE(readability-identifier-naming)` above the 51 class declarations in headers.
   - *Alternative Note:* If the team prefers a repository-wide exception, `.clang-tidy` can specify `readability-identifier-naming.ClassIgnoredRegexp: '.*_$'`. In accordance with Andres Brumovsky's guidance ("try not to relax or exclude too much"), the default implementation will apply targeted `// NOLINTNEXTLINE(readability-identifier-naming)` on class declarations.

3. **Standard Library Polyfills in `std_future.hpp` (162 occurrences):**
   - **Root Cause:** Classes `mdspan`, `stop_source`, `stop_token` in `beluga_estimation::std_future` deliberately use standard library lower_case naming.
   - **Resolution:** Apply `// NOLINTNEXTLINE(readability-identifier-naming)` above each polyfill class definition.

4. **Mathematical & Physics Coordinate Frame Notations (249 occurrences):**
   - **Root Cause:** Jacobians `J`, relative Jacobians `Jr`, coordinate transforms `X_BS`, rotation matrices `R_BS`, means `Mw_IS_S`, and covariance blocks `Sww_IS_S` in `imu_probe.hpp` and kinematic constraints are flagged under `VariableCase: lower_case`.
   - **Resolution:** In strict accordance with the BEL-18 precedent, preserve standard mathematical notation and apply `// NOLINTNEXTLINE(readability-identifier-naming)` above each variable definition.

### 3.3 Category C: Default Arguments on Virtual / Override Methods (`google-default-arguments`)
- **Problem:** Virtual functions in `Manifold_`, `Constraint_`, and derived classes declare default arguments (e.g., `jacobian = std::nullopt`, `hessian = std::nullopt`). Default arguments on virtual functions are statically bound at compile time based on the pointer type, which is error-prone.
- **Resolution (Non-Virtual Interface / Forwarding Overloads):**
  1. In abstract base classes (e.g. `Manifold_`), remove default argument values from pure virtual methods:
     ```cpp
     // Pure virtual interface without default arguments
     virtual void Plus(
         std_future::span<const T> lhs,
         std_future::span<const T> rhs,
         std_future::span<T> result,
         std::optional<std_future::mdspan<T, 2>> jacobian,
         std::optional<std_future::mdspan<T, 2>> hessian) const = 0;

     // Convenience non-virtual forwarding overloads
     void Plus(
         std_future::span<const T> lhs,
         std_future::span<const T> rhs,
         std_future::span<T> result) const {
       Plus(lhs, rhs, result, std::nullopt, std::nullopt);
     }

     void Plus(
         std_future::span<const T> lhs,
         std_future::span<const T> rhs,
         std_future::span<T> result,
         std::optional<std_future::mdspan<T, 2>> jacobian) const {
       Plus(lhs, rhs, result, jacobian, std::nullopt);
     }
     ```
  2. In all derived classes (e.g. `ProductManifold_`, `SE2Manifold_`, `EuclideanManifold_`, and constraint classes), remove the default arguments from `override` signatures.

### 3.4 Category D: Explicit Constructors (`google-explicit-constructor`)
- **Problem:** All 20 instances occur in `include/beluga_estimation/common/algebra.hpp`, where single-argument conversion constructors in `Map` and `Ref` wrappers lack `explicit`.
- **Resolution:** Add `explicit` to all single-argument constructors in `algebra.hpp`.

### 3.5 Category E: Const-Correctness & Modern Attributes
1. **`misc-const-correctness` (926 issues):**
   - Add `const` to local variables that are never mutated after initialization (e.g., `const auto`, `const double`).
2. **`modernize-use-nodiscard` (295 issues):**
   - Add `[[nodiscard]]` to all value-returning accessor, query, and factory methods across `include/beluga_estimation/`.
3. **`readability-uppercase-literal-suffix` (223 issues):**
   - Standardize literal suffixes: `0u` -> `0U`, `1u` -> `1U`, `0.5f` -> `0.5F`.
4. **`performance-enum-size` (7 issues):**
   - Add `: std::uint8_t` to scoped enums with small value sets:
     - `beluga_estimation::Code : std::uint8_t` in `common/error.hpp`
     - `beluga_estimation::MatrixStyle : std::uint8_t` in `common/format.hpp`
     - `beluga_estimation::MatchScope : std::uint8_t` in `core/estimate_store.hpp`
     - `beluga_estimation::PlanarScanMatchOutcome : std::uint8_t` in `experimental/planar_scan_matcher.hpp`
     - `beluga_estimation::LogLevel : std::uint8_t` in `middleware/logger_interface.hpp`
     - `beluga_estimation::ParameterType : std::uint8_t` in `middleware/parameter_value.hpp`
     - `SyntheticScene : std::uint8_t` in `synthetic_scan_pair.hpp`

### 3.6 Category F: GoogleTest and Unit Test Remediation
1. **`clang-diagnostic-error` in Constraints Tests (6 issues):**
   - In `se2_normal_pose_constraint_test.cpp`, `se2_normal_pose_likelihood_constraint_test.cpp`, and `se2_normal_pose_prior_constraint_test.cpp`:
     ```cpp
     // Change from constexpr (std::log is not constexpr in C++17):
     // constexpr double kLog2Pi = std::log(2.0 * M_PI);
     // To const:
     const double kLog2Pi = std::log(2.0 * M_PI);
     const double kNormalizationConstant = -0.5 * 3.0 * kLog2Pi;
     ```
2. **`google-readability-avoid-underscore-in-googletest-name` (50 issues):**
   - Remove underscores from test names in `odometry_motion_model_test.cpp` and `imu_step_constraint_test.cpp`:
     - `TEST(OdometryMotionModelTest, Initialize_CapturesSubscriberCallback)` -> `TEST(OdometryMotionModelTest, InitializeCapturesSubscriberCallback)`
     - `TEST(ImuConstraint2_Test, ...)` -> `TEST(ImuConstraint2Test, ...)`
3. **`google-build-using-namespace` (18 issues):**
   - Remove `using namespace beluga_estimation;` at global file scope in tests. Replace with qualified calls or local using-declarations within test fixtures/bodies.
4. **`bugprone-unchecked-optional-access` (108 issues):**
   - Replace unchecked `*opt` and `opt->` with `opt.value()` in tests and verified blocks (e.g., in `slice_test.cpp` and `product_manifold.hpp`).
5. **`modernize-avoid-c-arrays` in Tests (15 issues):**
   - Replace `double sample[N];` with `std::array<double, N> sample;`.
   - In `std_future.hpp:106`, mark SFINAE unbounded array `U (*)[]` with `// NOLINTNEXTLINE(modernize-avoid-c-arrays)`.
6. **`bugprone-reserved-identifier` (4 issues):**
   - Remove global-scope `using ::testing::_;`. Use `::testing::_` inside test expressions or scope inside test bodies.

---

## 4. Implementation Stages & Task Breakdown

The implementer (`SDD-Implementer`) should execute changes in 4 cohesive stages to maintain stability and facilitate clean commits:

### Stage 1: Header Guards & Fundamental Types
- Convert all 89 production headers and 21 test headers from `#pragma once` to `#ifndef` macro guards.
- Retain template parameter names `Scalar_` and `Options_` in `include/beluga_estimation/common/algebra.hpp` and annotate the 26 template declarations with `// NOLINTNEXTLINE(readability-identifier-naming)`.
- Add `explicit` to single-argument constructors in `algebra.hpp`.
- Add `: std::uint8_t` to the 7 scoped enums.
- Add `// NOLINTNEXTLINE(readability-identifier-naming)` to the 3 polyfill classes in `std_future.hpp`.

### Stage 2: Manifolds, Constraints & Virtual Method Signatures
- Remove default arguments from pure virtual and override methods in `Manifold_`, `ProductManifold_`, `SE2Manifold_`, `EuclideanManifold_`, and constraint classes.
- Introduce non-virtual forwarding overloads in base classes.
- Add `// NOLINTNEXTLINE(readability-identifier-naming)` on templated `Something_<T>` base class declarations.
- Annotate mathematical Jacobian and frame variables with `// NOLINTNEXTLINE(readability-identifier-naming)`.

### Stage 3: Const-Correctness, Modern C++ Attributes & Optional Access
- Annotate value-returning member functions with `[[nodiscard]]`.
- Modernize literal suffixes to uppercase (`0U`, `0.5F`).
- Add `const` to local variables flagged by `misc-const-correctness`.
- Replace unchecked optional accesses (`*opt`) with `.value()` in `product_manifold.hpp` and tests.
- Modernize loops (`.reserve()` on vectors, `std::all_of`).

### Stage 4: Test Suite Remediation & Clang-Tidy Clean Run
- Fix `constexpr` initialization in constraint tests (`kLog2Pi`).
- Eliminate underscores from GoogleTest test case and suite names.
- Remove file-scope `using namespace` directives and `using ::testing::_;`.
- Replace C arrays with `std::array` in tests.
- Run verification script: `./tools/run-clang-tidy.sh`.

---

## 5. Verification & Testing Strategy

1. **Static Analysis Execution:**
   Execute static analysis via the repository script in a ROS 2 Jazzy environment:
   ```bash
   ./tools/run-clang-tidy.sh
   ```
   **Acceptance Criterion:** Static analysis for `beluga_estimation` must complete with **0 errors and 0 warnings** under `WarningsAsErrors: '*'`.

2. **Unit Test Verification:**
   Ensure all existing unit tests in `beluga_estimation` continue to build and pass without regressions:
   ```bash
   colcon test --packages-select beluga_estimation --event-handlers=console_direct+
   colcon test-result --all --verbose
   ```

3. **Git Hygiene & Developer Certificate of Origin (DCO):**
   All commits must include DCO sign-offs (`git commit -s`) conforming to the repository standard.

---

### 📦 SDD Handoff Package
- **Spec Path:** `.sdd/specs/spec-BEL-19.md`
- **Branch:** `jtlorente/01a26300-e074-7895-a858-3ddbae29eecd`
- **Target Branch:** `LaBruma/fix-clang-tidy-beluga-estimation-pkg`
- **Issue Key:** `BEL-19`
