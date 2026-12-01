<!--
Copyright 2026 Ekumen, Inc.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
-->

# Point-to-line scan matching MVP

The experimental, middleware-independent `PointToLineScanMatcher_<T>` implements
local linearized ICP with five-neighbor PCA reference normals. It is not Censi's
exact PLICP. The public scan contract and deterministic synthetic generator already exist on
`develop`; this change adds dense wall fixtures and matcher diagnostics. No dependency
is added.

```cpp
#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>
#include <beluga_estimation/experimental/scan_match_constraint.hpp>

beluga_estimation::experimental::PointToLineScanMatcher matcher;
auto result = matcher.Match(reference_points, target_points, initial_guess);
// Explicit integration noise, NOT uncertainty estimated by the matcher.
beluga_estimation::Matrix3d covariance = beluga_estimation::Matrix3d::Zero();
covariance.diagonal() << 0.01, 0.01, 0.0025;
auto factor = beluga_estimation::experimental::MakeScanMatchConstraint(
    result, covariance, factor_id, reference_pose_id, target_pose_id);
if (factor) {
  // Caller checks pose availability and uses a stable factor ID to avoid duplicates.
  const auto inserted = network.Add(factor);  // Inspect the returned Result.
}
```

`reference_T_target` maps target points into the reference frame. For body poses
`X_i`, `X_j`, the measurement is `X_i.inverse() * X_j`; the constraint predicts
`X_j = X_i * measurement`. The reference ID conditions the dependent target ID.
Use scan timestamps to select these IDs. This helper constructs a factor; it does
not subscribe to scans, choose variables, or mutate a network.

If poses describe the body but scans describe a sensor, transform both point sets
by `body_T_sensor` before matching, and express the initial guess in body frames.
Scans must already be deskewed. Different sensors require their respective extrinsics.
Covariance describes right perturbations `z * exp([dx, dy, dtheta])` in the target
body frame, with translation in meters and rotation in radians. A covariance
provided in another convention must be transformed by the integrator. The helper
validates finite, symmetric positive-definite covariance; the example numbers are
provisional integration settings, not calibrated uncertainty or a deployment claim.

The matcher rejects insufficient support and unobservable local geometry, including
translation along parallel corridor walls. Iteration exhaustion is nonconvergence.
Convergence also requires the final support and point-to-line RMSE gates. The score
is RMSE in meters; it does not establish pose accuracy or resolve competing modes.
Poor initialization, repeated geometry and moving objects can still yield wrong
accepted poses. No automatic covariance estimation or large-basin search is included.

Configuration defaults have a bounded local-matching evaluation; see below. They
are not calibrated production acceptance or uncertainty settings.
Normal construction is quadratic in reference size; each iteration searches every
reference point for every target point. The default per-scan limit is 4096 points. Point coordinates must be within ±1e6 meters.
Call-local workspace supports concurrent independent calls. Spatial indexing,
robust estimators, broader search and calibrated uncertainty are follow-up work.

Build and test from `/ws` in the development container:

```bash
colcon build --packages-select beluga_estimation beluga_estimation_ros
colcon test --packages-select beluga_estimation beluga_estimation_ros
colcon test-result --verbose
```

Tests use `MakeSyntheticScanPair` with fixed seeds for exact transforms, wraparound,
noise, missing returns, outliers and corridor degeneracy. These are sampled wall
fixtures, not visibility-aware simulated laser scans. Integration tests check actual
DBN insertion, duplicate handling, nonzero sensor extrinsics and factor residuals.

The built `build/beluga_estimation/test/scan_matching/point_to_line_scan_matcher_example`
accepts `PAIR_FILE INITIAL_X INITIAL_Y INITIAL_YAW`, with an explicit initial guess
in meters/radians, and emits JSON. Input is the existing `BELUGA_SCAN_PAIR_V1`
format: `ground_truth x y yaw`, `reference count` and its point rows, then
`target count` and its rows. Ground truth is used only to report errors. Failed
matches still emit a result; malformed files or arguments exit with status 1.
Recorded HQ pilot pairs are external assets, not committed test dependencies.

## Selected local-matching defaults

| Parameter                         | Original    | Selected                   |
| --------------------------------- | ----------- | -------------------------- |
| Translation update tolerance      | 0.01 mm     | 1 mm                       |
| Rotation update tolerance         | 0.00001 rad | 0.0005 rad (0.029 degrees) |
| Minimum supported target fraction | 50%         | 40%                        |

The iteration bound remains 40, correspondence distance 0.5 m and final line RMSE
0.05 m. Input validation, six-correspondence minimum and rank checks are unchanged.
A development-only sweep compared 32 stopping configurations and 27 gate settings.
Doubling iterations did not resolve small correspondence-induced limit cycles;
the selected tolerances did. A 0.25 m gate or 0.02 m RMSE gate rejected useful
matches; a 0.1 m RMSE gate added no benefit at the selected correspondence distance.
Lower support recovered useful matches without new observed false acceptances.

Selection used the already explored HQ segment-00 pairs and 18 fixed-seed synthetic
fixtures, with reference initialization and signed right perturbations
`(±0.2 m, 0, ±0.1 rad)`. All 27 room attempts were accurate and accepted, and all
27 corridor attempts were not accepted, under both original and selected settings.
Accuracy reporting uses strict \<5 cm translation and \<1 degree rotation errors.

| Recorded set                  | Attempts | Original accurate accepted / false accepted | Selected accurate accepted / false accepted |
| ----------------------------- | -------- | ------------------------------------------- | ------------------------------------------- |
| Segment 00, development       | 150      | 124 / 3                                     | 147 / 3                                     |
| Segment 03, frozen validation | 120      | 101 / 6                                     | 110 / 6                                     |

Parameters were frozen before evaluating segment 03: 20 reference indices
`100 + 350*i`, gaps of 10 and 30 scans, and the same three guesses. At the 10-scan
gap, accurate accepted matches improved from 56/60 to 60/60; at 30 scans, from
45/60 to 50/60. Mean update count fell from 8.47 to 4.06. No new false-accepted
attempts appeared, but the six existing false acceptances remain. Odometry
agreement instead gives 89 to 98 accurate accepted attempts and 18 false
acceptances in both configurations; odometry is a cross-check, not ground truth.
TUM scores retain the unverified `ground_truth` / `base_link` frame assumption.
These near-reference experiments do not establish performance from operational
odometry guesses, general acceptance guarantees or statistically independent trials.

Original smoke results and plots remain in the original `beluga_ng` workspace
under `out/point-to-line-mvp/`. The frozen protocol, instrumentation, hashes and
parameter-study artifacts remain there too; they are not part of this migration.
