# beluga_inference

*Note: This package is currently located in the `beluga` directory and is preparing for transition to `beluga_inference`.*

## Overview

`beluga_inference` is an extensible and reusable state estimation, localization, and mapping framework for robotics. Designed as a high-performance, middleware-agnostic C++ library, it formulates estimation problems on mathematical manifolds using a generalized form of the well-known factor graph formalism.

The framework completely decouples probabilistic estimation logic from specific communication middlewares, offering modular abstractions for manifolds, variables, constraints, distributions, and staged computational pipelines.

## Key Features

- **Manifold-Aware State Representation**: Native support for Lie groups and manifolds (including the planar special Euclidean group $\\mathrm{SE}(2)$ and $\\mathbb{R}^n$ Euclidean manifolds via Eigen and Sophus), ensuring mathematically rigorous handling of non-Euclidean state spaces, singularities, and tangent space uncertainties.
- **Dynamic Bayesian Networks (DBNs) & Factor Graphs**: Graph-based probabilistic modeling decoupling state variables from constraints, process dynamics, and measurement factors.
- **Flexible Estimation Algorithms**:
  - **Recursive Filtering Pipeline**: Staged execution architecture supporting initialization, input acquisition, preprocessing, solver update, and result publication stages.
  - **Extended Kalman Filter (EKF)**: On-manifold joint state EKF solver supporting non-linear process and measurement models with tangent-space covariance updates.
  - **Sample-Based / Mixture Distributions**: Dirac mixture distributions and sample representations suitable for particle filtering techniques.
  - **Scan Matching**: Experimental planar scan-to-scan matching contracts for 2D LiDAR scans.
- **Middleware-Agnostic Architecture**: Decouples estimation algorithms from transport layers through abstract middleware interfaces (`MiddlewareInterface`, `ClockInterface`, `ParametersInterface`, `TransformInterface`, `MessagePipe`).
- **High-Performance C++ Primitives**: Modern C++ architecture leveraging `Eigen`, `Sophus`, `range-v3`, and monadic error handling via `Result<T>`.

## Main Modules

### `core`

Provides the foundational abstractions and data structures for probabilistic estimation:

- **Foundational Concepts**: Abstract definitions for `Manifold`, `Variable`, `Constraint`, `Estimate`, `Distribution`, and `Identifiable`.
- **Dynamic Bayesian Network (DBN)**: `Network` representing variables and factor constraints, `NetworkVisitor` for graph traversal, and `EstimateStore` for managing state history.
- **On-Manifold Operations**: `OnManifoldEstimate`, `TangentDistribution`, and `LocallyNormalConstraint` for local tangent-space approximations.

### `manifolds`

Implements manifold geometry and Lie group operations:

- **`SE2Manifold`**: Special Euclidean group $\\mathrm{SE}(2)$ for planar robot poses (position $x, y$ and yaw $\\theta$).
- **`EuclideanManifold`**: Standard Euclidean vector spaces $\\mathbb{R}^n$.
- **`ProductManifold`**: Cartesian products of arbitrary manifolds (e.g., compounding pose, linear velocity, and sensor bias manifolds into a joint state space).

### `variables`

Typed state variables bound to manifolds:

- **`SE2Variable`**: Robot pose variables living on $\\mathrm{SE}(2)$.
- **`EuclideanVariable`**: Vector state variables (e.g., velocity, acceleration, sensor biases) living in $\\mathbb{R}^n$.

### `distributions`

Probability distributions defined over manifolds and their tangent spaces:

- **`NormalDistribution`**: Multivariate Gaussian distribution in vector spaces.
- **`SE2NormalDistribution` & `SE2TangentDistribution`**: Concentrated Gaussian distributions on $\\mathrm{SE}(2)$ tangent spaces.
- **`DiracMixtureDistribution`**: Discrete weighted sample mixtures representing empirical probability distributions.

### `constraints`

Probabilistic constraints and factors linking variables across time or observations:

- **Kinematic Constraints**: `SE2PoseKinematicConstraint`, `SE2VelocityKinematicConstraint`, `SE2ConstantVelocityKinematicConstraint`.
- **Priors & Likelihoods**: `NormalPriorConstraint`, `NormalLikelihoodConstraint`, `SE2NormalPosePriorConstraint`, `SE2NormalPoseLikelihoodConstraint`.
- **Sensor Constraints**: `IMUStepConstraint` for integrating inertial measurements.

### `compute`

Execution engines and estimation algorithms:

- **`RecursiveFilter`**: Configurable execution loop running staged operations (`init`, `input`, `preprocess`, `solver`, `output`).
- **Solvers**:
  - `EKF`: Extended Kalman Filter solver operating on product manifolds.
  - `SE2PoseGraphOptimizer`: Ceres-based batch optimization of connected SE(2) pose graphs.
- **Operations**:
  - `IMUProbe` & `OdomProbe`: Ingest raw sensor messages and produce constraint factors.
  - `Odometry`: Odometry motion models.
  - `SE2PoseBroadcaster`: Publishes estimated $\\mathrm{SE}(2)$ poses.
  - `VariablePriorInitializer`: Bootstraps initial state variables from prior constraints.
- **Budget & Cancellation**: `ComputeBudget` ensuring real-time execution boundaries with cooperative cancellation tokens.

The pose-graph optimizer selects all `SE2Variable`s with names in `tracked.variables`.
Only `SE2NormalPoseConstraint` and `SE2NormalPosePriorConstraint` factors incident
on the selected poses are supported; connections to excluded variables are errors.
At least one `SE2NormalPosePriorConstraint` with a finite, symmetric positive
definite covariance is required to anchor the connected graph. All priors remain
probabilistic; no pose is fixed. An initial prior can be created with
`VariablePriorInitializer`, as with the EKF. Reactivating the same filter retains
its graph and reuses the variables seeded by the initializer. Choose the prior's
translational and angular uncertainties to reflect the reference and application:
a map cell or voxel size may inform the translation scale, but is not a universal
minimum uncertainty.
`estimate.name` defaults to `main` and `max_iterations` defaults to 100. Graph and
estimate-store access must be serialized by the caller.
For a standalone SLAM filter, configure a dedicated pose variable name such as
`slam_pose` and a distinct estimate name. The SLAM frontend owns that pose
namespace: it creates keyframes and accepted relative-pose and prior factors in
that filter's context, and no unsupported filter or sensor factor may be
incident on those variables. Other estimation pipelines should use different
variable and estimate names.
If a candidate loop was added and then rejected, its owner must remove the
constraint from the DBN before retrying; the optimizer does not validate loops.
Two `RecursiveFilter` instances do not share a context automatically.

`covariance.algorithm` accepts `sparse_qr` (default) and `dense_svd`.
`covariance.max_poses` limits the joint covariance allocation and defaults to
300; exceeding the limit is a terminal error. Both algorithms currently
publish a full dense covariance, so this limit does not guarantee real-time
execution. In a
`RecursiveFilter` configured with this solver, set `output.only_after_solve`
to `true` to suppress outputs when an iteration cannot produce a new estimate.
The default remains `false` for compatibility with other recursive pipelines;
that mode is not suitable for SLAM publication because it can re-publish the
last estimate after a solver failure. SLAM output must additionally check the
solved graph revision and acquisition timestamp rather than treating a retained
estimate as a fresh update.
Numerical solve and covariance failures return `kBusy` and preserve the previous
estimate. `GetLastFailure()` reports the most recent error from the Ceres backend
until a successful publication or a new initialization. Failures before the backend
is called do not update it. Finalization clears warm-start poses without changing
published estimates, but retains diagnostics for inspection until the next
initialization. Invalid configuration and unsupported graph structure remain
terminal failures.

The published covariance is a local joint right-tangent approximation, including
cross-correlations and uncertainty in the reference. Ceres is a local solver and
supplies no global-optimality certificate. A lower objective does not
validate loop associations, sensor calibration, or trajectory safety. Cancellation
and deadlines are cooperative; Ceres covariance computation cannot be interrupted
internally, so its result is discarded if the budget expires before publication.
The internal Ceres engine operates on pose and factor data without accessing the
DBN or estimate store; the optimizer operation handles graph selection,
initialization and publication. This separation does not make those stores
thread-safe.

### `middleware`

Abstract communication interfaces:

- **Interfaces**: `MiddlewareInterface`, `ClockInterface`, `LoggerInterface`, `ParametersInterface`, `TopicsInterface`, `TransformInterface`, `RateInterface`.
- **Communication Primitives**: `MessagePipe`, `Subscriber`, `Publisher`, and `SE2Connector`.

### `msg`

Middleware-agnostic internal message data structures:

- `Header`: Timestamp and sequence metadata.
- `IMU`: Inertial measurement data.
- `Odometry`: Odometric position and velocity data.

### `common`

Core utility libraries:

- **`Result<T>`**: Monadic error handling using expected types and rich error descriptors.
- **`Registry<T>`**: Dynamic type and factory registry for runtime-configurable plugins and operations.
- **`TimeAwareBuffer`**: Chronological message buffering and time-synchronized querying.
- **`Ranges` & `Views`**: Functional range operations powered by `range-v3`.
- **Algebra Utilities**: Numerical utilities for interpolation, projection, and linear algebra.

### `experimental`

- **`PlanarScanMatcher`**: Scan-to-scan matching interfaces for planar range scans.

## Dependencies

- **Linear Algebra & Lie Groups**: `Eigen3`, `Sophus`, `Ceres`
- **Ranges & Concurrency**: `range-v3`, `libconcurrentqueue`, `libexpected`
- **Formatting**: `fmt`
