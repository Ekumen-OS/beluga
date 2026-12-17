# Synthetic pose-graph fixtures

These fixtures describe two synthetic SE(2) trajectories for solver tests.
They do not contain scans or demonstrate scan overlap or observability.

| Trajectory | Poses | Sequential factors | Loop factors |
| --- | ---: | ---: | --- |
| `closed_room` | 18 | 17 | 1: 1 to 17 |
| `corridor_loop` | 18 | 17 | 2: 0 to 16, 1 to 17 |

Each pose CSV contains timestamps at 0.25 s intervals, ground-truth poses and
drifted odometry poses. Both trajectories use the same systematic odometry
drift: a 1.5% scale bias on each translation increment and an accumulated
0.002 rad yaw bias per step. These are biases, not samples of Gaussian noise.

Sequential factors are relative transforms between consecutive drifted
odometry poses. Loop factors are synthetic relative transforms between the
indicated ground-truth poses, without additional sampled noise. Measurements
use `source^-1 * target`, with angles normalized to `[-pi, pi]`.

The factor covariances are diagonal in the right tangent space, ordered
`(x, y, yaw)`:

| Factor | Variances `(m^2, m^2, rad^2)` | Standard deviations `(m, m, rad)` |
| --- | --- | --- |
| Sequential | `(0.0004, 0.0004, 0.000025)` | `(0.02, 0.02, 0.005)` |
| Loop | `(0.0009, 0.0009, 0.0001)` | `(0.03, 0.03, 0.01)` |
| Initial pose prior (test only) | `(0.01, 0.01, 0.01)` | `(0.1, 0.1, 0.1)` |

These covariances are assumed weights, not calibrated sensor uncertainties
or evidence that noise was sampled from those distributions. The CSVs do not
contain a trajectory covariance: the optimizer estimates a joint covariance
over all 18 poses, including cross-correlations. This local approximation
depends on the factor model and does not validate loop associations. The tests
add a probabilistic prior at the identity to the first pose; it is not part of
the frozen CSVs. Ground truth is used only to construct synthetic loop
measurements and evaluate estimates, not to initialize the solver.

The false-loop test separately adds a first-to-last measurement with a 3 m
translation error and diagonal covariance `(0.0001, 0.0001, 0.0001)`; this
factor is not part of the frozen CSVs.
