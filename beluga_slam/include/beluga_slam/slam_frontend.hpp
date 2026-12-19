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

#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <beluga_estimation/compute/operation.hpp>
#include <beluga_estimation/experimental/point_to_line_scan_matcher.hpp>

namespace beluga_slam {

/// One valid polar beam expressed at the scan's acquisition time.
struct SlamBeam {
  double range_m;
  double bearing_rad;
};

/// Optional independent motion evidence expressed between the named scan times.
struct SlamMotionPrediction {
  beluga_estimation::TimePoint reference_stamp;
  beluga_estimation::TimePoint observed_at;
  beluga_estimation::SE2d reference_T_target;
  std::string source;
};

/// A deskewed LiDAR observation with the extrinsic evaluated at its stamp.
struct SlamScan {
  beluga_estimation::TimePoint stamp;
  std::string sensor_frame;
  std::string body_frame;
  std::optional<beluga_estimation::SE2d> body_T_sensor;
  std::vector<SlamBeam> beams;
  bool deskewed = false;
  std::optional<SlamMotionPrediction> prediction;
};

/// PR1 input operation for one planar LiDAR and a connected SE(2) pose graph.
class SlamFrontend final : public beluga_estimation::BayesianOperation {
 public:
  /// Conditional independent beam noise. An absent bearing deviation omits bearing noise.
  struct RangeModel {
    double range_stddev_m = 0.0;
    std::optional<double> bearing_stddev_rad;
    std::string source;
  };

  struct Configuration {
    std::string sensor_frame;
    std::string body_frame;
    std::string pose_name = "slam_pose";
    beluga_estimation::Matrix3d anchor_covariance = beluga_estimation::Matrix3d::Zero();
    std::optional<RangeModel> noise;
    beluga_estimation::experimental::PointToLineScanMatcherConfiguration matcher;
    std::size_t queue_capacity = 8;
    std::size_t keyframe_capacity = 300;
    std::size_t diagnostic_capacity = 128;
    bool trace_correspondences = false;
    std::size_t loop_candidates = 2;
    std::size_t loop_min_keyframes = 4;
    std::chrono::milliseconds loop_min_elapsed{1000};
    double loop_radius_m = 0.7;
    double loop_heading_rad = 0.35;
    std::chrono::milliseconds max_scan_age{1000};
    double max_prediction_translation_m = 0.30;
    double max_prediction_rotation_rad = 0.15;
    double min_target_spread_m = 0.15;
    double max_translation_stddev_m = 0.20;
    double max_yaw_stddev_rad = 0.15;
  };

  enum class Decision {
    kQueued,
    kInvalidScan,
    kInvalidFrame,
    kScanSize,
    kUndeskewed,
    kDuplicateScan,
    kOutOfOrderScan,
    kQueueFull,
    kExpired,
    kCapacity,
    kAnchor,
    kMatcherRejected,
    kPoorSupport,
    kModelUnavailable,
    kPredictionDisagreement,
    kInvalidCovariance,
    kExcessiveUncertainty,
    kLoopOutsideNeighborhood,
    kLoopTooRecent,
    kLoopRedundant,
    kLoopBudget,
    kComputeBudget,
    kLoopVerificationIncomplete,
    kAmbiguousLoop,
    kGraphFailure,
    kAccepted,
    kSolverBusy,
    kSolverFailed,
    kSolved,
    kOutputStale,
    kPublished,
  };

  /// Frontend continuity state; it does not certify global pose accuracy.
  enum class TrackingState {
    kInitializing,  ///< No sequential match has yet been accepted; the anchor alone is not tracking.
    kTracking,      ///< Tracking was established and loss thresholds are not met; one rejection may be tolerated.
    kLost,          ///< Set on rejection after two consecutive failures or when the reference gap exceeds max_scan_age.
  };

  enum class Role { kInput, kSequential, kLoop, kSolver, kOutput };

  struct Diagnostic {
    static constexpr unsigned schema_version = 2;
    Decision decision;
    Role role;
    beluga_estimation::TimePoint stamp;
    std::optional<beluga_estimation::TimePoint> reference_stamp;
    std::string sensor_frame;
    std::optional<beluga_estimation::SE2d> body_T_sensor;
    std::optional<beluga_estimation::SE2d> reference_body_T_sensor;
    std::optional<beluga_estimation::SE2d> initial_guess;
    std::string prediction_source;
    std::optional<double> prediction_age_s;
    std::string verification_source;
    std::optional<double> verification_age_s;
    std::optional<double> verification_disagreement_m;
    std::optional<double> verification_disagreement_rad;
    std::optional<beluga_estimation::experimental::PlanarScanMatchOutcome> outcome;
    std::optional<beluga_estimation::experimental::PointToLineTermination> termination;
    std::optional<beluga_estimation::experimental::PlanarScanMatchDiagnostics> match;
    std::optional<beluga_estimation::experimental::PointToLineGeometry_<double>> geometry;
    std::optional<beluga_estimation::SE2d> measurement;
    std::optional<beluga_estimation::Matrix3d> covariance;
    std::vector<beluga_estimation::experimental::PointToLineCorrespondence_<double>> correspondences;
    std::size_t revision = 0;
    TrackingState tracking = TrackingState::kInitializing;
    double elapsed_ms = 0.0;
    double verification_ms = 0.0;
    double covariance_ms = 0.0;
    std::optional<double> output_age_s;
  };

  struct Diagnostics {
    std::vector<Diagnostic> records;
    std::size_t dropped_records = 0;
    TrackingState tracking = TrackingState::kInitializing;
  };

  SlamFrontend(std::shared_ptr<beluga_estimation::MiddlewareInterface> middleware, Configuration configuration);
  ~SlamFrontend() override;

  /// Queue an observation from a producer. Graph writes occur only in Execute.
  Decision Submit(SlamScan scan);
  beluga_estimation::Result Execute(beluga_estimation::Context& context, const beluga_estimation::ComputeBudget& budget)
      override;

  /// Drain the bounded trace. Configuration supplies the noise source and thresholds.
  Diagnostics TakeDiagnostics();
  const Configuration& GetConfiguration() const noexcept;

 private:
  friend class SlamPipeline;
  struct GraphState {
    std::size_t revision;
    std::size_t poses;
    beluga_estimation::TimePoint stamp;
  };
  GraphState GetGraphState() const noexcept;
  std::shared_ptr<beluga_estimation::MiddlewareInterface> GetMiddleware() const;
  void RecordPipelineEvent(Role role, Decision decision, double elapsed_ms, std::optional<double> output_age_s);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace beluga_slam
