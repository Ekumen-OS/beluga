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

#include <beluga_slam/slam_frontend.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <utility>

#include <beluga_estimation/common/probability.hpp>
#include <beluga_estimation/constraints/se2_normal_pose_prior_constraint.hpp>
#include <beluga_estimation/experimental/scan_match_constraint.hpp>
#include <beluga_estimation/variables/se2_variable.hpp>

#include "insert_pose_then_factor.hpp"
#include "slam_scan_covariance.hpp"

namespace beluga_slam {
using namespace beluga_estimation;

namespace {

using Clock = std::chrono::steady_clock;
using Decision = SlamFrontend::Decision;
using Role = SlamFrontend::Role;
using TrackingState = SlamFrontend::TrackingState;
using Match = experimental::PointToLineScanMatch_<double>;
using Outcome = experimental::PlanarScanMatchOutcome;
using Accepted = experimental::AcceptedScanMeasurement;

double Milliseconds(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

bool Positive(double value) {
  return std::isfinite(value) && value > 0.0;
}

double Seconds(TimePoint::duration duration) {
  return std::chrono::duration<double>(duration).count();
}

struct Keyframe {
  SlamScan scan;
  std::vector<Vector2d> points;
  SE2d chain_pose;
};

struct LoopMatch {
  std::size_t reference_index;
  Accepted measurement;
  SlamFrontend::Diagnostic diagnostic;
};

}  // namespace

struct SlamFrontend::Impl {
  Impl(std::shared_ptr<MiddlewareInterface> middleware, Configuration config)
      : middleware(std::move(middleware)), config(std::move(config)), matcher(this->config.matcher) {
    BELUGA_ESTIMATION_DEMAND(
        this->middleware && !this->config.sensor_frame.empty() && !this->config.body_frame.empty() &&
            !this->config.pose_name.empty(),
        "SLAM needs middleware, frames and a pose name");
    BELUGA_ESTIMATION_DEMAND(
        this->config.anchor_covariance.allFinite() && IsCovarianceMatrix(this->config.anchor_covariance),
        "SLAM needs an explicit SPD anchor covariance");
    BELUGA_ESTIMATION_DEMAND(
        this->config.queue_capacity > 0 && this->config.diagnostic_capacity > 0 &&
            this->config.keyframe_capacity >= 2 && this->config.max_scan_age.count() > 0 &&
            this->config.loop_min_keyframes >= 3 && this->config.loop_min_elapsed.count() > 0 &&
            Positive(this->config.loop_radius_m) && Positive(this->config.loop_heading_rad) &&
            Positive(this->config.min_target_spread_m) && Positive(this->config.max_translation_stddev_m) &&
            Positive(this->config.max_yaw_stddev_rad) && Positive(this->config.max_prediction_translation_m) &&
            Positive(this->config.max_prediction_rotation_rad),
        "Invalid SLAM frontend limits");
    keyframes.reserve(this->config.keyframe_capacity);
  }

  Diagnostic Event(Role role, Decision decision, const SlamScan& scan) const {
    Diagnostic event{};
    event.role = role;
    event.decision = decision;
    event.stamp = scan.stamp;
    event.sensor_frame = scan.sensor_frame;
    if (scan.body_T_sensor && scan.body_T_sensor->matrix().allFinite()) {
      event.body_T_sensor = scan.body_T_sensor;
    }
    return event;
  }

  void RecordLocked(Diagnostic event) {
    if (trace.size() == config.diagnostic_capacity) {
      trace.pop_front();
      ++dropped_records;
    }
    trace.push_back(std::move(event));
  }

  void Record(Diagnostic event) {
    event.revision = revision;
    event.tracking = tracking;
    const std::lock_guard<std::mutex> lock(mutex);
    reported_tracking = tracking;
    RecordLocked(std::move(event));
  }

  Decision ValidateScan(const SlamScan& scan) const {
    if (scan.sensor_frame != config.sensor_frame || scan.body_frame != config.body_frame || !scan.body_T_sensor ||
        !IsValidSE2(*scan.body_T_sensor)) {
      return Decision::kInvalidFrame;
    }
    if (scan.beams.size() < 6 || scan.beams.size() > config.matcher.max_points) {
      return Decision::kScanSize;
    }
    if (!scan.deskewed) {
      return Decision::kUndeskewed;
    }
    if (scan.prediction && !IsValidSE2(scan.prediction->reference_T_target)) {
      return Decision::kInvalidScan;
    }
    return std::all_of(
               scan.beams.begin(), scan.beams.end(),
               [](const auto& beam) {
                 return Positive(beam.range_m) && beam.range_m <= 1e6 && std::isfinite(beam.bearing_rad);
               })
               ? Decision::kQueued
               : Decision::kInvalidScan;
  }

  Identifier PoseId(TimePoint stamp) const { return {config.pose_name, stamp}; }

  Identifier EdgeId(Role role, TimePoint reference, TimePoint target) const {
    const auto count = reference.time_since_epoch().count();
    return {config.pose_name + (role == Role::kLoop ? ".loop." : ".relative.") + std::to_string(count), target};
  }

  Result AddKeyframe(Context& context, Keyframe frame, std::shared_ptr<const Constraint> factor) {
    auto& dbn = context.dbn;
    const auto id = PoseId(frame.scan.stamp);
    if (dbn.GetVariable(id) || dbn.GetConstraint(factor->Id())) {
      return Err("SLAM pose or factor identifier already exists");
    }
    auto variable = std::make_shared<SE2Variable>(id);
    auto inserted = detail::InsertPoseThenFactor(dbn, variable, [&dbn, &factor] { return dbn.Add(std::move(factor)); });
    if (!inserted) {
      return inserted;
    }
    // Storage is reserved before any DBN changes and keyframe moves do not allocate.
    keyframes.push_back(std::move(frame));
    ++revision;
    return Ok();
  }

  Match Align(
      const Keyframe& reference,
      const Keyframe& target,
      const SE2d& guess,
      const experimental::PointToLineScanMatcher& algorithm) const {
    return algorithm.MatchWithDiagnostics(reference.points, target.points, guess);
  }

  Diagnostic MatchEvent(
      Role role,
      const Keyframe& reference,
      const Keyframe& target,
      const SE2d& guess,
      const Match& match,
      const char* source,
      Clock::time_point started) const {
    auto event = Event(role, Decision::kMatcherRejected, target.scan);
    event.reference_stamp = reference.scan.stamp;
    event.reference_body_T_sensor = reference.scan.body_T_sensor;
    event.initial_guess = guess;
    event.prediction_source = source;
    event.prediction_age_s = Seconds(target.scan.stamp - reference.scan.stamp);
    event.outcome = match.match.outcome;
    event.termination = match.termination;
    event.match = match.match.diagnostics;
    event.geometry = match.geometry;
    event.measurement = match.match.reference_T_target;
    if (config.trace_correspondences) {
      event.correspondences = match.correspondences;
    }
    event.elapsed_ms = Milliseconds(started);
    return event;
  }

  bool HasSupport(const Match& match) const {
    const auto& geometry = match.geometry;
    const auto count = match.match.diagnostics.correspondence_count.value_or(0);
    return geometry && geometry->unique_reference_count >= (count + 1) / 2 &&
           geometry->target_spread_m >= config.min_target_spread_m;
  }

  std::optional<Accepted>
  Admit(const Keyframe& reference, const Keyframe& target, const Match& match, Diagnostic& event) const {
    if (match.match.outcome != Outcome::kConverged) {
      return std::nullopt;
    }
    if (!HasSupport(match)) {
      event.decision = Decision::kPoorSupport;
      return std::nullopt;
    }
    const auto& prediction = target.scan.prediction;
    if (prediction && prediction->reference_stamp == reference.scan.stamp &&
        prediction->observed_at >= reference.scan.stamp && prediction->observed_at <= target.scan.stamp &&
        target.scan.stamp - prediction->observed_at <= config.max_scan_age &&
        IsValidSE2(prediction->reference_T_target) && !prediction->source.empty()) {
      const SE2d difference = prediction->reference_T_target.inverse() * *match.match.reference_T_target;
      event.verification_source = prediction->source;
      event.verification_age_s = Seconds(target.scan.stamp - prediction->observed_at);
      event.verification_disagreement_m = difference.translation().norm();
      event.verification_disagreement_rad = std::abs(difference.so2().log());
      if (*event.verification_disagreement_m > config.max_prediction_translation_m ||
          *event.verification_disagreement_rad > config.max_prediction_rotation_rad) {
        event.decision = Decision::kPredictionDisagreement;
        return std::nullopt;
      }
    }
    if (!config.noise || !Positive(config.noise->range_stddev_m) || config.noise->source.empty() ||
        (config.noise->bearing_stddev_rad && !Positive(*config.noise->bearing_stddev_rad))) {
      event.decision = Decision::kModelUnavailable;
      return std::nullopt;
    }
    const auto started = Clock::now();
    event.covariance =
        detail::ScanMeasurementCovariance(reference.scan, target.scan, target.points, match, *config.noise);
    event.covariance_ms = Milliseconds(started);
    event.elapsed_ms += event.covariance_ms;
    if (!event.covariance) {
      event.decision = Decision::kInvalidCovariance;
      return std::nullopt;
    }
    const auto variance = event.covariance->diagonal();
    if (std::sqrt(variance.head<2>().maxCoeff()) > config.max_translation_stddev_m ||
        std::sqrt(variance.z()) > config.max_yaw_stddev_rad) {
      event.decision = Decision::kExcessiveUncertainty;
      return std::nullopt;
    }
    event.decision = Decision::kAccepted;
    return Accepted{*match.match.reference_T_target, *event.covariance};
  }

  std::optional<Vector3d> Extrapolate(TimePoint target, TimePoint::duration max_gap, double max_scale) const {
    if (keyframes.size() < 2) {
      return std::nullopt;
    }
    const auto& prior = keyframes[keyframes.size() - 2];
    const auto& latest = keyframes.back();
    const auto previous_dt = latest.scan.stamp - prior.scan.stamp;
    const auto next_dt = target - latest.scan.stamp;
    if (previous_dt <= TimePoint::duration::zero() || previous_dt > config.max_scan_age || next_dt > max_gap) {
      return std::nullopt;
    }
    const auto scale = std::min(max_scale, Seconds(next_dt) / Seconds(previous_dt));
    return scale * (prior.chain_pose.inverse() * latest.chain_pose).log();
  }

  std::pair<SE2d, const char*> SequentialGuess(TimePoint target) const {
    if (const auto step = Extrapolate(target, config.max_scan_age, 2.0);
        step && step->head<2>().norm() <= config.matcher.max_correspondence_distance && std::abs(step->z()) <= 0.35) {
      return {SE2d::exp(*step), "lidar_constant_motion"};
    }
    return {SE2d{}, "identity"};
  }

  Result CheckBudget(const ComputeBudget& budget) const {
    if (budget.GetDeadline()) {
      return budget.Check(middleware->GetClockInterface()->Now());
    }
    return budget.Check({});
  }

  bool VerifyLoop(
      const Keyframe& reference,
      const Keyframe& target,
      const SE2d& guess,
      const Match& center,
      const experimental::PointToLineScanMatcher& loop_matcher,
      const ComputeBudget& budget,
      Diagnostic& event) const {
    const SE2d disagreement = guess.inverse() * *center.match.reference_T_target;
    if (event.verification_source.empty()) {
      event.verification_source = "lidar_chain";
      event.verification_disagreement_m = disagreement.translation().norm();
      event.verification_disagreement_rad = std::abs(disagreement.so2().log());
    }
    if (disagreement.translation().norm() > config.loop_radius_m ||
        std::abs(disagreement.so2().log()) > config.loop_heading_rad) {
      event.decision = Decision::kAmbiguousLoop;
      return false;
    }

    const auto start = Clock::now();
    const Vector3d weak_direction = center.geometry->eigenvectors.col(0);
    Vector3d probe = 0.16 * weak_direction;
    probe.z() /= center.geometry->rotation_scale_m;
    for (double sign : {-1.0, 1.0}) {
      if (!CheckBudget(budget)) {
        event.decision = Decision::kLoopBudget;
        break;
      }
      const auto alternative =
          Align(reference, target, *center.match.reference_T_target * SE2d::exp(sign * probe), loop_matcher);
      if (alternative.match.outcome != Outcome::kConverged || !HasSupport(alternative) ||
          *alternative.match.diagnostics.inlier_fraction < 0.8 * *center.match.diagnostics.inlier_fraction) {
        event.decision = Decision::kLoopVerificationIncomplete;
        break;
      }
      const SE2d difference = center.match.reference_T_target->inverse() * *alternative.match.reference_T_target;
      if (difference.translation().norm() > 0.07 || std::abs(difference.so2().log()) > 0.07 ||
          *alternative.match.diagnostics.score > *center.match.diagnostics.score + 0.01) {
        event.decision = Decision::kAmbiguousLoop;
        break;
      }
    }
    event.verification_ms = Milliseconds(start);
    event.elapsed_ms += event.verification_ms;
    return event.decision == Decision::kAccepted;
  }

  Result AddLoop(Context& context, const ComputeBudget& budget) {
    if (config.loop_candidates == 0 || keyframes.size() < config.loop_min_keyframes) {
      return Ok();
    }
    const auto& target = keyframes.back();
    std::vector<std::pair<double, std::size_t>> candidates;
    for (std::size_t index = 0; index + config.loop_min_keyframes <= keyframes.size(); ++index) {
      const auto& reference = keyframes[index];
      if (target.scan.stamp - reference.scan.stamp < config.loop_min_elapsed) {
        auto event = Event(Role::kLoop, Decision::kLoopTooRecent, target.scan);
        event.reference_stamp = reference.scan.stamp;
        Record(std::move(event));
        continue;
      }
      const SE2d guess = reference.chain_pose.inverse() * target.chain_pose;
      const double distance = guess.translation().norm();
      if (distance <= config.loop_radius_m && std::abs(guess.so2().log()) <= config.loop_heading_rad) {
        candidates.emplace_back(distance, index);
      } else {
        auto event = Event(Role::kLoop, Decision::kLoopOutsideNeighborhood, target.scan);
        event.reference_stamp = reference.scan.stamp;
        Record(std::move(event));
      }
    }
    if (candidates.empty()) {
      return Ok();
    }
    std::sort(candidates.begin(), candidates.end());
    auto loop_config = config.matcher;
    loop_config.min_inlier_fraction = std::max(0.55, loop_config.min_inlier_fraction);
    loop_config.max_rmse *= 0.75;
    const experimental::PointToLineScanMatcher loop_matcher(loop_config);

    std::vector<LoopMatch> viable;
    for (std::size_t rank = 0; rank < candidates.size(); ++rank) {
      const auto index = candidates[rank].second;
      const auto& reference = keyframes[index];
      if (rank >= config.loop_candidates || !CheckBudget(budget)) {
        auto event = Event(Role::kLoop, Decision::kLoopBudget, target.scan);
        event.reference_stamp = reference.scan.stamp;
        Record(std::move(event));
        continue;
      }
      const SE2d guess = reference.chain_pose.inverse() * target.chain_pose;
      const auto started = Clock::now();
      const auto match = Align(reference, target, guess, loop_matcher);
      auto event = MatchEvent(Role::kLoop, reference, target, guess, match, "lidar_chain", started);
      if (auto accepted = Admit(reference, target, match, event);
          accepted && VerifyLoop(reference, target, guess, match, loop_matcher, budget, event)) {
        viable.push_back({index, *accepted, std::move(event)});
      } else {
        Record(std::move(event));
      }
    }
    if (viable.empty()) {
      return Ok();
    }
    auto best = std::min_element(viable.begin(), viable.end(), [](const auto& a, const auto& b) {
      return *a.diagnostic.match->score < *b.diagnostic.match->score;
    });
    const SE2d best_pose = keyframes[best->reference_index].chain_pose * best->measurement.reference_T_target;
    const bool ambiguous = std::any_of(viable.begin(), viable.end(), [&](const auto& candidate) {
      const SE2d difference = best_pose.inverse() * keyframes[candidate.reference_index].chain_pose *
                              candidate.measurement.reference_T_target;
      return (*candidate.diagnostic.match->score - *best->diagnostic.match->score <= 0.01) &&
             (difference.translation().norm() > 0.07 || std::abs(difference.so2().log()) > 0.07);
    });
    for (auto it = viable.begin(); it != viable.end(); ++it) {
      if (ambiguous || it != best) {
        it->diagnostic.decision = ambiguous ? Decision::kAmbiguousLoop : Decision::kLoopRedundant;
        Record(std::move(it->diagnostic));
      }
    }
    if (ambiguous) {
      return Ok();
    }
    if (!CheckBudget(budget)) {
      best->diagnostic.decision = Decision::kLoopBudget;
      Record(std::move(best->diagnostic));
      return Ok();
    }

    const auto reference_stamp = keyframes[best->reference_index].scan.stamp;
    const auto factor_id = EdgeId(Role::kLoop, reference_stamp, target.scan.stamp);
    auto factor = experimental::MakeScanMatchConstraint(
        best->measurement, factor_id, PoseId(reference_stamp), PoseId(target.scan.stamp));
    auto result = factor ? context.dbn.Add(*factor) : Err(CollectError(factor));
    if (!result) {
      best->diagnostic.decision = Decision::kGraphFailure;
    } else {
      ++revision;
    }
    Record(std::move(best->diagnostic));
    return result;
  }

  Result Process(Context& context, const ComputeBudget& budget, SlamScan scan) {
    Keyframe target{std::move(scan), {}, SE2d{}};
    target.points.reserve(target.scan.beams.size());
    for (const auto& beam : target.scan.beams) {
      const Vector2d point{beam.range_m * std::cos(beam.bearing_rad), beam.range_m * std::sin(beam.bearing_rad)};
      const Vector2d in_body = *target.scan.body_T_sensor * point;
      if (!in_body.allFinite() || in_body.cwiseAbs().maxCoeff() > 1e6) {
        Record(Event(Role::kInput, Decision::kInvalidScan, target.scan));
        return Err(Error::kBusy);
      }
      target.points.push_back(in_body);
    }
    if (auto remaining = CheckBudget(budget); !remaining) {
      Record(Event(Role::kInput, Decision::kComputeBudget, target.scan));
      return remaining;
    }
    const auto stamp = target.scan.stamp;
    if (keyframes.empty()) {
      auto event = Event(Role::kInput, Decision::kAnchor, target.scan);
      // A new SLAM frontend must own the entire pose track.
      if (context.dbn.GetLatestVariable(config.pose_name)) {
        event.decision = Decision::kGraphFailure;
        Record(std::move(event));
        return Err("SLAM pose track already exists");
      }
      auto factor = std::make_shared<SE2NormalPosePriorConstraint>(
          Identifier{config.pose_name + ".anchor", stamp}, PoseId(stamp),
          SE2NormalDistribution(SE2d{}, config.anchor_covariance));
      auto result = AddKeyframe(context, std::move(target), std::move(factor));
      if (!result) {
        event.decision = Decision::kGraphFailure;
      }
      Record(std::move(event));
      return result;
    }

    const auto& reference = keyframes.back();
    const auto [guess, source] = SequentialGuess(stamp);
    const auto started = Clock::now();
    const auto match = Align(reference, target, guess, matcher);
    auto event = MatchEvent(Role::kSequential, reference, target, guess, match, source, started);
    event.output_age_s = Seconds(middleware->GetClockInterface()->Now() - reference.scan.stamp);
    if (auto remaining = CheckBudget(budget); !remaining) {
      event.decision = Decision::kComputeBudget;
      Record(std::move(event));
      return remaining;
    }
    const auto accepted = Admit(reference, target, match, event);
    if (!accepted) {
      if (++sequential_rejections >= 2 || stamp - reference.scan.stamp > config.max_scan_age) {
        tracking = TrackingState::kLost;
      }
      Record(std::move(event));
      return Err(Error::kBusy);
    }
    if (auto remaining = CheckBudget(budget); !remaining) {
      event.decision = Decision::kComputeBudget;
      Record(std::move(event));
      return remaining;
    }
    const auto reference_stamp = reference.scan.stamp;
    if (!context.dbn.GetVariable(PoseId(reference_stamp))) {
      event.decision = Decision::kGraphFailure;
      Record(std::move(event));
      return Err("SLAM reference pose is missing");
    }
    target.chain_pose = reference.chain_pose * accepted->reference_T_target;
    auto factor = experimental::MakeScanMatchConstraint(
        *accepted, EdgeId(Role::kSequential, reference_stamp, stamp), PoseId(reference_stamp), PoseId(stamp));
    auto result = factor ? AddKeyframe(context, std::move(target), *factor) : Err(CollectError(factor));
    if (!result) {
      event.decision = Decision::kGraphFailure;
    } else {
      sequential_rejections = 0;
      tracking = TrackingState::kTracking;
    }
    Record(std::move(event));
    return result ? AddLoop(context, budget) : std::move(result);
  }

  std::shared_ptr<MiddlewareInterface> middleware;
  const Configuration config;
  experimental::PointToLineScanMatcher matcher;
  std::mutex mutex;
  std::deque<SlamScan> queue;
  std::optional<TimePoint> last_submitted;
  std::deque<Diagnostic> trace;
  std::size_t dropped_records = 0;
  TrackingState reported_tracking = TrackingState::kInitializing;
  // Only the serialized pipeline accesses the keyframe store and revisions.
  std::vector<Keyframe> keyframes;
  TrackingState tracking = TrackingState::kInitializing;
  std::size_t sequential_rejections = 0;
  std::size_t revision = 0;
};

SlamFrontend::SlamFrontend(std::shared_ptr<MiddlewareInterface> middleware, Configuration configuration)
    : impl_(std::make_unique<Impl>(std::move(middleware), std::move(configuration))) {}

SlamFrontend::~SlamFrontend() = default;

SlamFrontend::Decision SlamFrontend::Submit(SlamScan scan) {
  auto decision = impl_->ValidateScan(scan);
  const std::lock_guard<std::mutex> lock(impl_->mutex);
  if (decision == Decision::kQueued) {
    if (impl_->last_submitted && scan.stamp <= *impl_->last_submitted) {
      decision = scan.stamp == *impl_->last_submitted ? Decision::kDuplicateScan : Decision::kOutOfOrderScan;
    } else if (impl_->queue.size() >= impl_->config.queue_capacity) {
      decision = Decision::kQueueFull;
    }
  }
  if (decision != Decision::kQueued) {
    auto event = impl_->Event(Role::kInput, decision, scan);
    event.tracking = impl_->reported_tracking;
    impl_->RecordLocked(std::move(event));
    return decision;
  }
  const auto stamp = scan.stamp;
  impl_->queue.push_back(std::move(scan));
  impl_->last_submitted = stamp;
  return decision;
}

Result SlamFrontend::Execute(Context& context, const ComputeBudget& budget) {
  auto remaining = impl_->CheckBudget(budget);
  if (!remaining) {
    return remaining;
  }
  std::optional<SlamScan> scan;
  {
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->queue.empty()) {
      scan = std::move(impl_->queue.front());
      impl_->queue.pop_front();
    }
  }
  if (scan) {
    const auto age = impl_->middleware->GetClockInterface()->Now() - scan->stamp;
    if (age < TimePoint::duration::zero() || age > impl_->config.max_scan_age) {
      auto event = impl_->Event(Role::kInput, Decision::kExpired, *scan);
      event.output_age_s = Seconds(age);
      impl_->Record(std::move(event));
    } else if (impl_->keyframes.size() >= impl_->config.keyframe_capacity) {
      auto event = impl_->Event(Role::kInput, Decision::kCapacity, *scan);
      event.output_age_s = Seconds(impl_->middleware->GetClockInterface()->Now() - impl_->keyframes.back().scan.stamp);
      impl_->Record(std::move(event));
    } else {
      auto result = impl_->Process(context, budget, std::move(*scan));
      if (result || result.error() != Error::kBusy) {
        return result;
      }
    }
  }
  return Err(Error::kBusy);
}

SlamFrontend::Diagnostics SlamFrontend::TakeDiagnostics() {
  Diagnostics result;
  const std::lock_guard<std::mutex> lock(impl_->mutex);
  result.records.reserve(impl_->trace.size());
  while (!impl_->trace.empty()) {
    result.records.push_back(std::move(impl_->trace.front()));
    impl_->trace.pop_front();
  }
  result.dropped_records = std::exchange(impl_->dropped_records, 0);
  result.tracking = impl_->reported_tracking;
  return result;
}

const SlamFrontend::Configuration& SlamFrontend::GetConfiguration() const noexcept {
  return impl_->config;
}

SlamFrontend::GraphState SlamFrontend::GetGraphState() const noexcept {
  return {
      impl_->revision, impl_->keyframes.size(),
      impl_->keyframes.empty() ? TimePoint{} : impl_->keyframes.back().scan.stamp};
}

std::shared_ptr<MiddlewareInterface> SlamFrontend::GetMiddleware() const {
  return impl_->middleware;
}

void SlamFrontend::RecordPipelineEvent(
    Role role,
    Decision decision,
    double elapsed_ms,
    std::optional<double> output_age_s) {
  auto event = impl_->Event(role, decision, impl_->keyframes.back().scan);
  event.elapsed_ms = elapsed_ms;
  event.output_age_s = output_age_s;
  impl_->Record(std::move(event));
}

}  // namespace beluga_slam
