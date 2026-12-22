#include "hope_planner_cpp/adaptive_flight_commit.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hope_planner_cpp {

AdaptiveFlightCommit::AdaptiveFlightCommit(
    AdaptiveCommitConfig config, CommitPredictionConfig prediction)
    : config_(std::move(config)), prediction_(std::move(prediction)),
      estimator_(prediction_.observed_physics, prediction_.estimator,
                 prediction_.spin_estimator), spin_(prediction_.spin_estimator) {
  const auto nonnegative = [](double v) { return std::isfinite(v) && v >= 0.0; };
  const auto valid_physics = [](const BallPhysics& p) {
    const auto unit = [](double v) { return std::isfinite(v) && v >= 0.0 && v <= 1.0; };
    return p.gravity.allFinite() && std::isfinite(p.drag_k) && p.drag_k >= 0.0 &&
        std::isfinite(p.radius) && p.radius > 0.0 && unit(p.restitution_h) &&
        unit(p.restitution_v) && unit(p.table_tangential_gain);
  };
  if (!nonnegative(config_.policy_lead_s) || config_.policy_lead_s == 0.0 ||
      !nonnegative(config_.transport_budget_s) ||
      !nonnegative(config_.solve_budget_s) || !nonnegative(config_.policy_tick_s) ||
      !nonnegative(config_.max_sample_age_s) || config_.max_sample_age_s == 0.0 ||
      !nonnegative(config_.evaluation_period_s) || config_.evaluation_period_s == 0.0 ||
      !nonnegative(config_.stream_period_s) || !nonnegative(config_.stream_floor_s) ||
      !std::isfinite(prediction_.planner.x_hit) ||
      !valid_physics(prediction_.observed_physics) || !valid_physics(prediction_.future_physics))
    throw std::invalid_argument("invalid deadline flight commit configuration");
  // Validate both physics models before entering the noexcept callback path.
  const BatchPhysicsEstimator validate_future(prediction_.future_physics,
      prediction_.estimator, prediction_.spin_estimator);
  const FutureContactPredictor validate_predictor(prediction_.future_physics,
      prediction_.planner, prediction_.table, prediction_.future_contact);
  // The receiver gets a clean segment, not the contact history. Its ordinary
  // free-flight readiness must therefore admit the same exported sample span.
  if (prediction_.estimator.single_flight_only &&
      prediction_.estimator.post_bounce_min_span_s > 0.0 &&
      prediction_.estimator.post_bounce_min_span_s < prediction_.estimator.min_span_s)
    throw std::invalid_argument("clean contact packet needs matching receiver fit span");
}

void AdaptiveFlightCommit::reset() noexcept {
  estimator_.reset();
  spin_.reset();
  have_latest_ = false;
  have_saved_ = false;
  deadline_s_ = std::numeric_limits<double>::infinity();
  last_evaluation_s_ = last_pushed_s_ = -std::numeric_limits<double>::infinity();
  streaming_ = stream_finished_ = false;
  next_stream_s_ = std::numeric_limits<double>::infinity();
  saved_strike_s_ = std::numeric_limits<double>::quiet_NaN();
  sender_bounce_s_ = std::numeric_limits<double>::quiet_NaN();
}

void AdaptiveFlightCommit::set_x_hit(double x_hit) noexcept {
  if (std::isfinite(x_hit) && x_hit != prediction_.planner.x_hit) {
    prediction_.planner.x_hit = x_hit;
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  }
}

void AdaptiveFlightCommit::finish(
    double now_s, const char* reason, TrajectorySnapshot& output) noexcept {
  output = saved_;
  output.one_shot.commit_source_time_s =
      std::max(output.one_shot.net_cross_source_time_s, now_s);
  output.commit_reason = reason;
  if (config_.stream_period_s > 0.0) {
    // Keep the estimator and its contact history: the same flight is fitted on.
    streaming_ = true;
    next_stream_s_ = now_s + config_.stream_period_s;
    return;
  }
  reset();
}

bool AdaptiveFlightCommit::poll(double now_s, TrajectorySnapshot& output) noexcept {
  if (!have_latest_ || !std::isfinite(now_s) || now_s < deadline_s_) return false;
  // The final solve includes exposures received since the last preview tick.
  return evaluate(now_s, true, output);
}

bool AdaptiveFlightCommit::consider(
    const TrajectorySnapshot& candidate, double now_s,
    TrajectorySnapshot& output) noexcept {
  if (!candidate.latest_sample() || !std::isfinite(now_s)) return false;
  latest_ = candidate;
  have_latest_ = true;
  if (std::isfinite(candidate.sender_bounce_source_time_s) &&
      candidate.sender_bounce_source_time_s != sender_bounce_s_) {
    // A served ball: its bounce on the sender's half is not this flight's one
    // contact. Start the fit again from the samples after it, so that the
    // bounce on our half is still recognised when it comes.
    sender_bounce_s_ = candidate.sender_bounce_source_time_s;
    estimator_.reset();
    spin_.reset();
    have_saved_ = false;
    deadline_s_ = std::numeric_limits<double>::infinity();
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
    last_pushed_s_ = sender_bounce_s_ + prediction_.estimator.post_bounce_exclusion_s;
  }
  // Keep contact/segment bookkeeping across preview ticks; feed EVERY original
  // exposure, not only the last frame of each 10 ms evaluation interval.
  for (std::size_t i = 0; i < candidate.sample_count; ++i) {
    const auto& sample = candidate.samples[i];
    if (sample.source_time_s <= last_pushed_s_) continue;
    if (prediction_.estimator.max_sample_gap_s > 0.0 &&
        sample.source_time_s - last_pushed_s_ > prediction_.estimator.max_sample_gap_s) {
      have_saved_ = false;
      spin_.reset();
      last_evaluation_s_ = -std::numeric_limits<double>::infinity();
    }
    estimator_.push(sample);
    spin_.push(sample);
    last_pushed_s_ = sample.source_time_s;
  }
  // The flight after the bounce on our half is fitted with the spin that bounce
  // gave the ball (own_bounce_spin.hpp); a reset of the estimator forgets it.
  if (candidate.carried_spin.valid && candidate.carried_spin.own_bounce)
    estimator_.set_spin_after_contact(candidate.carried_spin.omega_rad_s);
  return evaluate(now_s, now_s >= deadline_s_, output);
}

bool AdaptiveFlightCommit::evaluate(
    double now_s, bool force, TrajectorySnapshot& output) noexcept {
  const double source = latest_.latest_sample()->source_time_s;
  if (source > last_evaluation_s_ &&
      (force || source - last_evaluation_s_ + 1e-9 >= config_.evaluation_period_s)) {
    last_evaluation_s_ = source;
    const BallState state = estimator_.estimate();
    const FutureContactPredictor predictor(prediction_.future_physics,
        prediction_.planner, prediction_.table, prediction_.future_contact);
    const StrikeTarget strike = predictor.predict(state, prediction_.planner.x_hit,
                                                  spin_.estimate(), latest_.carried_spin);
    // post_bounce_prior: before the commit such an estimate is what it was without
    // the option, a segment that is not ready.
    const bool prior_before_commit = !streaming_ && !config_.post_bounce_prior_may_commit &&
        state.reason == "post_bounce_prior_fit";
    const bool unresolved_contact =
        strike.reason == FutureContactPredictor::kUnobservedSpinContact ||
        (prediction_.future_contact.require_spin_for_future_contact &&
         (prediction_.future_contact.spin_enabled || prediction_.future_contact.magnus_enabled) &&
         (state.reason == "contact_confirmation_pending" ||
          state.reason == "post_bounce_segment_not_ready" || prior_before_commit));
    if (unresolved_contact) {
      // A timer must not publish an earlier pre-contact candidate after newer
      // evidence has invalidated its spin/contact assumption. Keep ingesting
      // the original exposures; do not reset the estimator's contact history.
      have_saved_ = false;
      deadline_s_ = std::numeric_limits<double>::infinity();
    }
    if (strike.valid && !prior_before_commit && state.sample_count > 0 &&
        state.sample_count <= latest_.sample_count) {
      saved_ = latest_;
      // Export only the raw samples actually fitted. In single-flight mode a
      // confirmed bounce starts a NEW window; the packet never straddles it.
      const std::size_t first = latest_.sample_count - state.sample_count;
      std::copy_n(latest_.samples.begin() + first, state.sample_count, saved_.samples.begin());
      saved_.sample_count = state.sample_count;
      have_saved_ = true;
      const double reserve = config_.policy_lead_s + config_.transport_budget_s +
          config_.solve_budget_s + config_.policy_tick_s;
      // Until submission, the latest valid physical prediction owns timing.
      // Unresolved contact assumptions invalidate the saved clock above;
      // source stalls still cannot fabricate a new physical deadline.
      deadline_s_ = strike.strike_source_time_s - reserve;
      saved_strike_s_ = strike.strike_source_time_s;
    }
  }
  if (streaming_) {
    if (std::isfinite(saved_strike_s_) && saved_strike_s_ - now_s < config_.stream_floor_s) {
      streaming_ = false;
      stream_finished_ = true;  // nothing more for this flight
      return false;
    }
    if (!have_saved_ || now_s < next_stream_s_) return false;
    const double stream_age = now_s - saved_.latest_sample()->source_time_s;
    if (!std::isfinite(stream_age) || stream_age < -0.05 || stream_age > config_.max_sample_age_s)
      return false;  // a stalled source sends no revision; the last one stands
    output = saved_;
    output.one_shot.commit_source_time_s =
        std::max(output.one_shot.net_cross_source_time_s, now_s);
    output.commit_reason = "stream_revision";
    next_stream_s_ = now_s + config_.stream_period_s;
    return true;
  }
  if (!have_saved_ || now_s < deadline_s_) return false;
  const double age = now_s - saved_.latest_sample()->source_time_s;
  if (!std::isfinite(age) || age < -0.05 || age > config_.max_sample_age_s) {
    // No fabricated current timestamp and no stale target on a stalled stream.
    reset();
    return false;
  }
  finish(now_s, "hit_deadline", output);
  return true;
}

}  // namespace hope_planner_cpp
