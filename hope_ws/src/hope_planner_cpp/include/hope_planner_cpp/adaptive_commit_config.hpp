#pragma once

#include "hope_planner_cpp/types.hpp"
#include "hope_planner_cpp/future_contact_predictor.hpp"

namespace hope_planner_cpp {

struct AdaptiveCommitConfig {
  bool enabled = false;
  // These budgets select when to send ONE target. They never change its
  // physical deadline, reject a short-lead ball, or modify an active swing.
  double policy_lead_s = 0.35;
  double transport_budget_s = 0.10;
  double solve_budget_s = 0.005;
  double policy_tick_s = 0.02;
  // A stalled source cannot turn an arbitrarily old fit into a final target.
  double max_sample_age_s = 0.05;
  double evaluation_period_s = 0.01;
  // Stream: after the commit the latest fit keeps going out as revisions of the same flight,
  // one per stream_period_s, until stream_floor_s before the predicted strike. The first
  // target is sent exactly when it was; 0 = that one target only (the Runner freezes it).
  double stream_period_s = 0.0;
  double stream_floor_s = 0.04;
  // An estimate through the bounce (EstimatorConfig::post_bounce_prior_enabled) revises a
  // stroke that is already committed; it does not commit one, unless this is set. Replay of
  // recorded balls: where it would be the FIRST target it comes 0.10 s sooner, but for one
  // ball in three of those it is 17-25 cm and 0.09-0.12 s off (balls whose bounce the model
  // misjudges; the commit was late for that very reason).
  bool post_bounce_prior_may_commit = false;
};

struct CommitPredictionConfig {
  BallPhysics observed_physics;
  BallPhysics future_physics;
  EstimatorConfig estimator;
  SpinEstimatorConfig spin_estimator;
  FutureContactConfig future_contact;
  PlannerConfig planner;
  TableParams table;
};

}  // namespace hope_planner_cpp
