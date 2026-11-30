#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "a3_pingpong/pp_planner_input.hpp"

namespace a3_pingpong {

// One command-thread-owned check spans the two stance changes after a D.
// The receiver must qualify afresh in each stance, in the original D frame.
class DockReceiveCheck {
 public:
  enum class Status { kWaiting, kReady, kOutside, kMoving, kNoPose, kWrongFrame };
  static constexpr double radius_m = .03, diameter_m = .015, window_s = .30;
  static constexpr double max_gap_s = .060, max_age_s = .060, settle_timeout_s = 2.0;
  static constexpr double abort_distance_m = .10;

  void SetTarget(double x, double y) {
    target_x = x;
    target_y = y;
    bound_ = false;
    StartWindow(-1.);
  }
  void Bind(const PpBaseSample& s) {
    if (!bound_ && s.schema == 2 && s.authoritative && s.world_frame_id != 0) {
      calibration_ = s.calibration_id;
      world_ = s.world_frame_id;
      bound_ = true;
    }
  }
  void StartWindow(double earliest_receipt) {
    earliest_receipt_ = earliest_receipt;
    ResetWindow();
  }
  void ResetWindow() {
    count_ = 0;
    last_source_ = last_receipt_ = -1.;
    status = Status::kWaiting;
    have_error = false;
    pose_age = 1e9;
  }

  Status Observe(const PpBaseSample* s) {
    if (!s || !s->authoritative || s->held_for_policy || s->schema != 2 ||
        !(s->receipt_age_s >= 0. && s->receipt_age_s <= max_age_s) ||
        !std::isfinite(s->source_wall_s) || !std::isfinite(s->receipt_steady_s) ||
        s->receipt_steady_s < earliest_receipt_ ||
        !s->pos.head<2>().allFinite()) {
      ResetWindow();
      return status = Status::kNoPose;
    }
    if (!bound_ || s->world_frame_id != world_ || s->calibration_id != calibration_) {
      ResetWindow();
      return status = Status::kWrongFrame;
    }
    pose_age = s->receipt_age_s;
    dx = target_x - s->pos.x();
    dy = target_y - s->pos.y();
    have_error = true;
    const double t = s->source_wall_s, receipt = s->receipt_steady_s;
    if (t == last_source_ && receipt == last_receipt_) return status;
    if (t <= last_source_ || receipt <= last_receipt_ || t - last_source_ > max_gap_s ||
        receipt - last_receipt_ > max_gap_s) count_ = 0;
    last_source_ = t;
    last_receipt_ = receipt;
    if (std::hypot(dx, dy) > radius_m) {
      count_ = 0;
      return status = Status::kOutside;
    }

    // Keep the longest suffix in which every pair of real poses is close.
    // Reject queued bursts using elapsed receipt time as well as source time.
    const Point p{t, receipt, s->pos.x(), s->pos.y()};
    bool moving = false;
    for (size_t i = count_; i > 0; --i) {
      const auto& q = history_[(first_ + i - 1) % history_.size()];
      if (std::hypot(q.x - p.x, q.y - p.y) > diameter_m) {
        Drop(i);
        moving = true;
        break;
      }
    }
    if (count_ == history_.size()) Drop(1);
    history_[(first_ + count_) % history_.size()] = p;
    ++count_;
    while (count_ > 1) {
      const auto& next = history_[(first_ + 1) % history_.size()];
      if (t - next.source < window_s || receipt - next.receipt < window_s) break;
      Drop(1);
    }
    const auto& oldest = history_[first_];
    if (t - oldest.source >= window_s && receipt - oldest.receipt >= window_s)
      return status = Status::kReady;
    return status = (moving || status == Status::kMoving) ? Status::kMoving : Status::kWaiting;
  }

  bool gross_error() const {
    return status == Status::kWrongFrame ||
        (have_error && std::hypot(dx, dy) >= abort_distance_m);
  }
  Status status = Status::kWaiting;
  double target_x = 0., target_y = 0., dx = 0., dy = 0.;
  double pose_age = 1e9;
  bool have_error = false;

 private:
  struct Point { double source, receipt, x, y; };
  void Drop(size_t n) {
    first_ = (first_ + n) % history_.size();
    count_ -= n;
  }
  std::array<Point, 256> history_{};
  size_t first_ = 0, count_ = 0;
  bool bound_ = false;
  std::uint64_t calibration_ = 0, world_ = 0;
  double earliest_receipt_ = -1., last_source_ = -1., last_receipt_ = -1.;
};
}  // namespace a3_pingpong
