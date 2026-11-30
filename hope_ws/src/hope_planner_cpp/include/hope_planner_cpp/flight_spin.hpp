#pragma once

#include "hope_planner_cpp/ball_dynamics.hpp"
#include "hope_planner_cpp/types.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace hope_planner_cpp {

// A ball struck by a player turns (median 8 rev/s of top spin in the rally
// recording of 2026-11-17, against 4 for fed balls). On the robot the mocap
// orientation gives no usable spin, so the flight was predicted without Magnus
// force and the bounce for a ball that does not turn: the real ball came 6 cm
// higher and 13 ms later than predicted (median, 0.40 s ahead).
//
// The spin bends the flight before the bounce, and that bend is measured: the
// component about the horizontal axis across the flight (top / back spin)
// moves the ball in the vertical plane of its path, where gravity and drag
// are known. It is fitted, together with position and velocity, to every
// sample of the flight seen so far. The other component across the flight
// (side spin) is NOT fitted: on the 0.10-0.25 s of track available at the
// commit it is noise (lateral error 5 -> 18 cm when it was), and the one
// along the flight makes no force at all. A ridge keeps a short track near
// zero spin.
//
// On the recorded human balls: miss at the strike plane 8.7 -> 6.9 cm with
// the packetizer's own state (6.1 cm with the state of this fit), balls
// missed by more than 8 cm 58 -> 37%; nothing for balls under 3 m/s
// (tools/human/flight_spin.py).
struct FlightSpinConfig {
  // Off = the flight is predicted exactly as before.
  bool enabled = false;
  double net_x = 1.37;
  double min_span_s = 0.10;
  std::size_t min_samples = 24;
  double evaluation_period_s = 0.02;
  // A longer hole in the track starts the fit again.
  double max_sample_gap_s = 0.03;
  // Ball centre this low: a table contact. On the sender's half the flight
  // starts again after it (a serve); on ours the estimate is final.
  double contact_height_m = 0.045;
  // Ridge: a spin of prior_rad_s costs as much as residuals of noise_m.
  double prior_rad_s = 80.0;
  double noise_m = 0.001;
  double huber_m = 0.003;
  // 300 rad/s is 48 rev/s; a larger fit is clipped to it.
  double max_rad_s = 300.0;
  // A flight this badly fitted is not one free flight.
  double max_rms_m = 0.006;
  // The spin is used only when it stands this many standard deviations of its
  // own fit away from zero (sample noise = the fit's residual, at least
  // noise_m). A slow fed ball bends by less than the track can show: on the
  // robot sessions of 2026-11-21 / 23 an ungated fit made the direct balls'
  // commands slightly worse (within 50 ms and 8 cm: 70 -> 67%).
  double min_significance = 3.0;
  // ... and is at least this large: 10 rad/s moves a 4 m/s ball by a centimetre
  // in 0.4 s, less than the model itself is good for.
  double min_rad_s = 10.0;
  int iterations = 5;
};

class FlightSpin {
 public:
  static constexpr std::size_t kMaxSamples = 256;

  FlightSpin(BallPhysics physics, FlightSpinConfig config)
      : physics_(physics), config_(config) { reset(); }

  void reset() noexcept {
    count_ = 0;
    valid_ = finished_ = false;
    omega_.setZero();
    top_spin_rad_s_ = 0.0;
    rms_m_ = std::numeric_limits<double>::quiet_NaN();
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  }

  // Every exposure of the incoming flight, from its first sample on.
  void push(const BallSample& sample) noexcept {
    if (!config_.enabled || finished_ || !sample.position.allFinite()) return;
    if (sample.position.z() <= config_.contact_height_m) {
      if (sample.position.x() > config_.net_x) {
        clear();  // the sender's half: the flight to us starts after this contact
      } else {
        finished_ = true;  // ours: what was fitted before it stands
      }
      return;
    }
    if (count_ > 0) {
      const double gap = sample.source_time_s - time_[count_ - 1];
      if (gap <= 0.0) return;
      if (gap > config_.max_sample_gap_s) clear();
    }
    if (count_ == kMaxSamples) {
      const std::size_t drop = kMaxSamples / 4;
      std::copy(time_.begin() + drop, time_.end(), time_.begin());
      std::copy(position_.begin() + drop, position_.end(), position_.begin());
      count_ -= drop;
    }
    time_[count_] = sample.source_time_s;
    position_[count_] = sample.position;
    ++count_;
    if (sample.source_time_s - last_evaluation_s_ + 1e-9 < config_.evaluation_period_s) return;
    if (count_ < config_.min_samples || span_s() < config_.min_span_s) return;
    last_evaluation_s_ = sample.source_time_s;
    fit();
  }

  bool valid() const noexcept { return valid_; }
  // World frame, rad/s: top spin about the horizontal axis across the flight.
  const Vec3& omega_rad_s() const noexcept { return omega_; }
  // Signed size of it; positive = top spin (the top of the ball moves with the flight).
  double top_spin_rad_s() const noexcept { return top_spin_rad_s_; }
  double residual_rms_m() const noexcept { return rms_m_; }
  // Standard deviation of the fitted top spin, rad/s.
  double sigma_rad_s() const noexcept { return sigma_rad_s_; }
  std::size_t sample_count() const noexcept { return count_; }
  double span_s() const noexcept { return count_ > 1 ? time_[count_ - 1] - time_[0] : 0.0; }

 private:
  using Vec7 = Eigen::Matrix<double, 7, 1>;
  using Mat7 = Eigen::Matrix<double, 7, 7>;
  using Track = std::array<Vec3, kMaxSamples>;

  void clear() noexcept {
    count_ = 0;
    valid_ = false;
    omega_.setZero();
    top_spin_rad_s_ = 0.0;
    last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  }

  static Vec3 top_axis(const Vec3& velocity) noexcept {
    Vec3 axis(-velocity.y(), velocity.x(), 0.0);  // z x v
    const double norm = axis.norm();
    return norm > 1e-9 ? Vec3(axis / norm) : Vec3(0.0, 1.0, 0.0);
  }

  void step(Vec3& p, Vec3& v, const Vec3& omega, double dt) const noexcept {
    const Vec3 a1 = ball_acceleration(physics_, v, omega);
    const Vec3 v2 = v + 0.5 * dt * a1;
    const Vec3 a2 = ball_acceleration(physics_, v2, omega);
    const Vec3 v3 = v + 0.5 * dt * a2;
    const Vec3 a3 = ball_acceleration(physics_, v3, omega);
    const Vec3 v4 = v + dt * a3;
    const Vec3 a4 = ball_acceleration(physics_, v4, omega);
    p += dt * (v + 2.0 * v2 + 2.0 * v3 + v4) / 6.0;
    v += dt * (a1 + 2.0 * a2 + 2.0 * a3 + a4) / 6.0;
  }

  // Positions at the sample times of the free flight that starts at x (position, velocity at the first sample)
  // with top spin x[6] about `axis`.
  void simulate(const Vec7& x, const Vec3& axis, Track& out) const noexcept {
    Vec3 p = x.head<3>(), v = x.segment<3>(3);
    const Vec3 omega = x[6] * axis;
    out[0] = p;
    for (std::size_t i = 1; i < count_; ++i) {
      double left = time_[i] - time_[i - 1];
      while (left > 1e-12) {
        const double dt = std::min(left, 0.005);
        step(p, v, omega, dt);
        left -= dt;
      }
      out[i] = p;
    }
  }

  void fit() noexcept {
    // Start: straight in x and y, a parabola in z, no spin.
    double st = 0.0, stt = 0.0;
    Vec3 sp = Vec3::Zero(), spt = Vec3::Zero();
    const double n = static_cast<double>(count_);
    for (std::size_t i = 0; i < count_; ++i) {
      const double tau = time_[i] - time_[0];
      Vec3 q = position_[i];
      q.z() -= 0.5 * physics_.gravity.z() * tau * tau;
      st += tau; stt += tau * tau; sp += q; spt += tau * q;
    }
    const double det = n * stt - st * st;
    if (!(det > 1e-12)) { valid_ = false; return; }
    Vec7 x;
    Mat7 information = Mat7::Identity();
    x.segment<3>(3) = (n * spt - st * sp) / det;
    x.head<3>() = (sp - st * x.segment<3>(3)) / n;
    x[6] = 0.0;
    const double eps[7] = {1e-4, 1e-4, 1e-4, 1e-3, 1e-3, 1e-3, 1.0};
    const double lambda = (config_.noise_m / config_.prior_rad_s) * (config_.noise_m / config_.prior_rad_s);
    for (int iteration = 0; iteration < config_.iterations; ++iteration) {
      const Vec3 axis = top_axis(x.segment<3>(3));
      simulate(x, axis, base_);
      for (int k = 0; k < 7; ++k) {
        Vec7 moved = x;
        moved[k] += eps[k];
        simulate(moved, axis, moved_[k]);
      }
      Mat7 H = Mat7::Zero();
      Vec7 g = Vec7::Zero();
      for (std::size_t i = 0; i < count_; ++i) {
        const Vec3 r = base_[i] - position_[i];
        const double distance = r.norm();
        const double weight = distance <= config_.huber_m ? 1.0 : config_.huber_m / distance;
        Eigen::Matrix<double, 3, 7> J;
        for (int k = 0; k < 7; ++k) J.col(k) = (moved_[k][i] - base_[i]) / eps[k];
        H.noalias() += weight * J.transpose() * J;
        g.noalias() += weight * J.transpose() * r;
      }
      H(6, 6) += lambda;
      g[6] += lambda * x[6];
      const Vec7 dx = H.ldlt().solve(g);
      if (!dx.allFinite()) { valid_ = false; return; }
      x -= dx;
      information = H;
    }
    const Vec3 axis = top_axis(x.segment<3>(3));
    simulate(x, axis, base_);
    double sum = 0.0;
    for (std::size_t i = 0; i < count_; ++i) sum += (base_[i] - position_[i]).squaredNorm();
    rms_m_ = std::sqrt(sum / (3.0 * n));
    if (!x.allFinite() || !(rms_m_ <= config_.max_rms_m)) { valid_ = false; return; }
    Vec7 unit = Vec7::Zero();
    unit[6] = 1.0;
    const double variance = information.ldlt().solve(unit)[6];
    sigma_rad_s_ = std::max(rms_m_, config_.noise_m) * std::sqrt(std::max(variance, 0.0));
    top_spin_rad_s_ = std::clamp(x[6], -config_.max_rad_s, config_.max_rad_s);
    omega_ = top_spin_rad_s_ * axis;
    valid_ = std::isfinite(sigma_rad_s_) && std::abs(top_spin_rad_s_) >= config_.min_rad_s &&
        std::abs(top_spin_rad_s_) >= config_.min_significance * sigma_rad_s_;
  }

  BallPhysics physics_;
  FlightSpinConfig config_;
  std::array<double, kMaxSamples> time_{};
  Track position_{};
  Track base_{};
  std::array<Track, 7> moved_{};
  std::size_t count_ = 0;
  Vec3 omega_ = Vec3::Zero();
  double top_spin_rad_s_ = 0.0;
  double rms_m_ = std::numeric_limits<double>::quiet_NaN();
  double sigma_rad_s_ = std::numeric_limits<double>::quiet_NaN();
  double last_evaluation_s_ = -std::numeric_limits<double>::infinity();
  bool valid_ = false;
  bool finished_ = false;
};

}  // namespace hope_planner_cpp
