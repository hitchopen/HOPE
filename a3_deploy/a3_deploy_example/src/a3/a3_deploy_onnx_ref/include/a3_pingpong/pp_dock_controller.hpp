#pragma once
// Header-only serve-pose dock. No HAL, ROS, or clock reads. The Runner and the
// MuJoCo probe both call Update; only the velocity source differs from Teleop.
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace a3_pingpong {

enum class DockPhase : int {
  kIdle = 0,
  kEntry = 1,
  kAlign = 2,
  kSettle = 3,
  kVerify = 4,
  kDone = 5,
  kFailed = 6,
  kReceiveVerify = 7,
  kReceiveReady = 8,
};

enum class DockResult : int {
  kNone = 0,
  kRunning = 1,
  kDone = 2,
  kFailed = 3,
};

enum class DockReason : int {
  kNone = 0,
  kTimeout = 1,
  kMocapStale = 2,
  kMocapInvalid = 3,
  kWrongFrame = 4,
  kStartTooFar = 5,
  kAttemptsExhausted = 6,
  kStopped = 7,
  kReceiveOffTarget = 8,
  kReceiveUnsettled = 9,
};

struct DockConfig {
  double target_x{-0.50};
  double target_y{-0.7625};
  double target_yaw{0.0};
  double position_tolerance_m{0.03};
  double yaw_tolerance_rad{0.02617993877991494};
  double capture_position_m{0.03};
  double capture_yaw_rad{0.02617993877991494};
  double reopen_position_m{0.05};
  double reopen_yaw_rad{0.05235987755982988};
  double gain_xy{0.5};
  double gain_yaw{0.8};
  double forward_m_s{0.25};
  double backward_m_s{0.15};
  double lateral_m_s{0.12};
  double yaw_rad_s{0.35};
  double min_linear_m_s{0.06};
  double min_yaw_rad_s{0.08};
  double yaw_priority_rad{0.35};
  double approach_distance_m{1.0e9};
  double timeout_s{45.0};
  double mocap_max_age_s{0.15};
  double settle_hold_s{0.30};
  int max_attempts{3};
  double max_start_distance_m{3.0};
};

struct DockPose {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double age_s{0.0};
  bool valid{false};
  bool frame_ok{false};
};

struct DockOutput {
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  DockPhase phase{DockPhase::kIdle};
  int attempt{0};
  double error_x{0.0};
  double error_y{0.0};
  double error_yaw{0.0};
  double distance{0.0};
  double elapsed_s{0.0};
  DockResult result{DockResult::kNone};
  DockReason reason{DockReason::kNone};
};

inline double DockWrap(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double DockYawWxyz(double w, double x, double y, double z) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

inline void DockValidate(const DockConfig& cfg) {
  if (!(cfg.capture_position_m > 0.0 && cfg.capture_position_m <= cfg.position_tolerance_m &&
        cfg.position_tolerance_m < cfg.reopen_position_m && cfg.capture_yaw_rad > 0.0 &&
        cfg.capture_yaw_rad <= cfg.yaw_tolerance_rad && cfg.yaw_tolerance_rad < cfg.reopen_yaw_rad &&
        cfg.gain_xy > 0.0 && cfg.gain_yaw > 0.0 && cfg.forward_m_s > 0.0 && cfg.backward_m_s > 0.0 &&
        cfg.lateral_m_s > 0.0 && cfg.yaw_rad_s > 0.0 && cfg.min_linear_m_s > 0.0 &&
        cfg.min_linear_m_s <= cfg.forward_m_s && cfg.min_linear_m_s <= cfg.lateral_m_s &&
        cfg.min_yaw_rad_s > 0.0 && cfg.min_yaw_rad_s <= cfg.yaw_rad_s && cfg.yaw_priority_rad > 0.0 &&
        cfg.approach_distance_m >= 0.0 && cfg.timeout_s > 0.0 && cfg.mocap_max_age_s > 0.0 &&
        cfg.settle_hold_s >= 0.0 &&
        cfg.max_attempts >= 1 && cfg.max_start_distance_m > 0.0 && std::isfinite(cfg.target_x) &&
        std::isfinite(cfg.target_y) && std::isfinite(cfg.target_yaw))) {
    throw std::runtime_error("dock.yaml has an invalid limit, gain, or tolerance");
  }
}

inline double DockRequire(const YAML::Node& node, const char* key) {
  if (!node || !node[key] || !node[key].IsScalar()) {
    throw std::runtime_error(std::string("dock.yaml missing ") + key);
  }
  const double value = node[key].as<double>();
  if (!std::isfinite(value)) throw std::runtime_error(std::string("dock.yaml non-finite ") + key);
  return value;
}

inline DockConfig LoadDockConfig(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& error) {
    throw std::runtime_error(std::string("dock.yaml unreadable: ") + error.what());
  }
  DockConfig cfg;
  cfg.target_x = DockRequire(root["target"], "x");
  cfg.target_y = DockRequire(root["target"], "y");
  cfg.target_yaw = DockRequire(root["target"], "yaw");
  cfg.position_tolerance_m = DockRequire(root["tolerance"], "position_m");
  cfg.yaw_tolerance_rad = DockRequire(root["tolerance"], "yaw_rad");
  cfg.capture_position_m = DockRequire(root["capture"], "position_m");
  cfg.capture_yaw_rad = DockRequire(root["capture"], "yaw_rad");
  cfg.reopen_position_m = DockRequire(root["reopen"], "position_m");
  cfg.reopen_yaw_rad = DockRequire(root["reopen"], "yaw_rad");
  cfg.gain_xy = DockRequire(root["gains"], "xy");
  cfg.gain_yaw = DockRequire(root["gains"], "yaw");
  cfg.forward_m_s = DockRequire(root["limits"], "forward_m_s");
  cfg.backward_m_s = DockRequire(root["limits"], "backward_m_s");
  cfg.lateral_m_s = DockRequire(root["limits"], "lateral_m_s");
  cfg.yaw_rad_s = DockRequire(root["limits"], "yaw_rad_s");
  cfg.min_linear_m_s = DockRequire(root["limits"], "min_linear_m_s");
  cfg.min_yaw_rad_s = DockRequire(root["limits"], "min_yaw_rad_s");
  cfg.yaw_priority_rad = DockRequire(root, "yaw_priority_rad");
  cfg.approach_distance_m = DockRequire(root, "approach_distance_m");
  cfg.timeout_s = DockRequire(root["timing"], "timeout_s");
  cfg.mocap_max_age_s = DockRequire(root["timing"], "mocap_max_age_s");
  cfg.settle_hold_s = DockRequire(root["timing"], "settle_hold_s");
  cfg.max_start_distance_m = DockRequire(root["timing"], "max_start_distance_m");
  if (!root["timing"] || !root["timing"]["max_attempts"] || !root["timing"]["max_attempts"].IsScalar()) {
    throw std::runtime_error("dock.yaml missing max_attempts");
  }
  cfg.max_attempts = root["timing"]["max_attempts"].as<int>();
  DockValidate(cfg);
  return cfg;
}

// Body-frame velocity toward the configured pelvis pose. +x is forward, +y is
// left, and positive yaw rate turns left. Yaw takes the short way around.
class PpDockController {
 public:
  explicit PpDockController(DockConfig config) : cfg_(std::move(config)) { DockValidate(cfg_); }

  const DockConfig& config() const { return cfg_; }
  // Operator tuning. The Runner applies it only outside DOCK, on the action
  // worker that also admits ENTER_DOCK, so no walk ever sees a half update.
  void SetConfig(const DockConfig& config) {
    DockValidate(config);
    cfg_ = config;
  }

  void Begin(double now) {
    begin_s_ = now;
    landing_offset_.setZero();
    calibrated_ = false;
    pulse_active_ = pulse_landing_ = false;
    pulse_bias_.setZero();
    ResetApproach_();
    settle_since_s_ = within_since_s_ = parked_since_s_ = -1.0;
    attempt_ = 0;
    start_checked_ = false;
    phase_ = DockPhase::kAlign;
    result_ = DockResult::kRunning;
    reason_ = DockReason::kNone;
    error_x_ = error_y_ = error_yaw_ = distance_ = 0.0;
  }

  void RequestStop() {
    if (result_ == DockResult::kDone || result_ == DockResult::kFailed) return;
    Fail_(DockReason::kStopped);
  }

  DockOutput Update(double now, const std::optional<DockPose>& pose, bool entry_active, bool settled,
                    bool quiet, double gait_phase = -1.0) {
    DockOutput out;
    out.phase = phase_;
    out.attempt = attempt_;
    out.result = result_;
    out.reason = reason_;
    out.error_x = error_x_;
    out.error_y = error_y_;
    out.error_yaw = error_yaw_;
    out.distance = distance_;
    out.elapsed_s = phase_ == DockPhase::kIdle ? 0.0 : now - begin_s_;
    if (phase_ == DockPhase::kIdle || result_ == DockResult::kDone || result_ == DockResult::kFailed) {
      return out;
    }
    if (out.elapsed_s > cfg_.timeout_s) return FailOut_(DockReason::kTimeout, out);

    if (!pose || !pose->valid || !std::isfinite(pose->x) || !std::isfinite(pose->y) ||
        !std::isfinite(pose->yaw)) return FailOut_(DockReason::kMocapInvalid, out);
    if (!pose->frame_ok) return FailOut_(DockReason::kWrongFrame, out);
    if (!(pose->age_s >= 0.0) || pose->age_s > cfg_.mocap_max_age_s) {
      return FailOut_(DockReason::kMocapStale, out);
    }

    error_x_ = cfg_.target_x - pose->x;
    error_y_ = cfg_.target_y - pose->y;
    error_yaw_ = DockWrap(cfg_.target_yaw - pose->yaw);
    distance_ = std::hypot(error_x_, error_y_);
    out.error_x = error_x_;
    out.error_y = error_y_;
    out.error_yaw = error_yaw_;
    out.distance = distance_;
    if (!start_checked_) {
      start_checked_ = true;
      if (distance_ > cfg_.max_start_distance_m) return FailOut_(DockReason::kStartTooFar, out);
    }

    if (entry_active) {
      pulse_active_ = pulse_landing_ = false;
      phase_ = DockPhase::kEntry;
      ResetApproach_();
      settle_since_s_ = within_since_s_ = parked_since_s_ = -1.0;
      return Publish_(out, Eigen::Vector3d::Zero());
    }
    if (phase_ == DockPhase::kEntry) phase_ = DockPhase::kAlign;

    // Leave a small position allowance for the transfer to standing. This
    // threshold is used only on raw mocap samples during the quiet hold.
    const double landing_limit = cfg_.position_tolerance_m - std::min(0.004, 0.12 * cfg_.position_tolerance_m);
    const bool within_tolerance = distance_ <= landing_limit && std::abs(error_yaw_) <= cfg_.yaw_tolerance_rad;
    const bool wide = distance_ <= cfg_.reopen_position_m && std::abs(error_yaw_) <= cfg_.reopen_yaw_rad;

    if (phase_ == DockPhase::kAlign) {
      const Eigen::Vector2d error(error_x_, error_y_);
      const double inner = std::min(cfg_.capture_position_m, 0.70 * cfg_.position_tolerance_m);
      const bool heading_ok = std::abs(error_yaw_) <= cfg_.yaw_tolerance_rad;
      const bool near = distance_ <= cfg_.reopen_position_m && heading_ok;
      // Inside one step from the goal, close the loop between quiet
      // stances. A half-step pelvis crossing cannot end this correction.
      if (!pulse_active_ && settled && quiet && heading_ok &&
          distance_ <= std::min(cfg_.reopen_position_m, 0.10) && distance_ > inner &&
          gait_phase >= 0.0 && gait_phase < 1.0) {
        BeginPulse_(now, error);
      }
      if (pulse_active_) return PulseStep_(now, pose->yaw, near, out);
      if (!near) {
        ResetApproach_();
        return Publish_(out, Command_(error, cfg_.min_linear_m_s));
      }
      ObserveApproach_(now, error, inner);
      // A quiet robot can be checked immediately. During a stride use the
      // centre of the pelvis motion; a single mid-swing crossing is ambiguous.
      const bool full_stride = sample_count_ == kStrideSamples;
      const bool have_phase = gait_phase >= 0.0 && gait_phase < 1.0;
      // Brake at a repeatable point before the next support change. The gait
      // controller still completes its normal stop and balances the feet.
      const bool brake_window = have_phase && gait_phase >= 0.10 && gait_phase <= 0.14;
      if (full_stride && brake_window) phase_offset_ = error - mean_error_;
      Eigen::Vector2d predicted_error = mean_error_;
      if (calibrated_ && have_phase) predicted_error += phase_offset_ + landing_offset_;
      const bool at_rest = settled && quiet && distance_ <= inner;
      const double capture_distance = calibrated_ ? (error + landing_offset_).norm() : predicted_error.norm();
      const bool centered_without_phase = !have_phase && mean_error_.norm() <= inner && distance_ <= inner;
      // A persistent stall calls for a measured stance, even if the moving
      // pelvis has not crossed the capture radius.
      const bool measure_stall = stalled_strides_ >= 5 && brake_window &&
                                 distance_ <= std::min(0.10, cfg_.reopen_position_m);
      if (at_rest || measure_stall || (full_stride && ((brake_window && capture_distance <= inner) || centered_without_phase))) {
        measured_brake_ = brake_window && !at_rest;
        brake_error_ = error;
        phase_ = DockPhase::kSettle;
        settle_since_s_ = within_since_s_ = parked_since_s_ = -1.0;
        return Publish_(out, Eigen::Vector3d::Zero());
      }
      // Apply the stride correction only while it still points towards the
      // predicted landing. Never carry a bias across a target crossing.
      for (int axis = 0; axis < 2; ++axis) {
        if (bias_[axis] * predicted_error[axis] <= 0.0) bias_[axis] = 0.0;
      }
      return Publish_(out, Command_(predicted_error, cfg_.min_linear_m_s, bias_));
    }
    if (phase_ == DockPhase::kSettle) {
      if (!wide) return Retry_(out);
      // Keep two independent clocks. Position and heading must stay in
      // bounds while the gait is parked; the last quiet interval also has
      // to satisfy the operator's configured hold before success or a retry.
      if (!settled) parked_since_s_ = -1.0;
      else if (parked_since_s_ < 0.0) parked_since_s_ = now;
      if (!settled || !within_tolerance) within_since_s_ = -1.0;
      else if (within_since_s_ < 0.0) within_since_s_ = now;
      if (!settled || !quiet) settle_since_s_ = -1.0;
      else if (settle_since_s_ < 0.0) settle_since_s_ = now;
      if (settle_since_s_ >= 0.0 && now - settle_since_s_ >= cfg_.settle_hold_s) {
        // Check an edge landing longer because the final weight transfer
        // can use the remaining margin after the walk first becomes quiet.
        const double margin = cfg_.position_tolerance_m - distance_;
        const bool edge = margin < std::min(0.008, 0.30 * cfg_.position_tolerance_m);
        const double hold = edge ? 2.0 * kLandingHoldS : kLandingHoldS;
        settle_within_tolerance_ = within_since_s_ >= 0.0 &&
            now - within_since_s_ >= std::max(hold, cfg_.settle_hold_s);
        const bool wait_for_landing = margin >= -0.005 && now - parked_since_s_ < kLandingHoldS;
        if (settle_within_tolerance_ || (!within_tolerance && !wait_for_landing)) phase_ = DockPhase::kVerify;
      }
      if (phase_ == DockPhase::kVerify) return Verify_(out);
      return Publish_(out, Eigen::Vector3d::Zero());
    }
    if (phase_ == DockPhase::kVerify) return Verify_(out);
    return Publish_(out, Eigen::Vector3d::Zero());
  }

 private:
  // HumanLike takes about one second per stride near the goal. Sample the
  // signed world-frame error at a fixed cadence independent of the servo rate.
  static constexpr int kStrideSamples = 12;
  static constexpr double kSamplePeriodS = 0.08;

  // The pelvis continues to drift after the gait first reports quiet.
  static constexpr double kLandingHoldS = 0.90;

  void BeginPulse_(double now, const Eigen::Vector2d& error) {
    pulse_origin_ = error;
    pulse_begin_ = now;
    pulse_integral_.setZero();
    pulse_last_ = now;
    pulse_command_ = (error - pulse_bias_) / kPulseTimeS;
    const double length = pulse_command_.norm();
    if (length > 0.15) pulse_command_ *= 0.15 / length;
    pulse_active_ = true;
  }

  DockOutput PulseStep_(double now, double yaw, bool near, DockOutput& out) {
    const double dt = now - pulse_begin_;
    if (!near || dt >= kPulseTimeS) {
      pulse_active_ = false;
      pulse_landing_ = true;
      measured_brake_ = false;
      settle_since_s_ = within_since_s_ = parked_since_s_ = -1.0;
      phase_ = DockPhase::kSettle;
      return Publish_(out, Eigen::Vector3d::Zero());
    }
    const Eigen::Vector3d velocity = Command_(pulse_command_ / cfg_.gain_xy, cfg_.min_linear_m_s);
    const double interval = std::clamp(now - pulse_last_, 0.0, 0.02);
    pulse_integral_ += interval * (Eigen::Rotation2Dd(yaw) * velocity.head<2>());
    pulse_last_ = now;
    return Publish_(out, velocity);
  }

  void ResetApproach_() {
    sample_count_ = 0;
    sample_index_ = 0;
    last_sample_s_ = last_progress_s_ = -1.0;
    bias_.setZero();
    stalled_strides_ = 0;
    sum_error_.setZero();
    phase_offset_.setZero();
    previous_mean_.setZero();
  }

  void ObserveApproach_(double now, const Eigen::Vector2d& error, double inner) {
    if (last_sample_s_ >= 0.0 && now - last_sample_s_ > 2.0 * kSamplePeriodS) ResetApproach_();
    if (last_sample_s_ >= 0.0 && now - last_sample_s_ < kSamplePeriodS) return;
    last_sample_s_ = now;
    if (sample_count_ == kStrideSamples) {
      sum_error_ -= samples_[sample_index_];
    } else {
      ++sample_count_;
    }
    samples_[sample_index_] = error;
    sample_index_ = (sample_index_ + 1) % kStrideSamples;
    sum_error_ += error;
    mean_error_ = sum_error_ / sample_count_;

    if (sample_count_ == kStrideSamples &&
        (last_progress_s_ < 0.0 || now - last_progress_s_ >= kStrideSamples * kSamplePeriodS)) {
      // Integrate only axes with persistent signed error and poor measured
      // progress. Bound the bias, unwind it when motion resumes, and clear
      // it on direction changes. This prevents windup during a failed step.
      for (int axis = 0; axis < 2; ++axis) {
        const double error = mean_error_[axis];
        if (last_progress_s_ < 0.0 || std::abs(error) <= inner || error * previous_mean_[axis] <= 0.0) {
          bias_[axis] = 0.0;
          continue;
        }
        const double progress = std::abs(previous_mean_[axis]) - std::abs(error);
        if (progress < 0.004) {
          const double dt = now - last_progress_s_;
          bias_[axis] = std::clamp(bias_[axis] + 0.35 * error * dt, -0.04, 0.04);
        } else {
          bias_[axis] *= 0.5;
        }
      }
      const bool stalled = last_progress_s_ >= 0.0 && mean_error_.norm() > inner &&
          previous_mean_.dot(mean_error_) > 0.0 && previous_mean_.norm() - mean_error_.norm() < 0.004;
      stalled_strides_ = stalled ? std::min(5, stalled_strides_ + 1) : 0;
      previous_mean_ = mean_error_;
      last_progress_s_ = now;
    }
  }

  DockOutput Verify_(DockOutput& out) {
    // With time for another full correction, use the first quiet landing
    // to refine a result on the edge of the acceptance band.
    const bool refine = measured_brake_ && attempt_ == 0 && cfg_.max_attempts > 1 &&
                        cfg_.timeout_s - out.elapsed_s > 4.0 &&
                        distance_ > std::max(cfg_.capture_position_m, 0.65 * cfg_.position_tolerance_m);
    if (settle_within_tolerance_ && !refine) {
      phase_ = DockPhase::kDone;
      result_ = DockResult::kDone;
      reason_ = DockReason::kNone;
      return Publish_(out, Eigen::Vector3d::Zero());
    }
    if (pulse_landing_) {
      const Eigen::Vector2d travel = pulse_origin_ - Eigen::Vector2d(error_x_, error_y_);
      // Compare quiet-to-quiet displacement with the bounded velocity
      // requests sent to the walking policy. Never transfer this estimate
      // between separate DOCK requests.
      const Eigen::Vector2d residual = travel - pulse_integral_;
      pulse_bias_ += 0.65 * (residual - pulse_bias_);
      const double bound = 0.05;
      if (pulse_bias_.norm() > bound) pulse_bias_ *= bound / pulse_bias_.norm();
      return Retry_(out);
    }
    if (!measured_brake_) return Retry_(out);
    // Learn the signed change in pose error from this gait phase to the
    // actual quiet stance. Reset this estimate at every new dock request.
    const Eigen::Vector2d drift = Eigen::Vector2d(error_x_, error_y_) - brake_error_;
    if (calibrated_) landing_offset_ += 0.75 * (drift - landing_offset_);
    else landing_offset_ = drift;
    calibrated_ = true;
    const double limit = std::min(0.10, 0.8 * cfg_.reopen_position_m);
    if (landing_offset_.norm() > limit) landing_offset_ *= limit / landing_offset_.norm();
    return Retry_(out);
  }

  DockOutput Retry_(DockOutput& out) {
    pulse_active_ = pulse_landing_ = false;
    ++attempt_;
    out.attempt = attempt_;
    if (attempt_ >= cfg_.max_attempts) return FailOut_(DockReason::kAttemptsExhausted, out);
    phase_ = DockPhase::kAlign;
    settle_since_s_ = within_since_s_ = parked_since_s_ = -1.0;
    ResetApproach_();
    return Publish_(out, Command_({error_x_, error_y_}, cfg_.min_linear_m_s));
  }

  Eigen::Vector3d Command_(const Eigen::Vector2d& error, double floor,
                           const Eigen::Vector2d& bias = Eigen::Vector2d::Zero()) const {
    const double current_yaw = cfg_.target_yaw - error_yaw_;
    const double c = std::cos(current_yaw);
    const double s = std::sin(current_yaw);
    // Body +x is (cos yaw, sin yaw). While the final heading is still far off
    // and the pelvis is outside the approach radius, steer toward the target
    // point. The done check keeps using the final-yaw error.
    double command_yaw = error_yaw_;
    if (distance_ > cfg_.approach_distance_m && std::abs(error_yaw_) > cfg_.yaw_priority_rad) {
      command_yaw = DockWrap(std::atan2(error_y_, error_x_) - current_yaw);
    }
    const double ex_b = c * error.x() + s * error.y();
    const double ey_b = -s * error.x() + c * error.y();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    const bool yaw_first = std::abs(command_yaw) > cfg_.yaw_priority_rad;
    if (!yaw_first) {
      velocity.x() = std::clamp(cfg_.gain_xy * ex_b, -cfg_.backward_m_s, cfg_.forward_m_s);
      velocity.y() = std::clamp(cfg_.gain_xy * ey_b, -cfg_.lateral_m_s, cfg_.lateral_m_s);
      const double linear = std::hypot(velocity.x(), velocity.y());
      const double linear_error = std::hypot(ex_b, ey_b);
      if (linear_error > std::min(cfg_.capture_position_m, 0.5 * cfg_.position_tolerance_m) && linear < floor) {
        const double scale = linear > 1e-9 ? floor / linear : floor / linear_error;
        const double sx = linear > 1e-9 ? velocity.x() : ex_b;
        const double sy = linear > 1e-9 ? velocity.y() : ey_b;
        velocity.x() = std::clamp(sx * scale, -cfg_.backward_m_s, cfg_.forward_m_s);
        velocity.y() = std::clamp(sy * scale, -cfg_.lateral_m_s, cfg_.lateral_m_s);
      }
      velocity.x() = std::clamp(velocity.x() + c * bias.x() + s * bias.y(), -cfg_.backward_m_s, cfg_.forward_m_s);
      velocity.y() = std::clamp(velocity.y() - s * bias.x() + c * bias.y(), -cfg_.lateral_m_s, cfg_.lateral_m_s);
    }
    velocity.z() = std::clamp(cfg_.gain_yaw * command_yaw, -cfg_.yaw_rad_s, cfg_.yaw_rad_s);
    if (std::abs(command_yaw) > cfg_.capture_yaw_rad && std::abs(velocity.z()) < cfg_.min_yaw_rad_s) {
      velocity.z() = std::copysign(cfg_.min_yaw_rad_s, command_yaw == 0.0 ? 1.0 : command_yaw);
    }
    return velocity;
  }

  void Fail_(DockReason reason) {
    phase_ = DockPhase::kFailed;
    result_ = DockResult::kFailed;
    reason_ = reason;
  }

  DockOutput Publish_(DockOutput& out, const Eigen::Vector3d& velocity) const {
    out.velocity = velocity;
    out.phase = phase_;
    out.attempt = attempt_;
    out.result = result_;
    out.reason = reason_;
    return out;
  }

  DockOutput FailOut_(DockReason reason, DockOutput& out) {
    Fail_(reason);
    return Publish_(out, Eigen::Vector3d::Zero());
  }

  static constexpr double kPulseTimeS = 0.75;
  bool pulse_active_{false};
  bool pulse_landing_{false};
  double pulse_begin_{0.0};
  Eigen::Vector2d pulse_command_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d pulse_origin_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d pulse_bias_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d pulse_integral_{Eigen::Vector2d::Zero()};
  double pulse_last_{0.0};
  DockConfig cfg_;
  DockPhase phase_{DockPhase::kIdle};
  DockResult result_{DockResult::kNone};
  DockReason reason_{DockReason::kNone};
  double begin_s_{0.0};
  std::array<Eigen::Vector2d, kStrideSamples> samples_;
  int sample_count_{0};
  int sample_index_{0};
  double last_sample_s_{-1.0};
  double last_progress_s_{-1.0};
  Eigen::Vector2d sum_error_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d mean_error_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d previous_mean_{Eigen::Vector2d::Zero()};
  int stalled_strides_{0};
  Eigen::Vector2d bias_{Eigen::Vector2d::Zero()};
  bool calibrated_{false};
  bool measured_brake_{false};
  Eigen::Vector2d phase_offset_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d brake_error_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d landing_offset_{Eigen::Vector2d::Zero()};
  double settle_since_s_{-1.0};
  double within_since_s_{-1.0};
  double parked_since_s_{-1.0};
  bool settle_within_tolerance_{false};
  double error_x_{0.0};
  double error_y_{0.0};
  double error_yaw_{0.0};
  double distance_{0.0};
  int attempt_{0};
  bool start_checked_{false};
};

// Console tuning wire, /hope/runner/dock_config_flat schema 1, 13 doubles:
// [1, runner boot, request seq, target x, target y, target yaw (rad),
//  done tolerance m, done tolerance rad, forward m/s, backward m/s,
//  lateral m/s, yaw rad/s, max start distance m].
// Capture/reopen bands and minimum speeds follow the tolerances and limits.
inline constexpr std::size_t kDockConfigWireSize = 13;

enum class DockConfigResult : int {
  kNone = 0,
  kApplied = 1,
  kRejectedInvalid = 2,
  kRejectedBusy = 3,
  kAppliedNotSaved = 4,
};

inline std::optional<DockConfig> DockConfigFromWire(const DockConfig& base,
                                                    const std::vector<double>& v,
                                                    std::string* error = nullptr) {
  auto fail = [&](const char* why) -> std::optional<DockConfig> {
    if (error) *error = why;
    return std::nullopt;
  };
  if (v.size() != kDockConfigWireSize || v[0] != 1.0) return fail("schema");
  for (double x : v) if (!std::isfinite(x)) return fail("non-finite");
  auto in = [](double x, double lo, double hi) { return x >= lo && x <= hi; };
  constexpr double kDeg = 0.017453292519943295;
  DockConfig c = base;
  c.target_x = v[3];
  c.target_y = v[4];
  c.target_yaw = DockWrap(v[5]);
  c.position_tolerance_m = v[6];
  c.yaw_tolerance_rad = v[7];
  c.forward_m_s = v[8];
  c.backward_m_s = v[9];
  c.lateral_m_s = v[10];
  c.yaw_rad_s = v[11];
  c.max_start_distance_m = v[12];
  // Hard envelope for field tuning; anything wider needs a reviewed dock.yaml.
  if (!in(c.target_x, -5.0, 5.0) || !in(c.target_y, -5.0, 5.0)) return fail("target outside 5 m");
  if (!in(c.position_tolerance_m, 0.02, 0.30)) return fail("position tolerance 2-30 cm");
  if (!in(c.yaw_tolerance_rad, 0.5 * kDeg, 20.0 * kDeg)) return fail("yaw tolerance 0.5-20 deg");
  if (!in(c.forward_m_s, 0.05, 0.40) || !in(c.backward_m_s, 0.05, 0.25) ||
      !in(c.lateral_m_s, 0.05, 0.25)) return fail("speed outside limits");
  if (!in(c.yaw_rad_s, 5.0 * kDeg, 60.0 * kDeg)) return fail("yaw rate 5-60 deg/s");
  if (!in(c.max_start_distance_m, 0.1, 3.0)) return fail("start distance 0.1-3 m");
  c.capture_position_m = std::min(base.capture_position_m, c.position_tolerance_m);
  c.capture_yaw_rad = std::min(base.capture_yaw_rad, c.yaw_tolerance_rad);
  c.reopen_position_m = std::max(base.reopen_position_m, 1.5 * c.position_tolerance_m);
  c.reopen_yaw_rad = std::max(base.reopen_yaw_rad, 1.5 * c.yaw_tolerance_rad);
  c.min_linear_m_s = std::min({base.min_linear_m_s, c.forward_m_s, c.lateral_m_s, c.backward_m_s});
  c.min_yaw_rad_s = std::min(base.min_yaw_rad_s, c.yaw_rad_s);
  try {
    DockValidate(c);
  } catch (const std::exception&) {
    return fail("inconsistent limits");
  }
  return c;
}

// Only operator-controlled limits and their derived hysteresis survive restart.
// Keep reviewed gains, settling and mocap deadlines from the installed baseline.
inline DockConfig LoadTunedDockConfig(const DockConfig& factory, const std::string& path) {
  const auto saved = LoadDockConfig(path);
  const std::vector<double> request{1, 1, 1, saved.target_x, saved.target_y, saved.target_yaw,
      saved.position_tolerance_m, saved.yaw_tolerance_rad, saved.forward_m_s, saved.backward_m_s,
      saved.lateral_m_s, saved.yaw_rad_s, saved.max_start_distance_m};
  std::string reason;
  auto result = DockConfigFromWire(factory, request, &reason);
  if (!result) throw std::runtime_error("invalid saved DOCK tuning: " + reason);
  // A previous tighter tolerance may have narrowed capture, and a previous
  // wider one may have widened reopen. Preserve only reachable tuning values.
  result->capture_position_m = std::clamp(saved.capture_position_m,
      std::min(0.02, factory.capture_position_m), result->capture_position_m);
  result->capture_yaw_rad = std::clamp(saved.capture_yaw_rad,
      std::min(0.5 * std::acos(-1.0) / 180.0, factory.capture_yaw_rad), result->capture_yaw_rad);
  result->reopen_position_m = std::clamp(saved.reopen_position_m,
      result->reopen_position_m, std::max(result->reopen_position_m, 1.5 * 0.30));
  result->reopen_yaw_rad = std::clamp(saved.reopen_yaw_rad,
      result->reopen_yaw_rad, std::max(result->reopen_yaw_rad, 1.5 * (20.0 * (std::acos(-1.0) / 180.0))));
  result->min_linear_m_s = std::clamp(saved.min_linear_m_s,
      std::min(0.05, factory.min_linear_m_s), result->min_linear_m_s);
  result->min_yaw_rad_s = std::clamp(saved.min_yaw_rad_s,
      std::min(5.0 * std::acos(-1.0) / 180.0, factory.min_yaw_rad_s), result->min_yaw_rad_s);
  DockValidate(*result);
  return *result;
}

inline std::string DockConfigYaml(const DockConfig& c) {
  std::ostringstream o;
  o.precision(std::numeric_limits<double>::max_digits10);
  o << "# Auto-dock (Reposition) target and limits for PpDockController.\n"
       "# Written by the Runner after Console tuning; see docs/operations.\n"
    << "target:\n  x: " << c.target_x << "\n  y: " << c.target_y << "\n  yaw: " << c.target_yaw << "\n"
    << "capture:\n  position_m: " << c.capture_position_m << "\n  yaw_rad: " << c.capture_yaw_rad << "\n"
    << "tolerance:\n  position_m: " << c.position_tolerance_m << "\n  yaw_rad: " << c.yaw_tolerance_rad << "\n"
    << "reopen:\n  position_m: " << c.reopen_position_m << "\n  yaw_rad: " << c.reopen_yaw_rad << "\n"
    << "gains:\n  xy: " << c.gain_xy << "\n  yaw: " << c.gain_yaw << "\n"
    << "limits:\n  forward_m_s: " << c.forward_m_s << "\n  backward_m_s: " << c.backward_m_s
    << "\n  lateral_m_s: " << c.lateral_m_s << "\n  yaw_rad_s: " << c.yaw_rad_s
    << "\n  min_linear_m_s: " << c.min_linear_m_s << "\n  min_yaw_rad_s: " << c.min_yaw_rad_s << "\n"
    << "yaw_priority_rad: " << c.yaw_priority_rad << "\n"
    << "approach_distance_m: " << c.approach_distance_m << "\n"
    << "timing:\n  timeout_s: " << c.timeout_s << "\n  mocap_max_age_s: " << c.mocap_max_age_s
    << "\n  settle_hold_s: " << c.settle_hold_s << "\n  max_attempts: " << c.max_attempts
    << "\n  max_start_distance_m: " << c.max_start_distance_m << "\n";
  return o.str();
}

// Atomic replace: the lifecycle reads dock.yaml at the next START. Keeps the
// first pre-tuning file as dock.yaml.orig.
inline bool SaveDockConfig(const std::string& path, const DockConfig& c) {
  const std::string orig = path + ".orig";
  if (std::ifstream(path).good() && !std::ifstream(orig).good()) {
    std::ifstream src(path, std::ios::binary);
    std::ofstream dst(orig, std::ios::binary);
    if (src && dst) dst << src.rdbuf();
  }
  const std::string tmp = path + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    if (!out) return false;
    out << DockConfigYaml(c);
    if (!out.flush()) return false;
  }
  return std::rename(tmp.c_str(), path.c_str()) == 0;
}

}  // namespace a3_pingpong
