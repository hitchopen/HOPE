#pragma once
#include "a3_pingpong/pp_humanlike_contract.hpp"
#include "a3_pingpong/pp_joint_limits.hpp"

namespace a3_pingpong {

// A3 pingpong MJCF, SDK left then right, including the asymmetric hand loads.
// All seven hinges intersect their link origins. COMs are in the link frame.
struct ArmLink {
  Eigen::Vector3d offset, center;
  double mass;
};
inline const std::array<ArmLink, 14> kArmLinks{{
    {{0.0303, 0.148225, 0.283818}, {0.00096906, 0.0547743, 0.00016529}, 1.01945},
    {{0, 0.059, 0}, {5.07e-06, 0.00923692, -0.0865874}, 0.890486},
    {{0, 0.01, -0.1475}, {0.00426502, -0.00144977, -0.0890828}, 0.999559},
    {{0.01, 0, -0.1325}, {0.0776011, -0.00121006, -0.0104096}, 0.712044},
    {{0.129, 0, -0.01}, {0.0209014, -0.00032839, 1.007e-05}, 0.19186},
    {{0.06, 0, 0}, {0.022825, -0.00080274, -0.0007711}, 0.567464},
    {{0.046, 0, 0}, {0.0844695, -0.00290885, 0.00282383}, 0.280678},
    {{0.0303, -0.148225, 0.283818}, {0.00097159, -0.0547742, 0.00018343}, 1.01942},
    {{0, -0.059, 0}, {0.00014979, -0.00929496, -0.0864344}, 0.890169},
    {{0, -0.01, -0.1475}, {0.00413428, 0.00146128, -0.0895327}, 0.998599},
    {{0.01, 0, -0.133}, {0.0776546, 0.00122539, -0.0103208}, 0.711878},
    {{0.129, 0, -0.01}, {0.0209014, 0.00032839, -1.007e-05}, 0.19186},
    {{0.06, 0, 0}, {0.022825, 0.00080274, 0.0007711}, 0.567464},
    {{0.046, 0, 0}, {0.122051, 0.0130427, -0.0168065}, 0.577299},
}};
using ArmVector = Eigen::Matrix<double, 14, 1>;

inline ArmVector ArmGravitySupport(const robot_io::RobotState& state) {
  using V = Eigen::Vector3d;
  using Rotation = Eigen::AngleAxisd;
  const auto& q = state.q;
  const auto& imu = state.imu_quat_wxyz;
  Eigen::Quaterniond torso = Eigen::Quaterniond(imu[0], imu[1], imu[2], imu[3]).normalized()
      * Rotation(q[0], V::UnitZ()) * Rotation(q[1], V::UnitX()) * Rotation(q[2], V::UnitY());
  const V up = torso.conjugate() * V(0, 0, 9.81);
  const std::array<V, 7> axis{V::UnitY(), V::UnitX(), V::UnitZ(), V::UnitY(), V::UnitX(), V::UnitY(), V::UnitZ()};
  ArmVector support;
  for (int start : {0, 7}) {
    Eigen::Matrix3d frame = Eigen::Matrix3d::Identity();
    V origin = V::Zero();
    std::array<V, 7> pivots, axes, centers;
    for (int j = 0; j < 7; ++j) {
      const auto& link = kArmLinks[start + j];
      origin += frame * link.offset;
      if (j < 2) {
        const double mount = 2 * std::atan2(.0436194, .999048);
        frame *= Rotation((start == 0 ? 1 : -1) * (j == 0 ? mount : -mount), V::UnitX()).toRotationMatrix();
      }
      pivots[j] = origin;
      axes[j] = frame * axis[j];
      frame *= Rotation(q[5 + start + j], axis[j]).toRotationMatrix();
      centers[j] = origin + frame * link.center;
    }
    V first_moment = V::Zero();
    double mass = 0;
    for (int j = 6; j >= 0; --j) {
      const double m = kArmLinks[start + j].mass;
      mass += m;
      first_moment += m * centers[j];
      support[start + j] = axes[j].dot((first_moment - mass * pivots[j]).cross(up));
    }
  }
  return support;
}

// Stick at the last measured pose. Sustained deflection in one direction lets
// that joint yield; separated short gait impulses do not accumulate as input.
class ArmGuidance {
 public:
  void Reset() { initialized_ = false; }

  void Apply(const robot_io::RobotState& s, const HumanLike25Parameters& p, double dt,
             robot_io::RobotCommand& c) {
    // Virtual detent effort in Nm, shoulder pitch/roll/yaw, elbow and wrist.
    constexpr std::array<double, 7> breakaway_nm{3.4, 3.4, 1.7, 1.6, 1.0, .65, .55};
    constexpr double kSustainedSeconds = .10;
    constexpr double kFollowSeconds = .035;
    constexpr double kMaxFollowRadPerSecond = .65;
    constexpr double kQuietSeconds = .12;
    if (s.q.size() != 31 || s.dq.size() != 31 || !s.q.allFinite() || !s.dq.allFinite() ||
        !s.imu_quat_wxyz.allFinite() || std::abs(s.imu_quat_wxyz.norm() - 1) > .02 ||
        !(dt > 0 && dt <= .05)) throw std::runtime_error("invalid arm guidance sample");
    if (!initialized_) {
      reference_ = s.q.segment<14>(5);
      dwell_.setZero();
      quiet_.setZero();
      direction_.fill(0);
      blocked_.fill(false);
      initialized_ = true;
    }
    const double follow = 1.0 - std::exp(-dt / kFollowSeconds);
    const double max_step = kMaxFollowRadPerSecond * dt;
    const auto gravity = ArmGravitySupport(s);
    for (int i = 0; i < 14; ++i) {
      const int j = 5 + i;
      const double lo = std::max(kSdkJointPosLo[j], p.lower[j]);
      const double hi = std::min(kSdkJointPosHi[j], p.upper[j]);
      if (lo > hi) throw std::runtime_error("arm guidance joint ranges do not overlap");
      const double measured = std::clamp(s.q[j], lo, hi);
      reference_[i] = std::clamp(reference_[i], lo, hi);
      const double delta = measured - reference_[i];
      const double kp = std::min(c.kp[j], .80 * p.kp[j]);
      const double down_load = delta * gravity[i] < 0 ? .35 * std::abs(gravity[i]) : 0.;
      const double threshold = std::max(.048, (breakaway_nm[i % 7] + down_load) / std::max(1., kp));
      if (blocked_[i]) {
        // A persistent load must unload before it can start another gesture.
        quiet_[i] = std::abs(delta) < .45 * threshold && std::abs(s.dq[j]) < .12 ? quiet_[i] + dt : 0.;
        if (quiet_[i] >= kQuietSeconds) { blocked_[i] = false; quiet_[i] = 0.; }
      } else if (direction_[i] == 0) {
        if (std::abs(delta) < threshold || dwell_[i] * delta < 0.) dwell_[i] = 0.;
        if (std::abs(delta) >= threshold) dwell_[i] += std::copysign(dt, delta);
        if (std::abs(dwell_[i]) >= kSustainedSeconds) {
          direction_[i] = delta > 0 ? 1 : -1;
          onset_[i] = reference_[i];
          duration_[i] = 0.;
        }
      } else {
        const int sign = direction_[i];
        const double drive = sign * delta - .60 * threshold;
        // Preserve a restoring load while yielding. Stop as soon as the
        // deflection unloads, even if measured joint velocity is still nonzero.
        if (drive <= 0. || duration_[i] >= 1.5 || std::abs(reference_[i] - onset_[i]) >= .35) {
          blocked_[i] = duration_[i] >= 1.5 || std::abs(reference_[i] - onset_[i]) >= .35;
          direction_[i] = 0;
          dwell_[i] = quiet_[i] = 0.;
        } else {
          reference_[i] += sign * std::min({drive * follow, max_step,
              .35 - std::abs(reference_[i] - onset_[i])});
          duration_[i] += dt;
        }
      }
      c.q_des[j] = reference_[i];
      c.dq_des[j] = 0;
      const double kd = std::min(c.kd[j], p.kd[j]);
      const double limit = p.torque[j];
      c.tau_ff[j] = std::clamp(gravity[i], -.75 * limit, .75 * limit);
      const double impedance = kp * (reference_[i] - s.q[j]) - kd * s.dq[j];
      const double room = limit - std::abs(c.tau_ff[j]);
      const double scale = std::abs(impedance) > room ? room / std::abs(impedance) : 1.;
      c.kp[j] = kp * scale;
      c.kd[j] = kd * scale;
    }
  }

 private:
  bool initialized_ = false;
  ArmVector reference_, dwell_, quiet_;
  ArmVector onset_, duration_;
  std::array<int, 14> direction_{};
  std::array<bool, 14> blocked_{};
};
} // namespace a3_pingpong
