#pragma once
#include "input.hpp"

namespace hope_planner_cpp::return_spin {
// Fitted on USB takes 1–6. Coordinates: flight direction, transverse, vertical.
// Each row takes prior, observation, propagated increment and horizontal speed.
inline constexpr double coefficients[2][3][4] = {
    {{0.85470310897627788, 0.28415075080742092, 0.011707732665969466, 0}, {0.58833434211706492, 0.60248660146235489, -0.19243928463965534, -0.16269801653084479}, {0.14724344195302103, 0.87658197939330262, 0, 0}},
    {{0.68227657895199567, -0.10327094338981795, -0.19912230431979472, 0}, {0.11462350017574041, 0.36305900979907568, -0.23541674060805917, -0.25118533306024954}, {1.3739436103005791, -0.66819884754842807, 0, 0}}
};

inline StrikeTarget effective_target(const StrikeTarget& native, const Input& input) {
  StrikeTarget effective = native;
  if (!input.in_domain || native.predicted_bounces < 0 || native.predicted_bounces > 1)
    return effective;
  effective.ball_spin_rad_s = input.calibrated;
  const double weight = 0.5 * std::clamp((input.lead - 0.07) / 0.08, 0., 1.) *
                        std::clamp((0.40 - input.lead) / 0.12, 0., 1.);
  if (!input.has_observation || weight == 0.) return effective;
  const double speed = native.ball_velocity.head<2>().norm();
  if (speed <= 1e-8 || !std::isfinite(speed)) return native;
  constexpr double tau = 6.2831853071795864769;
  const Vec3 along(native.ball_velocity.x() / speed, native.ball_velocity.y() / speed, 0.);
  const std::array<Vec3, 3> axes{along, Vec3::UnitZ().cross(along), Vec3::UnitZ()};
  for (int i = 0; i < 3; ++i) {
    const auto& row = coefficients[native.predicted_bounces][i];
    const double prior = axes[i].dot(input.calibrated) / tau;
    const double measured = axes[i].dot(input.measured) / tau;
    const double increment = axes[i].dot(input.propagated - input.measured) / tau;
    const double fit = row[0] * prior + row[1] * measured + row[2] * increment + row[3] * speed;
    effective.ball_spin_rad_s += axes[i] * (tau * weight * std::clamp(fit - prior, -18., 18.));
  }
  return effective.ball_spin_rad_s.allFinite() ? effective : native;
}
}  // namespace hope_planner_cpp::return_spin
