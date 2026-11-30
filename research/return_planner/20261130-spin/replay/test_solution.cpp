#include "hope_planner_cpp/return_spin/solution.hpp"
#include <array>
#include <cmath>
#include <cstdio>
using namespace hope_planner_cpp;
int main() {
  std::array<double, 20> row{};
  while (std::fread(row.data(), sizeof(double), row.size(), stdin) == row.size()) {
    StrikeTarget native;
    native.valid = true;
    native.strike_source_time_s = 123.456;
    native.ball_position = Vec3(0., -0.8, 0.25);
    native.ball_velocity = Vec3(row.data());
    native.ball_spin_rad_s = Vec3(row.data() + 3);
    native.predicted_bounces = int(row[6]);
    return_spin::Input input;
    input.in_domain = row[7];
    input.has_observation = row[8];
    input.lead = row[9];
    input.measured = Vec3(row.data() + 10);
    input.propagated = Vec3(row.data() + 13);
    input.calibrated = Vec3(row.data() + 16);
    const auto result = return_spin::effective_target(native, input);
    if (result.ball_position != native.ball_position || result.ball_velocity != native.ball_velocity ||
        result.strike_source_time_s != native.strike_source_time_s || result.valid != native.valid ||
        result.predicted_bounces != native.predicted_bounces) return 2;
    std::fwrite(result.ball_spin_rad_s.data(), sizeof(double), 3, stdout);
  }
}
