#include "race_ai/core/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace race_ai::core {
namespace {

constexpr double kGravity = 9.81;

double DriveAt(const std::function<double(double)>& drive, double speed) {
  return drive ? std::max(0.0, drive(speed)) : 0.0;
}

// Over a crest only bends tighter than this (300 m) are planned slower.
constexpr double kCrestBendKappa = 1.0 / 300.0;

}  // namespace

SpeedProfile BakeSpeedProfile(const SpeedProfileInput& input) {
  const int count = static_cast<int>(input.kappa.size());
  SpeedProfile result;
  result.gravity = kGravity;
  const bool speed_grip = input.lateral_base_mps2 > 0.0;
  const double grip_base =
      speed_grip ? input.lateral_base_mps2 : input.mu * kGravity;
  const double grip_v2 =
      speed_grip ? std::max(0.0, input.lateral_v2_per_m) : 0.0;
  const double grip_max = speed_grip && input.lateral_max_mps2 > 0.0
                              ? std::max(grip_base, input.lateral_max_mps2)
                              : std::numeric_limits<double>::infinity();
  const auto lateral_limit = [&](double speed) {
    return std::min(grip_max, grip_base + grip_v2 * speed * speed);
  };
  const bool has_pace = input.pace.size() == input.kappa.size();
  // The sideways load a corner is planned for goes with its speed squared.
  const auto load_share = [&](int index) {
    return has_pace ? input.pace[index] * input.pace[index] : 1.0;
  };
  result.a_lat_max = grip_base;
  result.v_lat.resize(input.kappa.size());
  result.v_cap.resize(input.kappa.size());
  for (int index = 0; index < count; ++index) {
    const double curvature = std::max(std::abs(input.kappa[index]), 1e-4);
    double net_curvature = curvature - grip_v2;
    if (index < static_cast<int>(input.rise.size()) &&
        input.rise[index] < 0.0 && curvature > kCrestBendKappa) {
      net_curvature -= grip_base * input.rise[index] / kGravity;
    }
    double speed = net_curvature > 1e-6
                       ? std::min(input.v_top,
                                  std::sqrt(grip_base / net_curvature))
                       : input.v_top;
    speed = std::min(speed, std::sqrt(grip_max / curvature));
    if (has_pace) {
      // From the corner's own limit, which may lie above the top speed.
      const double limit =
          net_curvature > 1e-6
              ? std::min(std::sqrt(grip_base / net_curvature),
                         std::sqrt(grip_max / curvature))
              : std::sqrt(grip_max / curvature);
      speed = std::min(input.v_top, limit * input.pace[index]);
    }
    result.v_lat[index] = speed;
    result.v_cap[index] = speed;
  }

  const int cap_passes = input.closed ? 2 : 1;
  for (int pass = 0; pass < cap_passes; ++pass) {
    const int start = input.closed ? count - 1 : count - 2;
    for (int index = start; index >= 0; --index) {
      const int next = input.closed ? (index + 1) % count : index + 1;
      const double lateral = (result.v_cap[next] * result.v_cap[next] *
                              std::abs(input.kappa[next])) /
                             (lateral_limit(result.v_cap[next]) *
                              load_share(next));
      const double brake =
          input.a_brake *
          std::max(input.trail_brake_floor,
                   std::sqrt(std::max(0.0, 1.0 - lateral * lateral)));
      result.v_cap[index] = std::min(
          result.v_cap[index],
          std::sqrt(result.v_cap[next] * result.v_cap[next] +
                    2.0 * brake * input.ds));
    }
  }

  result.v_lap = result.v_cap;
  const int lap_passes = input.closed ? 2 : 1;
  for (int pass = 0; pass < lap_passes; ++pass) {
    const int start = input.closed ? 0 : 1;
    for (int index = start; index < count; ++index) {
      const int previous = input.closed ? (index - 1 + count) % count : index - 1;
      const double lateral =
          (result.v_lap[previous] * result.v_lap[previous] *
           std::abs(input.kappa[previous])) /
          lateral_limit(result.v_lap[previous]);
      const double traction = lateral_limit(result.v_lap[previous]) *
                              std::sqrt(std::max(0.0, 1.0 - lateral * lateral));
      const double acceleration =
          std::min(DriveAt(input.a_drive, result.v_lap[previous]), traction);
      result.v_lap[index] = std::min(
          result.v_lap[index],
          std::sqrt(result.v_lap[previous] * result.v_lap[previous] +
                    2.0 * acceleration * input.ds));
    }
  }

  const int segment_count = input.closed ? count : count - 1;
  for (int index = 0; index < segment_count; ++index) {
    const int next = (index + 1) % count;
    const double mean_speed = (result.v_lap[index] + result.v_lap[next]) / 2.0;
    if (mean_speed > 1e-9) {
      result.theoretical_lap_time += input.ds / mean_speed;
      result.theoretical_lap_distance += input.ds;
    }
  }
  return result;
}

}  // namespace race_ai::core
