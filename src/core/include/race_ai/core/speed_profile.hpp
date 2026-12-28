#pragma once

#include <functional>
#include <vector>

namespace race_ai::core {

struct SpeedProfileInput {
  bool closed = false;
  double ds = 0.0;
  std::vector<double> kappa;
  double mu = 0.0;
  double a_brake = 0.0;
  std::function<double(double)> a_drive;
  double v_top = 0.0;
  // Optional speed-dependent grip, lateral limit = base + v2 * speed^2, never
  // above the maximum when one is given. When the base is zero the constant
  // mu * g limit is used.
  double lateral_base_mps2 = 0.0;
  double lateral_v2_per_m = 0.0;
  double lateral_max_mps2 = 0.0;
  // Share of full braking still available while cornering at the limit. Zero
  // keeps the friction ellipse.
  // Road curving down (negative) or up, per metre, or empty. Bends are planned
  // with the weight a crest leaves on the tyres; straights are not slowed.
  std::vector<double> rise;
  // Cornering speed at each sample as a multiple of what the grip above allows,
  // or empty. For corners known to take more or less than the rest.
  std::vector<double> pace;
  double trail_brake_floor = 0.0;
};

struct SpeedProfile {
  double gravity = 9.81;
  double a_lat_max = 0.0;
  std::vector<double> v_lat;
  std::vector<double> v_cap;
  std::vector<double> v_lap;
  double theoretical_lap_time = 0.0;
  double theoretical_lap_distance = 0.0;
};

SpeedProfile BakeSpeedProfile(const SpeedProfileInput& input);

}  // namespace race_ai::core
