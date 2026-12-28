#pragma once

#include "race_ai/core/racing_line.hpp"
#include "race_ai/core/track.hpp"

#include <vector>

namespace race_ai::core {

// The car the fastest line is worked out for.
struct FastLineOptions {
  double lateral_mps2 = 22.9;
  double brake_mps2 = 12.0;
  // Share of the brakes left while cornering at the limit.
  double trail_brake_floor = 0.0;
  // The car's full-throttle pull: a scale, and its top speed over 62 m/s.
  double drive_scale = 1.0;
  double top_speed_stretch = 1.0;
  // Speed lost to turning: this times (turning force in m/s2) squared, in m/s2.
  // Raced cars lose about 0.7 m/s2 at 20 m/s2.
  double turning_drag = 0.0020;
  double top_speed_mps = 75.0;
  // Grip follows the weight on the tyres: less over a crest, more in a dip. The
  // line then turns before or after a crest rather than on it.
  bool crests = true;
  // Seconds charged for steering quickly: the sum of (change of curvature per
  // metre) squared along the line, times this. Keeps the line drivable.
  double steering_cost = 300.0;
  double first_step_m = 0.8;
  double last_step_m = 0.05;
  int maximum_sweeps = 150;
};

struct FastLineReport {
  double seconds_before = 0.0;
  double seconds_after = 0.0;
  int sweeps = 0;
};

// How sharply the road curves up (a dip, positive) or down (a crest) along the
// course, per metre. A car at v has 1 + v * v * rise / 9.81 of its weight.
std::vector<double> RoadRise(const Centerline& centerline);

// Reshapes a racing line for the least lap time instead of the least curvature:
// brake straight, turn in later, and trade bend for speed where a straight
// follows. Stays inside the line's own bounds.
RacingLine BakeFastLine(const Centerline& centerline, RacingLine line,
                        const FastLineOptions& options,
                        FastLineReport* report = nullptr);

}  // namespace race_ai::core
