#pragma once

#include "race_ai/core/math.hpp"
#include "race_ai/core/track.hpp"

#include <vector>

namespace race_ai::core {

struct RacingLineOptions {
  double vehicle_half_width_m = 0.0;
  double edge_margin_m = 0.0;
  std::vector<int> levels;
  int iterations_per_level = 0;
};

struct RacingLine {
  std::vector<double> lower;
  std::vector<double> upper;
  double margin = 0.0;
  std::vector<Vec2> points;
  std::vector<double> offsets;
  std::vector<double> kappa;
};

RacingLine BakeRacingLine(const Centerline& centerline,
                          const RacingLineOptions& options);

}  // namespace race_ai::core
