#pragma once

#include "race_ai/core/math.hpp"
#include "race_ai/core/track.hpp"

#include <optional>

namespace race_ai::core {

struct Projection {
  double s = 0.0;
  double n = 0.0;
  double x = 0.0;
  double y = 0.0;
  double distance_to_centerline_m = 0.0;
  double delta_s = 0.0;
};

Projection ProjectToCenterline(const Centerline& centerline, const Vec2& position,
                               std::optional<double> hint_s = std::nullopt,
                               int window_samples = 24);

}  // namespace race_ai::core
