#pragma once

#include "race_ai/core/json.hpp"

#include <string>
#include <vector>

namespace race_ai::core {

struct Checkpoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double width_left = 0.0;
  double width_right = 0.0;
};

struct Track {
  std::string id;
  std::string name;
  bool closed = false;
  std::vector<Checkpoint> checkpoints;
};

struct CenterlineSample {
  double s = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w_l = 0.0;
  double w_r = 0.0;
  double t_x = 0.0;
  double t_y = 0.0;
  double n_x = 0.0;
  double n_y = 0.0;
  // Paved further out than the widths, on the same sides. Not road of this
  // stretch, but a junction the course drives across at another time, so nothing
  // stands there. Only for getting round vehicles standing in the way.
  double open_l = 0.0;
  double open_r = 0.0;
};

struct Centerline {
  std::string id;
  std::string name;
  bool closed = false;
  double length = 0.0;
  double requested_spacing_m = 0.0;
  double ds = 0.0;
  std::vector<CenterlineSample> samples;
};

Centerline BuildCenterline(const Track& track, double requested_spacing_m = 2.0);
Track TrackFromJson(const JsonValue& value);

}  // namespace race_ai::core
