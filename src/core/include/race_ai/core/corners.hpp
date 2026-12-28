#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace race_ai::core {

enum class Zone {
  Straight,
  Brake,
  Corner,
  Apex,
  Accel,
};

struct Corner {
  int id = 0;
  int brake_start = 0;
  int turn_in = 0;
  int apex = 0;
  int exit = 0;
  char direction = 'L';
  double v_apex = 0.0;
  std::optional<int> next_brake_start;
  std::optional<int> accel_zone_start;
  std::optional<int> accel_zone_end;
  double accel_zone_length = 0.0;
  double accel_zone_gain = 0.0;
};

struct CornerSegmentation {
  std::vector<Corner> corners;
  std::vector<int> corner_id;
  std::vector<Zone> zone;
};

struct CornerSegmentationInput {
  bool closed = false;
  double ds = 0.0;
  std::vector<double> kappa;
  std::vector<double> v_cap;
  std::vector<double> v_lap;
  double v_top = 0.0;
  std::function<double(double)> a_drive;
  double boost_accel = 0.0;
};

CornerSegmentation SegmentCorners(const CornerSegmentationInput& input);
const char* ZoneName(Zone zone);

}  // namespace race_ai::core
