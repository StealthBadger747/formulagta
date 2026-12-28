#include "race_ai/core/corners.hpp"

#include <algorithm>
#include <cmath>

namespace race_ai::core {
namespace {

int Wrapped(int index, int count) { return ((index % count) + count) % count; }

int Neighbor(int index, int offset, int count, bool closed) {
  return closed ? Wrapped(index + offset, count)
                : std::min(count - 1, std::max(0, index + offset));
}

std::vector<int> LocalMinima(const std::vector<double>& values, int count,
                             bool closed,
                             const std::function<bool(int)>& predicate) {
  std::vector<int> candidates;
  for (int index = 0; index < count; ++index) {
    if (closed || (index > 0 && index < count - 1)) {
      const int previous = Neighbor(index, -1, count, closed);
      const int next = Neighbor(index, 1, count, closed);
      if (values[index] <= values[previous] && values[index] <= values[next] &&
          predicate(index)) {
        candidates.push_back(index);
      }
    }
  }

  std::vector<int> plateaus;
  for (int candidate : candidates) {
    if (!plateaus.empty()) {
      const int previous = plateaus.back();
      if (std::abs(values[candidate] - values[previous]) < 1e-9 &&
          Neighbor(previous, 1, count, closed) == candidate) {
        plateaus.back() = candidate;
        continue;
      }
    }
    plateaus.push_back(candidate);
  }
  return plateaus;
}

int FindTurnBoundary(const std::vector<double>& kappa, int apex, int direction,
                     int count, bool closed, double threshold) {
  int current = apex;
  for (int steps = 0; steps < count - 1; ++steps) {
    const int next = Neighbor(current, direction, count, closed);
    if (next == apex || std::abs(kappa[next]) <= threshold) {
      return current;
    }
    current = next;
  }
  return current;
}

double EstimateBoostGain(const CornerSegmentationInput& input, int start,
                         int end, int count, bool closed, double boost_accel) {
  if (end <= start || boost_accel <= 0.0) {
    return 0.0;
  }
  double base_speed = input.v_lap[start];
  double boosted_speed = input.v_lap[start];
  double gain = 0.0;
  for (int offset = 0; offset < end - start; ++offset) {
    const int index = closed ? Wrapped(start + offset, count) : start + offset;
    const int next = closed ? Wrapped(index + 1, count) : index + 1;
    const double base_drive =
        input.a_drive ? std::max(0.0, input.a_drive(base_speed)) : 0.0;
    const double boosted_drive =
        input.a_drive ? std::max(0.0, input.a_drive(boosted_speed)) : 0.0;
    const double base_next =
        std::max(1e-3, std::min(input.v_cap[next],
                                std::sqrt(base_speed * base_speed +
                                          2.0 * base_drive * input.ds)));
    const double boosted_next =
        std::max(1e-3,
                 std::min(input.v_cap[next],
                          std::sqrt(boosted_speed * boosted_speed +
                                    2.0 * (boosted_drive + boost_accel) * input.ds)));
    gain += input.ds / ((base_speed + base_next) / 2.0) -
            input.ds / ((boosted_speed + boosted_next) / 2.0);
    base_speed = base_next;
    boosted_speed = boosted_next;
  }
  return std::max(0.0, gain);
}

}  // namespace

CornerSegmentation SegmentCorners(const CornerSegmentationInput& input) {
  const int count = static_cast<int>(input.kappa.size());
  CornerSegmentation result;
  const std::vector<int> apex_indices =
      LocalMinima(input.v_cap, count, input.closed, [&](int index) {
        return input.v_cap[index] < 0.9 * input.v_top;
      });
  for (std::size_t corner_index = 0; corner_index < apex_indices.size();
       ++corner_index) {
    const int apex = apex_indices[corner_index];
    int brake_start = apex;
    for (int walked = 0; walked < count - 1; ++walked) {
      const int previous = Neighbor(brake_start, -1, count, input.closed);
      if (input.v_cap[previous] > input.v_cap[brake_start] + 0.05) {
        brake_start = previous;
      } else {
        break;
      }
    }
    const double threshold = 0.2 * std::abs(input.kappa[apex]);
    Corner corner;
    corner.id = static_cast<int>(corner_index);
    corner.brake_start = brake_start;
    corner.turn_in =
        FindTurnBoundary(input.kappa, apex, -1, count, input.closed, threshold);
    corner.apex = apex;
    corner.exit =
        FindTurnBoundary(input.kappa, apex, 1, count, input.closed, threshold);
    corner.direction = input.kappa[apex] >= 0.0 ? 'L' : 'R';
    corner.v_apex = input.v_cap[apex];
    result.corners.push_back(corner);
  }

  std::vector<int> by_position(result.corners.size());
  for (std::size_t index = 0; index < by_position.size(); ++index) {
    by_position[index] = static_cast<int>(index);
  }
  std::stable_sort(by_position.begin(), by_position.end(),
                   [&](int left, int right) {
                     return result.corners[left].apex <
                            result.corners[right].apex;
                   });
  for (std::size_t position = 0; position < by_position.size(); ++position) {
    const int current = by_position[position];
    const int next = by_position[(position + 1) % by_position.size()];
    result.corners[current].next_brake_start =
        next != current ? result.corners[next].brake_start
                        : input.closed ? result.corners[current].brake_start
                                       : count - 1;
  }

  for (Corner& corner : result.corners) {
    int start = Neighbor(corner.exit, 1, count, input.closed);
    const int finish = *corner.next_brake_start;
    int walked = 0;
    while (start != finish && walked < count) {
      if (input.v_lap[start] < input.v_cap[start] - 0.5) {
        break;
      }
      start = Neighbor(start, 1, count, input.closed);
      ++walked;
    }
    int end = start;
    walked = 0;
    while (end != finish && walked < count) {
      const int next = Neighbor(end, 1, count, input.closed);
      if (next == finish || input.v_lap[next] >= input.v_cap[next] - 0.5) {
        break;
      }
      end = next;
      ++walked;
    }
    if (input.v_lap[start] < input.v_cap[start] - 0.5 && start != finish) {
      corner.accel_zone_start = start;
      corner.accel_zone_end = end;
      corner.accel_zone_length = (walked + 1) * input.ds;
      corner.accel_zone_gain = EstimateBoostGain(
          input, start, Neighbor(end, 1, count, input.closed), count,
          input.closed, input.boost_accel);
    }
  }

  result.corner_id.assign(static_cast<std::size_t>(count), -1);
  result.zone.assign(static_cast<std::size_t>(count), Zone::Straight);
  for (const Corner& corner : result.corners) {
    int index = corner.brake_start;
    int walked = 0;
    while (walked < count) {
      result.corner_id[index] = corner.id;
      if (index == corner.brake_start) {
        result.zone[index] = Zone::Brake;
      } else if (index == corner.apex) {
        result.zone[index] = Zone::Apex;
      } else {
        result.zone[index] = Zone::Corner;
      }
      if (index == corner.exit) {
        break;
      }
      index = Neighbor(index, 1, count, input.closed);
      ++walked;
    }
    if (corner.accel_zone_start.has_value()) {
      index = *corner.accel_zone_start;
      while (true) {
        result.zone[index] = Zone::Accel;
        result.corner_id[index] = corner.id;
        if (index == *corner.accel_zone_end) {
          break;
        }
        index = Neighbor(index, 1, count, input.closed);
      }
    }
  }
  return result;
}

const char* ZoneName(Zone zone) {
  switch (zone) {
    case Zone::Straight:
      return "straight";
    case Zone::Brake:
      return "brake";
    case Zone::Corner:
      return "corner";
    case Zone::Apex:
      return "apex";
    case Zone::Accel:
      return "accel";
  }
  return "straight";
}

}  // namespace race_ai::core
