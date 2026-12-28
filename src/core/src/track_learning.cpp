#include "race_ai/core/track_learning.hpp"

#include "race_ai/core/curvature.hpp"
#include "race_ai/core/driver_policy.hpp"
#include "race_ai/core/fast_line.hpp"
#include "race_ai/core/racing_line.hpp"
#include "race_ai/core/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace race_ai::core {

namespace {

// Lowers a speed plan to a ceiling, and the approach to it so that it can be
// reached under braking. Does nothing without a ceiling.
void ApplySpeedLimit(const std::vector<double>& limit, bool closed, double ds,
                     double decel, std::vector<double>* v_cap) {
  if (limit.empty() || limit.size() != v_cap->size()) return;
  const int count = static_cast<int>(limit.size());
  for (int index = 0; index < count; ++index) {
    double& speed = (*v_cap)[static_cast<std::size_t>(index)];
    speed = std::min(speed,
                     std::max(0.0, limit[static_cast<std::size_t>(index)]));
  }
  for (int step = (closed ? 2 : 1) * count - 1; step >= 0; --step) {
    const int index = step % count;
    if (!closed && index == count - 1) continue;
    const double next = (*v_cap)[static_cast<std::size_t>((index + 1) % count)];
    double& speed = (*v_cap)[static_cast<std::size_t>(index)];
    speed = std::min(speed, std::sqrt(next * next + 2.0 * decel * ds));
  }
}

// Averages a line's bend over this far to each side (raised cosine).
std::vector<double> AverageBend(const std::vector<double>& kappa, bool closed,
                                double ds, double half_width_m) {
  const int count = static_cast<int>(kappa.size());
  const int reach = static_cast<int>(std::lround(half_width_m / ds));
  if (reach < 1 || count < 2 * reach + 3) return kappa;
  std::vector<double> average(kappa.size());
  for (int index = 0; index < count; ++index) {
    double sum = 0.0;
    double weights = 0.0;
    for (int offset = -reach; offset <= reach; ++offset) {
      int at = index + offset;
      if (closed) {
        at = ((at % count) + count) % count;
      } else if (at < 0 || at >= count) {
        continue;
      }
      const double weight = 0.5 + 0.5 * std::cos(kPi * offset / (reach + 1.0));
      sum += weight * kappa[static_cast<std::size_t>(at)];
      weights += weight;
    }
    average[static_cast<std::size_t>(index)] = sum / weights;
  }
  return average;
}

// Raises a plan to a floor. The floor is a speed cars were seen to brake down to
// and turn at, so the raised plan can be driven as well.
void ApplySpeedFloor(const std::vector<double>& floor,
                     std::vector<double>* v_cap) {
  if (floor.size() != v_cap->size()) return;
  for (std::size_t index = 0; index < floor.size(); ++index) {
    (*v_cap)[index] = std::max((*v_cap)[index], floor[index]);
  }
}

// A car the floor is held to brakes with this share of its turning force, and
// its line is judged over this far to each side.
constexpr double kFloorBrakeShare = 16.0 / 26.0;
constexpr double kFloorBendM = 8.0;
constexpr double kFloorTopMps = 120.0;
constexpr double kGravity = 9.81;

}  // namespace

std::vector<double> SmoothStraights(const Centerline& centerline,
                                    const std::vector<double>& offsets,
                                    double smooth_m, double margin_m) {
  // A road that bends less than this over the smoothing length is straight, and
  // one that bends more than the second figure is a bend (1/m).
  constexpr double kStraight = 0.0012;
  constexpr double kBend = 0.0027;
  constexpr double kMostMoveM = 0.8;
  const int count = static_cast<int>(offsets.size());
  const int reach =
      static_cast<int>(std::lround(smooth_m / std::max(0.1, centerline.ds)));
  if (offsets.size() != centerline.samples.size() || reach < 2 ||
      count < 4 * reach + 3) {
    return offsets;
  }
  std::vector<Vec2> points;
  points.reserve(offsets.size());
  for (int index = 0; index < count; ++index) {
    const CenterlineSample& at =
        centerline.samples[static_cast<std::size_t>(index)];
    const double offset = offsets[static_cast<std::size_t>(index)];
    points.push_back(Vec2{at.x + offset * at.n_x, at.y + offset * at.n_y});
  }
  const std::vector<double> bend =
      AverageBend(ComputeCurvature(points, centerline.closed),
                  centerline.closed, centerline.ds, smooth_m);
  std::vector<Vec2> averaged = points;
  std::vector<double> share(offsets.size(), 0.0);
  for (int index = 0; index < count; ++index) {
    if (!centerline.closed && (index < reach || index >= count - reach)) {
      continue;
    }
    double weights = 0.0;
    double x = 0.0;
    double y = 0.0;
    double sharpest = 0.0;
    for (int step = -reach; step <= reach; ++step) {
      const std::size_t at =
          static_cast<std::size_t>(((index + step) % count + count) % count);
      const double weight = 0.5 + 0.5 * std::cos(kPi * step / (reach + 1.0));
      weights += weight;
      x += weight * points[at].x;
      y += weight * points[at].y;
      sharpest = std::max(sharpest, std::abs(bend[at]));
    }
    averaged[static_cast<std::size_t>(index)] =
        Vec2{x / weights, y / weights};
    share[static_cast<std::size_t>(index)] =
        Clamp((kBend - sharpest) / (kBend - kStraight), 0.0, 1.0);
  }
  // From the straight to the bend over the same length. Within a few metres it
  // left a kink there, which the speed plan then braked for. The share is zero
  // up to that far from a bend, so the bend itself still keeps its line.
  share = AverageBend(share, centerline.closed, centerline.ds, smooth_m);
  std::vector<double> moved = offsets;
  for (int index = 0; index < count; ++index) {
    const std::size_t own = static_cast<std::size_t>(index);
    if (!(share[own] > 0.0) || (!centerline.closed &&
                                (index < reach || index >= count - reach))) {
      continue;
    }
    // How far the averaged line is, measured across the line. The normals of a
    // recorded road wobble by a few degrees, and the averaged points lie a
    // little further along: measured along those normals, millimetres of error
    // looked like a bend.
    const Vec2& before = averaged[static_cast<std::size_t>((index - 1 + count) %
                                                           count)];
    const Vec2& after = averaged[static_cast<std::size_t>((index + 1) % count)];
    const double across_x = -(after.y - before.y);
    const double across_y = after.x - before.x;
    const CenterlineSample& sample = centerline.samples[own];
    const double facing = across_x * sample.n_x + across_y * sample.n_y;
    if (std::abs(facing) < 0.5 * std::hypot(across_x, across_y)) continue;
    const double shift = ((averaged[own].x - points[own].x) * across_x +
                          (averaged[own].y - points[own].y) * across_y) /
                         facing;
    const double low = std::min(offsets[own], -sample.w_l + margin_m);
    const double high = std::max(offsets[own], sample.w_r - margin_m);
    moved[own] = Clamp(
        offsets[own] + share[own] * Clamp(shift, -kMostMoveM, kMostMoveM), low,
        high);
  }
  return moved;
}

PlannedPath BakePath(Centerline centerline, const PathBakeOptions& options) {
  RacingLineOptions line_options;
  line_options.vehicle_half_width_m = options.vehicle_half_width_m;
  line_options.edge_margin_m = options.edge_margin_m;
  line_options.levels = {16, 8, 4, 2, 1};
  line_options.iterations_per_level = 100;
  RacingLine racing_line;
  if (options.line_offsets.size() == centerline.samples.size() &&
      !centerline.samples.empty()) {
    const double margin = options.vehicle_half_width_m + options.edge_margin_m;
    std::vector<Vec2> points;
    points.reserve(centerline.samples.size());
    for (std::size_t index = 0; index < centerline.samples.size(); ++index) {
      const CenterlineSample& sample = centerline.samples[index];
      const double low = std::min(0.0, -sample.w_l + margin);
      const double high = std::max(0.0, sample.w_r - margin);
      const double offset = Clamp(options.line_offsets[index], low, high);
      racing_line.offsets.push_back(offset);
      points.push_back(Vec2{sample.x + offset * sample.n_x,
                            sample.y + offset * sample.n_y});
    }
    racing_line.kappa = ComputeCurvature(points, centerline.closed);
  } else {
    racing_line = BakeRacingLine(centerline, line_options);
  }
  if (options.straight_smooth_m > 0.0) {
    racing_line.offsets = SmoothStraights(
        centerline, racing_line.offsets, options.straight_smooth_m,
        options.vehicle_half_width_m + options.edge_margin_m);
    std::vector<Vec2> points;
    points.reserve(centerline.samples.size());
    for (std::size_t index = 0; index < centerline.samples.size(); ++index) {
      const CenterlineSample& at = centerline.samples[index];
      points.push_back(Vec2{at.x + racing_line.offsets[index] * at.n_x,
                            at.y + racing_line.offsets[index] * at.n_y});
    }
    racing_line.kappa = ComputeCurvature(points, centerline.closed);
  }

  SpeedProfileInput profile_options;
  profile_options.closed = centerline.closed;
  profile_options.ds = centerline.ds;
  profile_options.kappa = racing_line.kappa;
  profile_options.mu = options.grip_mu;
  profile_options.a_brake = options.brake_decel_mps2;
  const double drive_accel = options.drive_accel_mps2;
  const double top_speed = options.top_speed_mps;
  profile_options.a_drive = [drive_accel, top_speed](double speed) {
    return std::max(0.0, drive_accel * (1.0 - speed / top_speed));
  };
  profile_options.v_top = options.top_speed_mps;
  std::vector<double> floor = options.speed_floor_mps;
  if (options.speed_floor_grip_mps2 > 0.0 &&
      floor.size() == racing_line.kappa.size()) {
    SpeedProfileInput car = profile_options;
    car.kappa = AverageBend(racing_line.kappa, centerline.closed, centerline.ds,
                            kFloorBendM);
    car.mu = options.speed_floor_grip_mps2 / kGravity;
    car.a_brake = options.speed_floor_grip_mps2 * kFloorBrakeShare;
    car.v_top = kFloorTopMps;
    const std::vector<double> able = BakeSpeedProfile(car).v_cap;
    for (std::size_t index = 0; index < floor.size(); ++index) {
      floor[index] = std::min(floor[index], able[index]);
    }
  }
  SpeedProfile profile = BakeSpeedProfile(profile_options);
  ApplySpeedLimit(options.speed_limit_mps, centerline.closed, centerline.ds,
                  options.brake_decel_mps2, &profile.v_cap);
  ApplySpeedFloor(floor, &profile.v_cap);
  PlannedPath path(centerline, racing_line.offsets, racing_line.kappa, profile);

  SpeedProfileInput pace_options = profile_options;
  // Corner speed goes with the square root of grip.
  pace_options.mu = options.grip_mu * options.pace_corner_speed_scale *
                    options.pace_corner_speed_scale;
  pace_options.a_brake = options.pace_brake_decel_mps2;
  pace_options.trail_brake_floor =
      Clamp(options.pace_trail_brake_floor, 0.0, 1.0);
  pace_options.v_top = options.pace_top_speed_mps;
  if (options.crest_bend_share > 0.0) {
    pace_options.rise = RoadRise(centerline);
    for (double& rise : pace_options.rise) {
      rise *= Clamp(options.crest_bend_share, 0.0, 1.0);
    }
  }
  if (options.bend_average_m > 0.0) {
    pace_options.kappa = AverageBend(profile_options.kappa, centerline.closed,
                                     centerline.ds, options.bend_average_m);
  }
  const double pace_top = options.pace_top_speed_mps;
  pace_options.a_drive = [drive_accel, pace_top](double speed) {
    return std::max(0.0, drive_accel * (1.0 - speed / pace_top));
  };
  const bool has_corner_pace =
      options.corner_pace.size() == centerline.samples.size() &&
      !centerline.samples.empty();
  if (has_corner_pace) {
    const double share = Clamp(options.corner_pace_company, 0.0, 1.0);
    pace_options.pace = options.corner_pace;
    for (double& pace : pace_options.pace) {
      if (pace > 1.0) pace = 1.0 + share * (pace - 1.0);
    }
    if (options.company_pace.size() == centerline.samples.size()) {
      pace_options.pace = options.company_pace;
    }
  }
  std::vector<double> pace_cap = BakeSpeedProfile(pace_options).v_cap;
  ApplySpeedLimit(options.speed_limit_mps, centerline.closed, centerline.ds,
                  options.pace_brake_decel_mps2, &pace_cap);
  ApplySpeedFloor(floor, &pace_cap);
  path.SetPaceSpeedCap(std::move(pace_cap));

  if (options.pace_clear_gain > 0.0) {
    const double gain = Clamp(options.pace_clear_gain, 0.8, 1.8);
    SpeedProfileInput clear_options = pace_options;
    if (has_corner_pace) {
      clear_options.pace = options.corner_pace;
    } else {
      clear_options.mu *= gain;
    }
    clear_options.a_brake *= gain;
    std::vector<double> clear_cap = BakeSpeedProfile(clear_options).v_cap;
    ApplySpeedLimit(options.speed_limit_mps, centerline.closed, centerline.ds,
                    clear_options.a_brake, &clear_cap);
    ApplySpeedFloor(floor, &clear_cap);
    path.SetClearSpeedCap(std::move(clear_cap));
  }

  const bool easy = options.easy_corner_share > 0.0;
  SpeedProfileInput cautious_options = easy ? pace_options : profile_options;
  if (easy) {
    const double share = Clamp(options.easy_corner_share, 0.4, 1.0);
    cautious_options.mu *= share * share;
    cautious_options.a_brake *= Clamp(options.easy_brake_share, 0.2, 1.0);
  } else {
    cautious_options.mu = options.grip_mu *
                          options.cautious_corner_speed_scale *
                          options.cautious_corner_speed_scale;
    cautious_options.a_brake = options.cautious_brake_decel_mps2;
  }
  std::vector<double> cautious_cap = BakeSpeedProfile(cautious_options).v_cap;
  ApplySpeedLimit(options.speed_limit_mps, centerline.closed, centerline.ds,
                  cautious_options.a_brake, &cautious_cap);
  if (easy) {
    // One bad turn in the line must not stop him either.
    std::vector<double> slow_floor = floor;
    for (double& speed : slow_floor) {
      speed *= Clamp(options.easy_corner_share, 0.4, 1.0);
    }
    ApplySpeedFloor(slow_floor, &cautious_cap);
  }
  path.SetCautiousSpeedCap(std::move(cautious_cap));

  profile_options.lateral_base_mps2 = options.grip_lateral_base_mps2;
  profile_options.lateral_v2_per_m = options.grip_lateral_v2_per_m;
  profile_options.lateral_max_mps2 = options.grip_lateral_max_mps2;
  profile_options.a_brake = options.grip_brake_decel_mps2;
  profile_options.trail_brake_floor = options.grip_trail_brake_floor;
  std::vector<double> grip_cap = BakeSpeedProfile(profile_options).v_cap;
  ApplySpeedLimit(options.speed_limit_mps, centerline.closed, centerline.ds,
                  options.grip_brake_decel_mps2, &grip_cap);
  ApplySpeedFloor(floor, &grip_cap);
  path.SetGripSpeedCap(std::move(grip_cap));
  return path;
}

namespace {

// A car moves at most this far between two samples of the same race. Anything
// more is a respawn or a restart.
constexpr double kJumpM = 40.0;
constexpr double kMovingMps = 2.0;
// Cars that keep to the road are this close to the others' usual path.
constexpr double kUsualStrayM = 4.0;
// Cars further than this from the fitted line are off the course.
constexpr double kOffCourseM = 14.0;
constexpr double kLostM = 30.0;
// Two passes of one point count as a lap when the car is this close to it and
// pointing the same way.
constexpr double kLapCloseM = 14.0;
constexpr double kLapSettleM = 150.0;
// A rolling start keeps the whole field this close to one speed.
constexpr double kFormationMinimumMps = 8.0;
constexpr double kFormationSpreadMps = 4.0;
constexpr double kFormationDriftMps = 1.0;
constexpr double kFormationMaximumSec = 15.0;
// The field settles at the held speed within this long. A steady speed reached
// later is only cars driving.
constexpr int kFormationSettleSec = 6;
// Corners planned at or below this speed, which the field slowed for by this
// much, are used to judge grip.
constexpr double kCornerPlanMps = 52.0;
constexpr double kCornerSlowingMps = 2.5;
// Fastest-tenth corner speed of the base AI relative to the Gellhorn plan: the
// median of five corners (0.91 to 1.09) in the recorded Gellhorn race.
constexpr double kGellhornCornerSpeedRatio = 0.99;
constexpr double kMinimumGripScale = 0.25;
// Longest starting grid.
constexpr double kGridLengthM = 150.0;
// Road kept beyond the finish of a point-to-point course.
constexpr double kPastFinishM = 80.0;
// How far past the fastest tenth of the base AI our plan may go.
constexpr double kObservedSpeedShare = 1.30;
constexpr double kObservedSpeedSpareMps = 4.0;
// And how far short of it. Lower than this means the line is wrong, not the road.
constexpr double kObservedSpeedFloorShare = 0.88;
// The most plans a course may be practised with at once.
constexpr std::size_t kMostPracticePlans = 64;
// The most room a trial line may ask for on either side.
constexpr double kWidestRoomM = 15.0;
// A course file can ask for no floor in fast corners: it fades out over this
// range of the speeds seen there.
constexpr double kFloorFadesFromMps = 34.0;
constexpr double kFloorFadesOverMps = 4.0;
// A stretch of a new course takes its speed from the cars on full physics alone
// once this many of their positions fell on it.
constexpr std::size_t kFullPhysicsSamples = 3;
// Practised corner speeds a course file may ask for, against the pace plan's.
// A wet place never slows a car by more than this.
constexpr double kLeastWetPlaceShare = 0.7;
constexpr double kMinimumCornerPace = 0.50;
constexpr double kMaximumCornerPace = 1.40;

struct TracePoint {
  double t = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double speed = 0.0;
  double heading_x = 0.0;
  double heading_y = 0.0;
  PhysicsLevel physics = PhysicsLevel::kUnknown;
  double travelled = 0.0;
  bool on_line = false;
  double station = 0.0;  // Position along the fitted line, in samples.
  double lateral = 0.0;
};

// One driver's uninterrupted drive.
struct Run {
  std::uint64_t driver = 0;
  std::vector<TracePoint> points;
  [[nodiscard]] double length() const {
    return points.empty() ? 0.0 : points.back().travelled;
  }
};

using Line = std::vector<Vec3>;

std::vector<Run> SplitRuns(const std::vector<LearnSample>& samples) {
  std::map<std::uint64_t, std::vector<const LearnSample*>> drivers;
  for (const LearnSample& sample : samples) {
    if (std::isfinite(sample.x) && std::isfinite(sample.y) &&
        std::isfinite(sample.z) && std::isfinite(sample.t)) {
      drivers[sample.driver].push_back(&sample);
    }
  }
  std::vector<Run> runs;
  for (auto& entry : drivers) {
    std::vector<const LearnSample*>& list = entry.second;
    std::stable_sort(list.begin(), list.end(),
                     [](const LearnSample* a, const LearnSample* b) {
                       return a->t < b->t;
                     });
    Run run;
    run.driver = entry.first;
    const auto finish = [&]() {
      if (run.points.size() >= 20 && run.length() >= 200.0) {
        runs.push_back(std::move(run));
      }
      run = Run{};
      run.driver = entry.first;
    };
    const LearnSample* last = nullptr;
    for (const LearnSample* sample : list) {
      double moved = 0.0;
      double dt = 0.0;
      if (last != nullptr) {
        moved = std::hypot(static_cast<double>(sample->x) - last->x,
                           static_cast<double>(sample->y) - last->y);
        dt = sample->t - last->t;
        if (moved > kJumpM) {
          finish();
          last = nullptr;
        } else if (moved < 0.4) {
          continue;  // Standing still says nothing about the course.
        }
      }
      TracePoint point;
      point.t = sample->t;
      point.x = sample->x;
      point.y = sample->y;
      point.z = sample->z;
      point.physics = sample->physics;
      if (last != nullptr) {
        point.travelled = run.length() + moved;
        point.heading_x = (point.x - last->x) / moved;
        point.heading_y = (point.y - last->y) / moved;
        point.speed = dt > 0.02 && dt < 0.6 ? moved / dt : 0.0;
        if (run.points.size() == 1) {
          run.points[0].heading_x = point.heading_x;
          run.points[0].heading_y = point.heading_y;
        }
      }
      run.points.push_back(point);
      last = sample;
    }
    finish();
  }
  return runs;
}

// A lap ends in whatever lane the car was in, up to kLapCloseM from where it
// began. Joining the ends as they are leaves a sidestep that later smoothing
// cannot remove, and the speed plan reads it as a hairpin. Ease the last part of
// the lap across instead, so that the ends meet.
void CloseLap(Line* line) {
  constexpr double kEaseM = 300.0;
  if (line->size() < 8) return;
  const Vec3 first = line->front();
  const Vec3 last = line->back();
  std::size_t ahead = 1;
  while (ahead + 1 < line->size() &&
         std::hypot((*line)[ahead].x - first.x, (*line)[ahead].y - first.y) <
             10.0) {
    ++ahead;
  }
  const Normalized2 facing =
      Normalize2((*line)[ahead].x - first.x, (*line)[ahead].y - first.y);
  const double across_x = first.x - last.x;
  const double across_y = first.y - last.y;
  const double along = across_x * facing.x + across_y * facing.y;
  const double ease_x = across_x - along * facing.x;
  const double ease_y = across_y - along * facing.y;
  const double ease_z = first.z - last.z;
  double from_end = 0.0;
  Vec3 previous = last;
  for (std::size_t index = line->size(); index-- > 0;) {
    Vec3& point = (*line)[index];
    from_end += std::hypot(point.x - previous.x, point.y - previous.y);
    previous = point;
    if (from_end >= kEaseM) break;
    const double u = 1.0 - from_end / kEaseM;
    const double share = u * u * (3.0 - 2.0 * u);
    point.x += ease_x * share;
    point.y += ease_y * share;
    point.z += ease_z * share;
  }
}

// Distances travelled at which the run came back round to its settled start.
std::vector<double> LapMarks(const Run& run) {
  std::vector<double> marks;
  std::size_t origin = 0;
  while (origin < run.points.size() &&
         run.points[origin].travelled < kLapSettleM) {
    ++origin;
  }
  if (origin >= run.points.size()) return marks;
  const TracePoint& start = run.points[origin];
  marks.push_back(start.travelled);
  bool near_start = false;
  double best = 0.0;
  double best_at = 0.0;
  for (std::size_t index = origin + 1; index < run.points.size(); ++index) {
    const TracePoint& point = run.points[index];
    if (point.travelled - marks.back() < 400.0) continue;
    const double distance = std::hypot(point.x - start.x, point.y - start.y);
    const double along =
        point.heading_x * start.heading_x + point.heading_y * start.heading_y;
    if (distance <= kLapCloseM && along > 0.5) {
      // Interpolate past the start along its heading for an exact lap length.
      const double beyond = (point.x - start.x) * start.heading_x +
                            (point.y - start.y) * start.heading_y;
      if (!near_start || distance < best) {
        best = distance;
        best_at = point.travelled - beyond;
      }
      near_start = true;
    } else if (near_start) {
      marks.push_back(best_at);
      near_start = false;
    }
  }
  if (near_start) marks.push_back(best_at);
  return marks;
}

double LineLength(const Line& line, bool closed) {
  double length = 0.0;
  for (std::size_t index = 1; index < line.size(); ++index) {
    length += std::hypot(line[index].x - line[index - 1].x,
                         line[index].y - line[index - 1].y);
  }
  if (closed && line.size() > 1) {
    length += std::hypot(line.front().x - line.back().x,
                         line.front().y - line.back().y);
  }
  return length;
}

// Evenly spaced copy of a polyline. `ds` receives the exact spacing.
Line Resample(const Line& line, bool closed, double spacing, double* ds) {
  const double length = LineLength(line, closed);
  const int segments =
      std::max(8, static_cast<int>(std::lround(length / spacing)));
  const int count = closed ? segments : segments + 1;
  *ds = length / segments;
  Line result(static_cast<std::size_t>(count));
  std::size_t segment = 0;
  double passed = 0.0;
  const std::size_t last_segment = closed ? line.size() - 1 : line.size() - 2;
  const auto end_of = [&](std::size_t index) -> const Vec3& {
    return line[(index + 1) % line.size()];
  };
  double size = std::hypot(end_of(0).x - line[0].x, end_of(0).y - line[0].y);
  for (int index = 0; index < count; ++index) {
    const double target = index * *ds;
    while (passed + size < target && segment < last_segment) {
      passed += size;
      ++segment;
      size = std::hypot(end_of(segment).x - line[segment].x,
                        end_of(segment).y - line[segment].y);
    }
    const double share =
        size > 1e-9 ? Clamp((target - passed) / size, 0.0, 1.0) : 0.0;
    const Vec3& a = line[segment];
    const Vec3& b = end_of(segment);
    result[static_cast<std::size_t>(index)] = Vec3{
        Lerp(a.x, b.x, share), Lerp(a.y, b.y, share), Lerp(a.z, b.z, share)};
  }
  return result;
}

int WrapIndex(int index, int count, bool closed) {
  return closed ? ((index % count) + count) % count
                : std::min(count - 1, std::max(0, index));
}

Vec2 LineTangent(const Line& line, int index, bool closed) {
  const int count = static_cast<int>(line.size());
  const Vec3& a =
      line[static_cast<std::size_t>(WrapIndex(index - 1, count, closed))];
  const Vec3& b =
      line[static_cast<std::size_t>(WrapIndex(index + 1, count, closed))];
  const Normalized2 unit = Normalize2(b.x - a.x, b.y - a.y);
  return Vec2{unit.x, unit.y};
}

// Follows each run along the line, so a course that crosses itself or doubles
// back alongside itself is not mixed up.
void ProjectRuns(const Line& line, bool closed, double ds,
                 std::vector<Run>* runs) {
  const int count = static_cast<int>(line.size());
  std::vector<Vec2> tangents(line.size());
  for (int index = 0; index < count; ++index) {
    tangents[static_cast<std::size_t>(index)] = LineTangent(line, index, closed);
  }
  for (Run& run : *runs) {
    int hint = -1;
    double hint_travelled = 0.0;
    for (TracePoint& point : run.points) {
      const auto search = [&](int from, int to, double* distance) {
        int best = -1;
        double best_squared = std::numeric_limits<double>::infinity();
        for (int raw = from; raw <= to; ++raw) {
          if (!closed && (raw < 0 || raw >= count)) continue;
          const int index = WrapIndex(raw, count, closed);
          const Vec3& at = line[static_cast<std::size_t>(index)];
          const double dx = point.x - at.x;
          const double dy = point.y - at.y;
          const double squared = dx * dx + dy * dy;
          if (squared >= best_squared) continue;
          const Vec2& tangent = tangents[static_cast<std::size_t>(index)];
          if (tangent.x * point.heading_x + tangent.y * point.heading_y < 0.0) {
            continue;
          }
          best_squared = squared;
          best = index;
        }
        *distance = std::sqrt(best_squared);
        return best;
      };
      double distance = 0.0;
      int best = -1;
      if (hint >= 0) {
        const int ahead =
            static_cast<int>((point.travelled - hint_travelled) / ds) + 12;
        best = search(hint - 8, hint + std::min(ahead, count), &distance);
      }
      if (best < 0 || distance > kLostM) {
        best = search(0, count - 1, &distance);
      }
      point.on_line = best >= 0 && distance <= kLostM;
      if (!point.on_line) continue;
      hint = best;
      hint_travelled = point.travelled;
      const Vec3& at = line[static_cast<std::size_t>(best)];
      const Vec2& tangent = tangents[static_cast<std::size_t>(best)];
      const double dx = point.x - at.x;
      const double dy = point.y - at.y;
      point.station = best + (dx * tangent.x + dy * tangent.y) / ds;
      point.lateral = -dx * tangent.y + dy * tangent.x;
    }
  }
}

std::vector<double> Smooth(const std::vector<double>& values, double sigma,
                           bool closed) {
  const int count = static_cast<int>(values.size());
  const int radius = std::max(1, static_cast<int>(std::ceil(sigma * 3.0)));
  std::vector<double> weights(static_cast<std::size_t>(radius) + 1);
  for (int offset = 0; offset <= radius; ++offset) {
    weights[static_cast<std::size_t>(offset)] =
        std::exp(-0.5 * (offset / sigma) * (offset / sigma));
  }
  std::vector<double> result(values.size());
  for (int index = 0; index < count; ++index) {
    double sum = 0.0;
    double total = 0.0;
    for (int offset = -radius; offset <= radius; ++offset) {
      if (!closed && (index + offset < 0 || index + offset >= count)) continue;
      const double weight = weights[static_cast<std::size_t>(std::abs(offset))];
      sum += weight * values[static_cast<std::size_t>(
                          WrapIndex(index + offset, count, closed))];
      total += weight;
    }
    result[static_cast<std::size_t>(index)] = sum / total;
  }
  return result;
}

double Percentile(std::vector<double> values, double percent) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end());
  const double rank = percent / 100.0 * static_cast<double>(values.size() - 1);
  const std::size_t low = static_cast<std::size_t>(rank);
  const std::size_t high = std::min(values.size() - 1, low + 1);
  return Lerp(values[low], values[high], rank - static_cast<double>(low));
}

// Fills samples nobody crossed from the nearest ones that somebody did.
void FillGaps(std::vector<double>* values, bool closed) {
  const int count = static_cast<int>(values->size());
  std::vector<int> known;
  for (int index = 0; index < count; ++index) {
    if (std::isfinite((*values)[static_cast<std::size_t>(index)])) {
      known.push_back(index);
    }
  }
  if (known.empty()) {
    std::fill(values->begin(), values->end(), 0.0);
    return;
  }
  const std::vector<double> source = *values;
  for (int index = 0; index < count; ++index) {
    if (std::isfinite(source[static_cast<std::size_t>(index)])) continue;
    const auto next = std::lower_bound(known.begin(), known.end(), index);
    const int after = next != known.end()
                          ? *next
                          : (closed ? known.front() + count : known.back());
    const int before = next != known.begin()
                           ? *std::prev(next)
                           : (closed ? known.back() - count : known.front());
    const double a =
        source[static_cast<std::size_t>(WrapIndex(before, count, closed))];
    const double b =
        source[static_cast<std::size_t>(WrapIndex(after, count, closed))];
    const double share =
        after > before ? static_cast<double>(index - before) / (after - before)
                       : 0.0;
    (*values)[static_cast<std::size_t>(index)] =
        Lerp(a, b, Clamp(share, 0.0, 1.0));
  }
}

// Values of one quantity grouped by the line sample they were measured at.
template <typename Value>
std::vector<std::vector<double>> Binned(const std::vector<Run>& runs, int count,
                                        bool closed, Value value) {
  std::vector<std::vector<double>> bins(static_cast<std::size_t>(count));
  for (const Run& run : runs) {
    for (const TracePoint& point : run.points) {
      if (!point.on_line || std::abs(point.lateral) > kOffCourseM) continue;
      const int index = static_cast<int>(std::lround(point.station));
      if (!closed && (index < 0 || index >= count)) continue;
      const double measured = value(point);
      if (std::isfinite(measured)) {
        bins[static_cast<std::size_t>(WrapIndex(index, count, closed))]
            .push_back(measured);
      }
    }
  }
  return bins;
}

std::vector<double> BinPercentiles(const std::vector<std::vector<double>>& bins,
                                   double percent) {
  std::vector<double> result(bins.size());
  for (std::size_t index = 0; index < bins.size(); ++index) {
    result[index] = Percentile(bins[index], percent);
  }
  return result;
}

Line SeedFrom(const Run& run, double from, double to) {
  Line line;
  for (const TracePoint& point : run.points) {
    if (point.travelled < from || point.travelled > to) continue;
    line.push_back(Vec3{point.x, point.y, point.z});
  }
  return line;
}

// One drive, or the part of one between two distances.
struct Stretch {
  const Run* run = nullptr;
  double from = 0.0;
  double to = 0.0;
};

// How far the field's paths are looked for beside a drive.
constexpr double kPackReachM = 25.0;

// How far each drive strays from the field: the most it is ever from the path
// that half the other drives keep closer to. One car's run through the scenery
// must not become the course.
std::vector<double> Strays(const std::vector<Stretch>& drives,
                           const std::vector<Stretch>& field) {
  using Cell = std::pair<int, int>;
  struct Piece {
    std::size_t drive;
    const TracePoint* a;
    const TracePoint* b;
  };
  const auto cell_of = [](double x, double y) {
    return Cell{static_cast<int>(std::floor(x / kPackReachM)),
                static_cast<int>(std::floor(y / kPackReachM))};
  };
  std::map<Cell, std::vector<Piece>> pieces;
  for (std::size_t index = 0; index < field.size(); ++index) {
    const std::vector<TracePoint>& points = field[index].run->points;
    for (std::size_t at = 0; at + 1 < points.size(); ++at) {
      const TracePoint& a = points[at];
      const TracePoint& b = points[at + 1];
      if (a.travelled < field[index].from || b.travelled > field[index].to) {
        continue;
      }
      const Cell first = cell_of(a.x, a.y);
      const Cell last = cell_of(b.x, b.y);
      pieces[first].push_back(Piece{index, &a, &b});
      if (last != first) pieces[last].push_back(Piece{index, &a, &b});
    }
  }
  std::vector<double> result;
  std::vector<double> nearest(field.size());
  for (const Stretch& drive : drives) {
    double worst = 0.0;
    double next = drive.from;
    for (const TracePoint& point : drive.run->points) {
      if (point.travelled < next || point.travelled > drive.to) continue;
      next = point.travelled + 5.0;
      std::fill(nearest.begin(), nearest.end(), kPackReachM);
      const Cell at = cell_of(point.x, point.y);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const auto found = pieces.find(Cell{at.first + dx, at.second + dy});
          if (found == pieces.end()) continue;
          for (const Piece& piece : found->second) {
            const double run_x = piece.b->x - piece.a->x;
            const double run_y = piece.b->y - piece.a->y;
            const double squared = run_x * run_x + run_y * run_y;
            const double share =
                squared <= 0.0
                    ? 0.0
                    : std::clamp(((point.x - piece.a->x) * run_x +
                                  (point.y - piece.a->y) * run_y) /
                                     squared,
                                 0.0, 1.0);
            double& least = nearest[piece.drive];
            least = std::min(
                least, std::hypot(piece.a->x + share * run_x - point.x,
                                  piece.a->y + share * run_y - point.y));
          }
        }
      }
      worst = std::max(worst, Median(nearest));
    }
    result.push_back(worst);
  }
  return result;
}

void SetDirections(Centerline* centerline) {
  Line line;
  line.reserve(centerline->samples.size());
  for (const CenterlineSample& sample : centerline->samples) {
    line.push_back(Vec3{sample.x, sample.y, sample.z});
  }
  for (std::size_t index = 0; index < line.size(); ++index) {
    const Vec2 tangent =
        LineTangent(line, static_cast<int>(index), centerline->closed);
    CenterlineSample& sample = centerline->samples[index];
    sample.s = static_cast<double>(index) * centerline->ds;
    sample.t_x = tangent.x;
    sample.t_y = tangent.y;
    sample.n_x = -tangent.y;
    sample.n_y = tangent.x;
  }
}

LearnResult Fail(std::string reason) {
  LearnResult result;
  result.reason = std::move(reason);
  return result;
}

}  // namespace

LearnResult LearnTrack(const std::vector<LearnSample>& samples,
                       const std::vector<Vec3>& checkpoints,
                       const std::optional<Vec3>& finish,
                       const LearnOptions& options) {
  std::vector<Run> runs = SplitRuns(samples);
  if (static_cast<int>(runs.size()) < options.minimum_drivers) {
    return Fail("too few drivers");
  }

  // Is it a circuit? Enough drivers must have come round again.
  std::vector<Stretch> laps;
  std::vector<double> lap_lengths;
  int lapped = 0;
  for (const Run& run : runs) {
    const std::vector<double> marks = LapMarks(run);
    for (std::size_t index = 1; index < marks.size(); ++index) {
      laps.push_back(Stretch{&run, marks[index - 1], marks[index]});
      lap_lengths.push_back(marks[index] - marks[index - 1]);
    }
    if (marks.size() > 1) ++lapped;
  }
  const bool closed = lapped >= std::min(3, options.minimum_drivers);
  bool repeated = false;
  for (std::size_t a = 0; a < checkpoints.size() && !repeated; ++a) {
    for (std::size_t b = a + 1; b < checkpoints.size() && !repeated; ++b) {
      repeated = std::hypot(checkpoints[a].x - checkpoints[b].x,
                            checkpoints[a].y - checkpoints[b].y) < 2.0;
    }
  }
  if (!closed && repeated) return Fail("no full lap by enough drivers");
  if (!closed && !finish.has_value()) return Fail("no full lap and no finish seen");

  // Start from one ordinary drive round the course.
  Line line;
  if (closed) {
    const double typical = Median(lap_lengths);
    const Stretch* best = nullptr;
    double best_score = std::numeric_limits<double>::infinity();
    const std::vector<double> strays = Strays(laps, laps);
    for (std::size_t index = 0; index < laps.size(); ++index) {
      const Stretch& lap = laps[index];
      double slow = 0.0;
      for (const TracePoint& point : lap.run->points) {
        if (point.travelled >= lap.from && point.travelled <= lap.to &&
            point.speed < kMovingMps) {
          slow += 1.0;
        }
      }
      const double score = std::abs(lap.to - lap.from - typical) + slow * 5.0 +
                           std::max(0.0, strays[index] - kUsualStrayM) * 20.0;
      if (score < best_score) {
        best_score = score;
        best = &lap;
      }
    }
    if (best == nullptr ||
        std::abs(best->to - best->from - typical) > typical * 0.05) {
      return Fail("laps disagree about the course length");
    }
    line = SeedFrom(*best->run, best->from, best->to);
    CloseLap(&line);
  } else {
    double longest = 0.0;
    for (const Run& run : runs) longest = std::max(longest, run.length());
    // Of the drivers who went all the way, take the one who kept closest to
    // the checkpoints and to the field. Others may have cut a wide corner.
    const Run* best = nullptr;
    double best_miss = std::numeric_limits<double>::infinity();
    std::vector<Stretch> whole;
    for (const Run& run : runs) {
      if (run.length() < longest * 0.95) continue;
      whole.push_back(Stretch{&run, 0.0, run.length()});
    }
    const std::vector<double> strays = Strays(whole, whole);
    for (std::size_t index = 0; index < whole.size(); ++index) {
      const Run& run = *whole[index].run;
      double miss = 0.0;
      for (const Vec3& checkpoint : checkpoints) {
        double nearest = std::numeric_limits<double>::infinity();
        for (const TracePoint& point : run.points) {
          nearest = std::min(nearest, std::hypot(checkpoint.x - point.x,
                                                 checkpoint.y - point.y));
        }
        miss = std::max(miss, nearest);
      }
      miss += std::max(0.0, strays[index] - kUsualStrayM);
      if (best == nullptr || miss < best_miss ||
          (miss == best_miss && run.length() > best->length())) {
        best_miss = miss;
        best = &run;
      }
    }
    line = SeedFrom(*best, 0.0, best->length());
    // The course begins where the last car on the grid stood.
    const TracePoint& front = best->points.front();
    // Its first small movement says little about which way it faced.
    const auto settled = std::find_if(
        best->points.begin(), best->points.end(), [&](const TracePoint& point) {
          return std::hypot(point.x - front.x, point.y - front.y) >= 10.0;
        });
    const Normalized2 facing =
        settled == best->points.end()
            ? Normalize2(front.heading_x, front.heading_y)
            : Normalize2(settled->x - front.x, settled->y - front.y);
    const auto behind = [&](const TracePoint& point) {
      return (front.x - point.x) * facing.x + (front.y - point.y) * facing.y;
    };
    const Run* last = nullptr;
    for (const Run& run : runs) {
      const TracePoint& start = run.points.front();
      if (run.length() < longest * 0.95 || behind(start) <= 0.0 ||
          std::hypot(start.x - front.x, start.y - front.y) > kGridLengthM) {
        continue;
      }
      if (last == nullptr || behind(start) > behind(last->points.front())) {
        last = &run;
      }
    }
    if (last != nullptr) {
      Line lead;
      for (const TracePoint& point : last->points) {
        if (behind(point) <= 1.0) break;
        lead.push_back(Vec3{point.x, point.y, point.z});
      }
      if (!lead.empty()) {
        // That car stood in another lane. Move its path over to join up.
        const double across_x = front.x - lead.back().x;
        const double across_y = front.y - lead.back().y;
        const double along = across_x * facing.x + across_y * facing.y;
        for (Vec3& point : lead) {
          point.x += across_x - along * facing.x;
          point.y += across_y - along * facing.y;
        }
      }
      line.insert(line.begin(), lead.begin(), lead.end());
    }
  }
  if (line.size() < 16) return Fail("too few positions");

  double ds = options.spacing_m;
  line = Resample(line, closed, options.spacing_m, &ds);
  for (int iteration = 0; iteration < options.iterations; ++iteration) {
    ProjectRuns(line, closed, ds, &runs);
    const int count = static_cast<int>(line.size());
    std::vector<double> shift = BinPercentiles(
        Binned(runs, count, closed,
               [](const TracePoint& point) { return point.lateral; }),
        50.0);
    std::vector<double> rise = BinPercentiles(
        Binned(runs, count, closed,
               [&](const TracePoint& point) {
                 const int index =
                     WrapIndex(static_cast<int>(std::lround(point.station)),
                               count, closed);
                 return point.z - line[static_cast<std::size_t>(index)].z;
               }),
        50.0);
    FillGaps(&shift, closed);
    FillGaps(&rise, closed);
    shift = Smooth(shift, options.smoothing_sigma_m / ds, closed);
    rise = Smooth(rise, options.smoothing_sigma_m / ds, closed);
    Line moved = line;
    for (int index = 0; index < count; ++index) {
      const Vec2 tangent = LineTangent(line, index, closed);
      const std::size_t at = static_cast<std::size_t>(index);
      moved[at].x += -tangent.y * shift[at];
      moved[at].y += tangent.x * shift[at];
      moved[at].z += rise[at];
    }
    line = Resample(moved, closed, options.spacing_m, &ds);
  }

  if (closed) {
    // Put the start line where the middle of the grid stood.
    ProjectRuns(line, closed, ds, &runs);
    const int count = static_cast<int>(line.size());
    std::map<std::uint64_t, const TracePoint*> first;
    for (const Run& run : runs) {
      const TracePoint& point = run.points.front();
      const auto found = first.find(run.driver);
      if (found == first.end() || point.t < found->second->t) {
        first[run.driver] = &point;
      }
    }
    double earliest = std::numeric_limits<double>::infinity();
    for (const auto& entry : first) {
      earliest = std::min(earliest, entry.second->t);
    }
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto& entry : first) {
      if (!entry.second->on_line || entry.second->t > earliest + 20.0) continue;
      const double angle = entry.second->station / count * kTau;
      sum_x += std::cos(angle);
      sum_y += std::sin(angle);
    }
    const int start = WrapIndex(
        static_cast<int>(std::lround(std::atan2(sum_y, sum_x) / kTau * count)),
        count, true);
    std::rotate(line.begin(), line.begin() + start, line.end());
  }

  if (!closed) {
    // Keep just enough road past the finish to steer by.
    std::size_t nearest = 0;
    double nearest_distance = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < line.size(); ++index) {
      const double distance =
          std::hypot(line[index].x - finish->x, line[index].y - finish->y);
      if (distance < nearest_distance) {
        nearest_distance = distance;
        nearest = index;
      }
    }
    if (nearest_distance > options.maximum_checkpoint_distance_m) {
      return Fail("the finish is not on the fitted course");
    }
    const std::size_t keep =
        nearest + static_cast<std::size_t>(std::ceil(kPastFinishM / ds)) + 1;
    if (keep < line.size()) line.resize(keep);
  }

  const double length = LineLength(line, closed);
  if (length < options.minimum_length_m) return Fail("course too short");
  if (length > options.maximum_length_m) return Fail("course too long");
  ProjectRuns(line, closed, ds, &runs);
  const int count = static_cast<int>(line.size());
  const auto lateral =
      Binned(runs, count, closed,
             [](const TracePoint& point) { return point.lateral; });
  int seen = 0;
  for (const auto& bin : lateral) {
    if (!bin.empty()) ++seen;
  }
  if (seen < count * 9 / 10) {
    return Fail("parts of the course were never driven");
  }

  LearnedTrack track;
  std::map<std::uint64_t, bool> drivers;
  double travelled = 0.0;
  for (const Run& run : runs) {
    drivers[run.driver] = true;
    travelled += run.length();
  }
  track.drivers = static_cast<int>(drivers.size());
  if (track.drivers < options.minimum_drivers) return Fail("too few drivers");
  track.laps = travelled / length;

  const double sigma = options.smoothing_sigma_m / ds;
  std::vector<double> right = BinPercentiles(lateral, 5.0);
  std::vector<double> left = BinPercentiles(lateral, 95.0);
  FillGaps(&right, closed);
  FillGaps(&left, closed);
  right = Smooth(right, sigma, closed);
  left = Smooth(left, sigma, closed);
  constexpr double kNothing = std::numeric_limits<double>::quiet_NaN();
  auto speeds = Binned(runs, count, closed, [&](const TracePoint& point) {
    return point.speed > kMovingMps ? point.speed : kNothing;
  });
  // Far from the player the game simplifies its cars, and they corner up to half
  // again as hard. Their speeds only count where no others were seen.
  LearnResult result;
  if (std::any_of(runs.begin(), runs.end(), [](const Run& run) {
        return std::any_of(run.points.begin(), run.points.end(),
                           [](const TracePoint& point) {
                             return point.physics != PhysicsLevel::kUnknown;
                           });
      })) {
    auto full = Binned(runs, count, closed, [&](const TracePoint& point) {
      return point.speed > kMovingMps && point.physics == PhysicsLevel::kFull
                 ? point.speed
                 : kNothing;
    });
    int from_full = 0;
    for (std::size_t index = 0; index < speeds.size(); ++index) {
      if (full[index].size() < kFullPhysicsSamples) continue;
      speeds[index] = std::move(full[index]);
      ++from_full;
    }
    result.full_physics_share = static_cast<double>(from_full) / count;
  }
  std::vector<double> speed = BinPercentiles(speeds, 90.0);
  FillGaps(&speed, closed);
  track.observed_speed_mps = Smooth(speed, sigma, closed);

  Centerline& centerline = track.centerline;
  centerline.closed = closed;
  centerline.length = length;
  centerline.requested_spacing_m = options.spacing_m;
  centerline.ds = ds;
  centerline.samples.resize(line.size());
  for (int index = 0; index < count; ++index) {
    const std::size_t at = static_cast<std::size_t>(index);
    CenterlineSample& sample = centerline.samples[at];
    sample.x = line[at].x;
    sample.y = line[at].y;
    sample.z = line[at].z;
    // Positive lateral offsets are to the left of the direction of travel.
    // PlannedPath treats w_l as room toward negative offsets (right).
    const auto room = [&](double reach) {
      return Clamp(std::floor((reach + options.car_half_width_m) * 10.0) / 10.0,
                   options.minimum_half_width_m, options.maximum_half_width_m);
    };
    sample.w_l = room(-right[at]);
    sample.w_r = room(left[at]);
  }
  SetDirections(&centerline);

  for (const Vec3& checkpoint : checkpoints) {
    bool known = false;
    for (const Vec3& other : track.checkpoints) {
      known = known || std::hypot(checkpoint.x - other.x,
                                  checkpoint.y - other.y) < 2.0;
    }
    if (known) continue;
    double nearest = std::numeric_limits<double>::infinity();
    for (const Vec3& at : line) {
      nearest = std::min(nearest,
                         std::hypot(checkpoint.x - at.x, checkpoint.y - at.y));
    }
    if (nearest > options.maximum_checkpoint_distance_m) {
      return Fail("a checkpoint is not on the fitted course");
    }
    track.checkpoints.push_back(checkpoint);
  }

  // How long was the whole field held to one speed before it was let go? A
  // standing start has no such stretch and leaves this at zero.
  double field_start = std::numeric_limits<double>::infinity();
  for (const LearnSample& sample : samples) {
    field_start = std::min(field_start, sample.t);
  }
  track.formation_sec = 0.0;
  // Typical speed second by second, or zero when the field was not together.
  std::vector<double> together;
  for (int second = 0; second < static_cast<int>(kFormationMaximumSec);
       ++second) {
    std::vector<double> speeds;
    for (const Run& run : runs) {
      std::vector<double> own;
      for (const TracePoint& point : run.points) {
        const double since = point.t - field_start;
        if (since >= second && since < second + 1.0) own.push_back(point.speed);
      }
      if (!own.empty()) speeds.push_back(Median(own));
    }
    if (static_cast<int>(speeds.size()) < options.minimum_drivers) {
      together.push_back(0.0);  // Standing still, in a countdown perhaps.
      continue;
    }
    const double typical = Median(speeds);
    const double spread = Percentile(speeds, 90.0) - Percentile(speeds, 10.0);
    together.push_back(typical > kFormationMinimumMps &&
                               spread < kFormationSpreadMps
                           ? typical
                           : 0.0);
  }
  // The held speed is the one most seconds agree on. The field bunches up and
  // stretches out around it, so a second in between may disagree.
  int held = 2;
  for (const double level : together) {
    if (level <= 0.0) continue;
    int agreeing = 0;
    int first = -1;
    int last = -1;
    for (int second = 0; second < static_cast<int>(together.size()); ++second) {
      const double here = together[static_cast<std::size_t>(second)];
      if (here <= 0.0 || std::abs(here - level) > kFormationDriftMps) continue;
      if (last >= 0 && second - last > 2) break;
      if (first < 0) first = second;
      ++agreeing;
      last = second;
    }
    if (agreeing > held && first < kFormationSettleSec) {
      held = agreeing;
      track.formation_sec = last + 1.0;
      track.formation_mps = level;
    }
  }

  // Judge grip by the corner speeds the base AI managed, against the speeds
  // planned for the same corners with Gellhorn's grip.
  try {
    const PlannedPath plan = BakePath(centerline);
    // Only corners the field clearly slowed down for show what grip allows.
    // Elsewhere a car may simply not have reached the planned speed yet.
    std::vector<double> ratios;
    const int around = std::max(1, static_cast<int>(30.0 / ds));
    const int before = std::max(1, static_cast<int>(200.0 / ds));
    const auto observed = [&](int index) {
      return track.observed_speed_mps[static_cast<std::size_t>(
          WrapIndex(index, count, closed))];
    };
    for (int index = 0; index < count; ++index) {
      const double planned = plan.VCapAt(index * ds);
      if (planned > kCornerPlanMps) continue;
      bool slowest = true;
      for (int offset = -around; offset <= around && slowest; ++offset) {
        const int other = WrapIndex(index + offset, count, closed);
        const double nearby = plan.VCapAt(other * ds);
        slowest = nearby > planned || (nearby == planned && other >= index);
      }
      if (!slowest) continue;
      double through = observed(index);
      for (int offset = -around; offset <= around; ++offset) {
        through = std::min(through, observed(index + offset));
      }
      double approach = through;
      for (int offset = -before; offset < 0; ++offset) {
        approach = std::max(approach, observed(index + offset));
      }
      if (approach - through < kCornerSlowingMps) continue;
      ratios.push_back(through / std::max(5.0, planned));
    }
    if (ratios.size() >= 2) {
      const double ratio = Median(ratios) / kGellhornCornerSpeedRatio;
      track.grip_scale = Clamp(ratio * ratio, kMinimumGripScale, 1.0);
    }
  } catch (const std::exception& error) {
    return Fail(std::string("the course could not be planned: ") +
                error.what());
  }

  char id[96];
  const Vec3 first =
      track.checkpoints.empty() ? line.front() : track.checkpoints.front();
  std::snprintf(id, sizeof(id), "course_%d_%d_%s%d",
                static_cast<int>(std::lround(first.x)),
                static_cast<int>(std::lround(first.y)), closed ? "c" : "p",
                static_cast<int>(std::lround(length / 100.0)));
  centerline.id = id;
  centerline.name =
      closed ? "Learned circuit" : "Learned point-to-point course";
  result.ok = true;
  result.reason = "learned";
  result.track = std::move(track);
  return result;
}

std::string LearnedTrackToJson(const LearnedTrack& track) {
  const Centerline& line = track.centerline;
  // Names and notes are plain text. Drop anything that would need escaping.
  const auto plain = [](const std::string& value) {
    std::string out;
    for (const char c : value) {
      if (c >= ' ' && c != '"' && c != '\\' && out.size() < 96) out += c;
    }
    return out;
  };
  char text[384];
  std::snprintf(text, sizeof(text),
                "{\n  \"version\": 1,\n  \"id\": \"%s\",\n  \"name\": \"%s\",\n"
                "  \"closed\": %s,\n",
                plain(line.id).c_str(), plain(line.name).c_str(),
                line.closed ? "true" : "false");
  std::string out = text;
  std::snprintf(text, sizeof(text),
                "  \"lengthM\": %.6f,\n  \"spacingM\": %.9f,\n"
                "  \"gripScale\": %.4f,\n  \"formationSec\": %.2f,\n"
                "  \"formationMps\": %.2f,\n"
                "  \"drivers\": %d,\n  \"laps\": %.1f,\n"
                "  \"ambientVehicles\": %d,\n  \"basePaceMps\": %.2f,\n"
                "  \"drive\": %s,\n",
                line.length, line.ds, track.grip_scale, track.formation_sec,
                track.formation_mps,
                track.drivers, track.laps, track.ambient_vehicles,
                track.base_pace_mps, track.drive ? "true" : "false");
  out += text;
  if (track.seeded) out += "  \"seeded\": true,\n";
  if (track.slow_races > 0) {
    out += "  \"slowRaces\": " + std::to_string(track.slow_races) + ",\n";
  }
  if (track.bend_average_m > 0.0) {
    std::snprintf(text, sizeof(text), "  \"bendAverageM\": %.1f,\n",
                  track.bend_average_m);
    out += text;
  }
  if (track.floor_slow_corners_only) {
    out += "  \"floorSlowCornersOnly\": true,\n";
  }
  if (track.floor_grip_mps2 > 0.0) {
    std::snprintf(text, sizeof(text), "  \"floorGripMps2\": %.1f,\n",
                  track.floor_grip_mps2);
    out += text;
  }
  const auto brakes = [&](const std::string& key, double scale) {
    if (scale == 1.0) return;
    std::snprintf(text, sizeof(text), "  \"%s\": %.3f,\n", key.c_str(), scale);
    out += text;
  };
  brakes("brakeScale", track.brake_scale);
  for (std::size_t plan = 0; plan < track.plans.size(); ++plan) {
    brakes("plan" + std::to_string(plan) + "Brake",
           track.plans[plan].brake_scale);
  }
  if (track.single_file_gaps) out += "  \"singleFileGaps\": true,\n";
  if (track.edge_margin_m > 0.0) {
    std::snprintf(text, sizeof(text), "  \"edgeMarginM\": %.2f,\n",
                  track.edge_margin_m);
    out += text;
  }
  if (track.speed_help_any >= 0.0) {
    std::snprintf(text, sizeof(text), "  \"verstappenPercent\": %.1f,\n",
                  track.speed_help_any);
    out += text;
  }
  if (!track.speed_help_cars.empty()) {
    out += "  \"verstappenCars\": [";
    for (std::size_t index = 0; index < track.speed_help_cars.size(); ++index) {
      std::snprintf(text, sizeof(text), "%s[%u, %.1f]", index == 0 ? "" : ", ",
                    track.speed_help_cars[index].first,
                    track.speed_help_cars[index].second);
      out += text;
    }
    out += "],\n";
  }
  if (!track.wet_places.empty()) {
    out += "  \"wetPlaces\": [";
    for (std::size_t index = 0; index < track.wet_places.size(); ++index) {
      const WetPlace& place = track.wet_places[index];
      std::snprintf(text, sizeof(text), "%s[%.0f, %.0f, %.3f]",
                    index == 0 ? "" : ", ", place.from_m, place.to_m,
                    place.share);
      out += text;
    }
    out += "],\n";
  }
  if (track.trial.has_value()) {
    out += "  \"trialName\": \"" + plain(track.trial->name) + "\",\n";
  }
  out += "  \"note\": \"" + plain(track.note) + "\",\n";
  out += "  \"models\": [";
  for (std::size_t index = 0; index < track.models.size(); ++index) {
    std::snprintf(text, sizeof(text), "%s%u", index ? ", " : "",
                  static_cast<unsigned>(track.models[index]));
    out += text;
  }
  out += "],\n  \"checkpoints\": [";
  for (std::size_t index = 0; index < track.checkpoints.size(); ++index) {
    const Vec3& at = track.checkpoints[index];
    std::snprintf(text, sizeof(text), "%s[%.2f, %.2f, %.2f]",
                  index ? ", " : "", at.x, at.y, at.z);
    out += text;
  }
  const auto list = [&](const char* key, const char* format,
                        const std::vector<double>& values) {
    if (values.empty()) return;
    out += std::string("],\n  \"") + key + "\": [";
    for (std::size_t index = 0; index < values.size(); ++index) {
      if (index != 0) out += ", ";
      std::snprintf(text, sizeof(text), format, values[index]);
      out += text;
    }
  };
  list("fastLine", "%.3f", track.fast_line);
  list("cornerPace", "%.4f", track.corner_pace);
  list("companyPace", "%.4f", track.company_pace);
  std::vector<double> open_1;
  std::vector<double> open_2;
  bool open = false;
  for (const CenterlineSample& at : line.samples) {
    open_1.push_back(at.open_l);
    open_2.push_back(at.open_r);
    open = open || at.open_l > 0.0 || at.open_r > 0.0;
  }
  if (open) {
    list("openWidth1", "%.2f", open_1);
    list("openWidth2", "%.2f", open_2);
  }
  if (track.trial.has_value()) {
    list("trialLine", "%.3f", track.trial->fast_line);
    list("trialCornerPace", "%.4f", track.trial->corner_pace);
    list("trialWidth1", "%.2f", track.trial->width_1);
    list("trialWidth2", "%.2f", track.trial->width_2);
  }
  for (std::size_t plan = 0; plan < track.plans.size(); ++plan) {
    const std::string at = "plan" + std::to_string(plan);
    list((at + "CornerPace").c_str(), "%.4f", track.plans[plan].corner_pace);
    list((at + "Line").c_str(), "%.3f", track.plans[plan].fast_line);
    list((at + "CompanyPace").c_str(), "%.4f", track.plans[plan].company_pace);
  }
  out +=
      "],\n  \"columns\": \"x, y, z, width 1, width 2, base AI speed\",\n"
      "  \"samples\": [\n";
  for (std::size_t index = 0; index < line.samples.size(); ++index) {
    const CenterlineSample& at = line.samples[index];
    std::snprintf(text, sizeof(text), "    [%.3f, %.3f, %.3f, %.1f, %.1f, %.2f]%s\n",
                  at.x, at.y, at.z, at.w_l, at.w_r,
                  track.observed_speed_mps[index],
                  index + 1 < line.samples.size() ? "," : "");
    out += text;
  }
  out += "  ]\n}\n";
  return out;
}

LearnedTrack LearnedTrackFromJson(const JsonValue& value) {
  const auto number = [](const JsonValue& object, const char* key) {
    const JsonValue* found = object.IsObject() ? object.Find(key) : nullptr;
    if (found == nullptr || !found->IsNumber() ||
        !std::isfinite(found->AsNumber())) {
      throw std::invalid_argument(
          std::string("learned track needs a number for ") + key);
    }
    return found->AsNumber();
  };
  const auto row = [](const JsonValue& item, std::size_t size) {
    if (!item.IsArray() || item.AsArray().size() != size) {
      throw std::invalid_argument("learned track has a malformed row");
    }
    std::vector<double> values;
    for (const JsonValue& entry : item.AsArray()) {
      if (!entry.IsNumber() || !std::isfinite(entry.AsNumber())) {
        throw std::invalid_argument("learned track has a malformed number");
      }
      values.push_back(entry.AsNumber());
    }
    return values;
  };
  if (number(value, "version") != 1.0) {
    throw std::invalid_argument("learned track has an unknown version");
  }
  const JsonValue* id = value.Find("id");
  const JsonValue* closed = value.Find("closed");
  const JsonValue* samples = value.Find("samples");
  if (id == nullptr || !id->IsString() || id->AsString().empty() ||
      closed == nullptr || !closed->IsBool() || samples == nullptr ||
      !samples->IsArray() || samples->AsArray().size() < 16 ||
      samples->AsArray().size() > 30000) {
    throw std::invalid_argument("learned track is incomplete");
  }
  LearnedTrack track;
  Centerline& line = track.centerline;
  line.id = id->AsString();
  if (const JsonValue* name = value.Find("name");
      name != nullptr && name->IsString()) {
    line.name = name->AsString();
  }
  line.closed = closed->AsBool();
  line.length = number(value, "lengthM");
  line.ds = number(value, "spacingM");
  line.requested_spacing_m = 2.0;
  const double segments = static_cast<double>(samples->AsArray().size() -
                                              (line.closed ? 0 : 1));
  if (!(line.ds > 0.5) || !(line.ds < 10.0) ||
      std::abs(line.length - segments * line.ds) > 1.0) {
    throw std::invalid_argument("learned track length does not match its samples");
  }
  track.grip_scale = Clamp(number(value, "gripScale"), kMinimumGripScale, 1.0);
  track.formation_sec =
      Clamp(number(value, "formationSec"), 0.0, kFormationMaximumSec);
  if (value.Find("formationMps") != nullptr) {
    track.formation_mps = Clamp(number(value, "formationMps"), 8.0, 60.0);
  }
  if (const JsonValue* models = value.Find("models");
      models != nullptr && models->IsArray()) {
    for (const JsonValue& model : models->AsArray()) {
      if (model.IsNumber() && model.AsNumber() > 0.0 &&
          model.AsNumber() <= 4294967295.0) {
        track.models.push_back(static_cast<std::uint32_t>(model.AsNumber()));
      }
    }
  }
  track.drivers = static_cast<int>(number(value, "drivers"));
  // Only in files of courses we have been slow on.
  if (const JsonValue* slow = value.Find("slowRaces");
      slow != nullptr && slow->IsNumber()) {
    track.slow_races = static_cast<int>(Clamp(slow->AsNumber(), 0.0, 100.0));
  }
  track.laps = number(value, "laps");
  track.ambient_vehicles = static_cast<int>(number(value, "ambientVehicles"));
  track.base_pace_mps = std::max(0.0, number(value, "basePaceMps"));
  if (const JsonValue* drive = value.Find("drive");
      drive != nullptr && drive->IsBool()) {
    track.drive = drive->AsBool();
  }
  if (const JsonValue* note = value.Find("note");
      note != nullptr && note->IsString()) {
    track.note = note->AsString();
  }
  if (const JsonValue* seeded = value.Find("seeded");
      seeded != nullptr && seeded->IsBool()) {
    track.seeded = seeded->AsBool();
  }
  if (const JsonValue* list = value.Find("checkpoints");
      list != nullptr && list->IsArray()) {
    for (const JsonValue& item : list->AsArray()) {
      const std::vector<double> at = row(item, 3);
      track.checkpoints.push_back(Vec3{at[0], at[1], at[2]});
    }
  }
  for (const JsonValue& item : samples->AsArray()) {
    const std::vector<double> at = row(item, 6);
    CenterlineSample sample;
    sample.x = at[0];
    sample.y = at[1];
    sample.z = at[2];
    // The road's reference line may run right beside a wall. These used to be
    // read as at least 2 m, and drivers took the wall for road (Basic
    // counter-clockwise, 1,200 m, and toll booths, up to v1.1.5).
    sample.w_l = Clamp(at[3], 0.0, kWidestRoomM);
    sample.w_r = Clamp(at[4], 0.0, kWidestRoomM);
    line.samples.push_back(sample);
    track.observed_speed_mps.push_back(Clamp(at[5], 0.0, 120.0));
  }
  // One number per sample, or nothing.
  const auto per_sample = [&](const char* key) {
    std::vector<double> values;
    const JsonValue* found = value.Find(key);
    if (found == nullptr || !found->IsArray() ||
        found->AsArray().size() != line.samples.size()) {
      return values;
    }
    for (const JsonValue& entry : found->AsArray()) {
      if (!entry.IsNumber() || !std::isfinite(entry.AsNumber())) {
        values.clear();
        break;
      }
      values.push_back(entry.AsNumber());
    }
    return values;
  };
  const auto corner_pace = [&](const char* key) {
    std::vector<double> values = per_sample(key);
    for (double& pace : values) {
      pace = Clamp(pace, kMinimumCornerPace, kMaximumCornerPace);
    }
    return values;
  };
  track.fast_line = per_sample("fastLine");
  track.corner_pace = corner_pace("cornerPace");
  track.company_pace = corner_pace("companyPace");
  const std::vector<double> open_1 = per_sample("openWidth1");
  const std::vector<double> open_2 = per_sample("openWidth2");
  for (std::size_t index = 0; index < line.samples.size(); ++index) {
    if (!open_1.empty()) {
      line.samples[index].open_l = Clamp(open_1[index], 0.0, kWidestRoomM);
    }
    if (!open_2.empty()) {
      line.samples[index].open_r = Clamp(open_2[index], 0.0, kWidestRoomM);
    }
  }
  if (const JsonValue* average = value.Find("bendAverageM");
      average != nullptr && average->IsNumber() &&
      std::isfinite(average->AsNumber())) {
    track.bend_average_m = Clamp(average->AsNumber(), 0.0, 60.0);
  }
  if (const JsonValue* grip = value.Find("floorGripMps2");
      grip != nullptr && grip->IsNumber()) {
    track.floor_grip_mps2 = Clamp(grip->AsNumber(), 0.0, 60.0);
  }
  if (const JsonValue* slow = value.Find("floorSlowCornersOnly");
      slow != nullptr && slow->IsBool()) {
    track.floor_slow_corners_only = slow->AsBool();
  }
  if (const JsonValue* gaps = value.Find("singleFileGaps");
      gaps != nullptr && gaps->IsBool()) {
    track.single_file_gaps = gaps->AsBool();
  }
  if (const JsonValue* margin = value.Find("edgeMarginM");
      margin != nullptr && margin->IsNumber()) {
    track.edge_margin_m = Clamp(margin->AsNumber(), 0.0, 3.0);
  }
  if (const JsonValue* help = value.Find("verstappenPercent");
      help != nullptr && help->IsNumber() && std::isfinite(help->AsNumber())) {
    track.speed_help_any = Clamp(help->AsNumber(), 0.0, kMostSpeedHelp);
  }
  if (const JsonValue* cars = value.Find("verstappenCars");
      cars != nullptr && cars->IsArray()) {
    for (const JsonValue& item : cars->AsArray()) {
      const std::vector<double> car = row(item, 2);
      if (car[0] > 0.0 && car[0] <= 4294967295.0) {
        track.speed_help_cars.emplace_back(
            static_cast<std::uint32_t>(car[0]),
            Clamp(car[1], 0.0, kMostSpeedHelp));
      }
    }
  }
  if (const JsonValue* places = value.Find("wetPlaces");
      places != nullptr && places->IsArray()) {
    for (const JsonValue& item : places->AsArray()) {
      const std::vector<double> place = row(item, 3);
      if (std::isfinite(place[0]) && std::isfinite(place[1]) &&
          place[1] >= place[0] && std::isfinite(place[2])) {
        track.wet_places.push_back(
            {place[0], place[1], Clamp(place[2], kLeastWetPlaceShare, 1.0)});
      }
    }
  }
  if (TrialLine trial; !(trial.fast_line = per_sample("trialLine")).empty()) {
    trial.corner_pace = corner_pace("trialCornerPace");
    trial.width_1 = per_sample("trialWidth1");
    trial.width_2 = per_sample("trialWidth2");
    if (trial.width_1.size() != trial.width_2.size()) {
      trial.width_1.clear();
      trial.width_2.clear();
    }
    if (const JsonValue* name = value.Find("trialName");
        name != nullptr && name->IsString()) {
      trial.name = name->AsString();
    }
    track.trial = std::move(trial);
  }
  const auto brakes = [&](const std::string& key) {
    const JsonValue* scale = value.Find(key.c_str());
    return scale != nullptr && scale->IsNumber() &&
                   std::isfinite(scale->AsNumber())
               ? Clamp(scale->AsNumber(), 0.5, 2.0)
               : 1.0;
  };
  track.brake_scale = brakes("brakeScale");
  for (std::size_t plan = 0; plan < kMostPracticePlans; ++plan) {
    PracticePlan next;
    next.name = "plan" + std::to_string(plan);
    next.corner_pace = corner_pace((next.name + "CornerPace").c_str());
    if (next.corner_pace.empty()) break;
    next.fast_line = per_sample((next.name + "Line").c_str());
    next.company_pace = corner_pace((next.name + "CompanyPace").c_str());
    next.brake_scale = brakes(next.name + "Brake");
    if (const JsonValue* average =
            value.Find((next.name + "BendAverageM").c_str());
        average != nullptr && average->IsNumber() &&
        std::isfinite(average->AsNumber())) {
      next.bend_average_m = Clamp(average->AsNumber(), 0.0, 60.0);
    }
    track.plans.push_back(std::move(next));
  }
  SetDirections(&line);
  return track;
}

double PaceFieldFactor(const PathBakeOptions& options) {
  if (!(options.pace_field_gain > 0.0) || !(options.field_grip_g > 0.0)) {
    return 1.0;
  }
  return Clamp(
      options.pace_field_gain * options.field_grip_g / kOrdinaryFieldGripG, 0.6,
      1.8);
}

LearnedTrack TrialTrack(LearnedTrack track) {
  if (!track.trial.has_value()) return track;
  const TrialLine trial = std::move(*track.trial);
  track.trial.reset();
  track.fast_line = trial.fast_line;
  track.corner_pace = trial.corner_pace;
  track.company_pace.clear();
  if (trial.width_1.size() == track.centerline.samples.size() &&
      trial.width_2.size() == track.centerline.samples.size()) {
    for (std::size_t index = 0; index < trial.width_1.size(); ++index) {
      CenterlineSample& at = track.centerline.samples[index];
      at.w_l = std::max(at.w_l, std::min(trial.width_1[index], kWidestRoomM));
      at.w_r = std::max(at.w_r, std::min(trial.width_2[index], kWidestRoomM));
    }
  }
  return track;
}

LearnedTrack PlanTrack(LearnedTrack track, std::size_t plan) {
  if (plan >= track.plans.size()) return track;
  PracticePlan taken = std::move(track.plans[plan]);
  track.plans.clear();
  track.trial.reset();
  track.corner_pace = std::move(taken.corner_pace);
  track.company_pace = std::move(taken.company_pace);
  track.brake_scale *= taken.brake_scale;
  if (taken.bend_average_m) track.bend_average_m = *taken.bend_average_m;
  if (!taken.fast_line.empty()) track.fast_line = std::move(taken.fast_line);
  return track;
}

PlannedPath BakeLearnedPath(const LearnedTrack& track, PathBakeOptions options) {
  options.bend_average_m = track.bend_average_m;
  // Corner speed goes with the square root of grip, braking with grip itself.
  const double field = PaceFieldFactor(options);
  options.line_offsets =
      options.use_fast_line ? track.fast_line : std::vector<double>{};
  options.corner_pace =
      options.use_corner_pace && !options.line_offsets.empty()
          ? track.corner_pace
          : std::vector<double>{};
  options.company_pace = options.corner_pace.empty() ? std::vector<double>{}
                                                     : track.company_pace;
  options.pace_corner_speed_scale *= std::sqrt(field);
  options.pace_brake_decel_mps2 *= field * track.brake_scale;
  if (options.speed_floor_grip_mps2 > 0.0 && track.floor_grip_mps2 > 0.0) {
    options.speed_floor_grip_mps2 = track.floor_grip_mps2;
  }
  options.speed_floor_grip_mps2 *= field * track.grip_scale;
  if (options.pace_clear_gain > 1.0) {
    options.pace_clear_gain = Clamp(kClearPlanCeiling / field, 1.0,
                                    options.pace_clear_gain);
  }
  options.grip_mu *= track.grip_scale;
  options.grip_lateral_base_mps2 *= track.grip_scale;
  options.grip_lateral_v2_per_m *= track.grip_scale;
  options.grip_lateral_max_mps2 *= track.grip_scale;
  options.brake_decel_mps2 *= track.grip_scale;
  options.grip_brake_decel_mps2 *= track.grip_scale;
  options.pace_brake_decel_mps2 *= track.grip_scale;
  options.cautious_brake_decel_mps2 *= track.grip_scale;
  options.speed_limit_mps.clear();
  options.speed_limit_mps.reserve(track.observed_speed_mps.size());
  options.speed_floor_mps.clear();
  options.speed_floor_mps.reserve(track.observed_speed_mps.size());
  // A seeded course was never seen raced: its plan is the cars' own grip alone.
  for (const double speed : track.observed_speed_mps) {
    if (track.seeded) break;
    options.speed_limit_mps.push_back(speed * kObservedSpeedShare +
                                      kObservedSpeedSpareMps);
    const double fast =
        track.floor_slow_corners_only
            ? Clamp((speed - kFloorFadesFromMps) / kFloorFadesOverMps, 0.0, 1.0)
            : 0.0;
    options.speed_floor_mps.push_back(speed * kObservedSpeedFloorShare *
                                      (1.0 - fast));
  }
  PlannedPath path = BakePath(track.centerline, options);
  path.SetLearned(true);
  path.SetSingleFileGaps(track.single_file_gaps);
  path.SetEdgeMargin(track.edge_margin_m);
  path.SetSpeedHelp(track.speed_help_any, track.speed_help_cars);
  path.SetWetPlaces(track.wet_places);
  path.SetBrakeScale(field * track.brake_scale * track.grip_scale);
  return path;
}

}  // namespace race_ai::core
