#include "race_ai/core/path.hpp"

#include "race_ai/core/math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace race_ai::core {
namespace {

// Half-width of the smoothing over recorded road heights.
constexpr double kRoadSmoothingM = 10.0;

}  // namespace

PlannedPath::PlannedPath(Centerline centerline,
                         std::vector<double> base_offsets,
                         std::vector<double> base_curvature,
                         std::optional<SpeedProfile> speed_profile,
                         std::vector<Ramp> ramps)
    : centerline_(std::move(centerline)),
      speed_profile_(std::move(speed_profile)),
      ramps_(std::move(ramps)) {
  const std::size_t count = centerline_.samples.size();
  if (base_offsets.empty()) {
    base_offsets_.assign(count, 0.0);
  } else {
    if (base_offsets.size() != count) {
      throw std::invalid_argument("base offset count does not match centreline");
    }
    base_offsets_ = std::move(base_offsets);
  }
  if (base_curvature.empty()) {
    base_curvature_.assign(count, 0.0);
  } else {
    if (base_curvature.size() != count) {
      throw std::invalid_argument("base curvature count does not match centreline");
    }
    base_curvature_ = std::move(base_curvature);
  }
  if (speed_profile_.has_value() &&
      (speed_profile_->v_cap.size() != count ||
       speed_profile_->v_lap.size() != count)) {
    throw std::invalid_argument("speed profile count does not match centreline");
  }
  const int samples = static_cast<int>(count);
  if (samples < 3 || !(centerline_.ds > 0.0)) return;
  const auto neighbour = [&](int index) {
    return static_cast<std::size_t>(
        centerline_.closed ? ((index % samples) + samples) % samples
                           : std::max(0, std::min(samples - 1, index)));
  };
  const int reach = std::max(
      1, static_cast<int>(std::lround(kRoadSmoothingM / centerline_.ds)));
  road_height_.resize(count);
  for (int index = 0; index < samples; ++index) {
    double sum = 0.0;
    double weights = 0.0;
    for (int offset = -reach; offset <= reach; ++offset) {
      const double weight =
          0.5 + 0.5 * std::cos(kPi * offset / (reach + 1.0));
      sum += weight * centerline_.samples[neighbour(index + offset)].z;
      weights += weight;
    }
    road_height_[static_cast<std::size_t>(index)] = sum / weights;
  }
  road_grade_.resize(count);
  vertical_curvature_.resize(count);
  for (int index = 0; index < samples; ++index) {
    const double before = road_height_[neighbour(index - 1)];
    const double here = road_height_[neighbour(index)];
    const double after = road_height_[neighbour(index + 1)];
    const std::size_t at = static_cast<std::size_t>(index);
    // The ends of an open course repeat their last sample.
    const bool end =
        !centerline_.closed && (index == 0 || index == samples - 1);
    road_grade_[at] =
        (after - before) / ((end ? 1.0 : 2.0) * centerline_.ds);
    vertical_curvature_[at] =
        end ? 0.0
            : (after - 2.0 * here + before) / (centerline_.ds * centerline_.ds);
  }
}

RampValue PlannedPath::CosineRamp(double s, double start_s, double end_s,
                                  double from_offset, double to_offset) {
  if (!(end_s > start_s)) {
    return RampValue{to_offset, 0.0};
  }
  if (s <= start_s) {
    return RampValue{from_offset, 0.0};
  }
  if (s >= end_s) {
    return RampValue{to_offset, 0.0};
  }
  const double u = (s - start_s) / (end_s - start_s);
  const double delta = to_offset - from_offset;
  return RampValue{
      from_offset + delta * (1.0 - std::cos(kPi * u)) * 0.5,
      (delta * kPi * std::sin(kPi * u)) / (2.0 * (end_s - start_s))};
}

PlannedPath::IndexSample PlannedPath::IndexAt(double s) const {
  const double distance =
      centerline_.closed ? Wrap(s, centerline_.length)
                         : Clamp(s, 0.0, centerline_.length);
  const double raw = distance / centerline_.ds;
  const int low_raw = static_cast<int>(std::floor(raw));
  const int count = static_cast<int>(centerline_.samples.size());
  const int high = centerline_.closed
                       ? (low_raw + 1) % count
                       : std::min(count - 1, low_raw + 1);
  const int bounded_low = centerline_.closed
                              ? ((low_raw % count) + count) % count
                              : std::min(count - 1, low_raw);
  return IndexSample{bounded_low, high, raw - std::floor(raw)};
}

PlannedPathSample PlannedPath::SampleAt(double s) const {
  const double wrapped_s = centerline_.closed
                               ? Wrap(s, centerline_.length)
                               : Clamp(s, 0.0, centerline_.length);
  const IndexSample index = IndexAt(wrapped_s);
  const CenterlineSample& a = centerline_.samples[index.low];
  const CenterlineSample& b = centerline_.samples[index.high];
  const double base_n =
      Lerp(base_offsets_[index.low], base_offsets_[index.high], index.fraction);
  const double n_x = Lerp(a.n_x, b.n_x, index.fraction);
  const double n_y = Lerp(a.n_y, b.n_y, index.fraction);
  const double raw_normal_length = std::hypot(n_x, n_y);
  const double normal_length = raw_normal_length != 0.0 ? raw_normal_length : 1.0;
  const double unit_n_x = n_x / normal_length;
  const double unit_n_y = n_y / normal_length;
  const double center_x = Lerp(a.x, b.x, index.fraction);
  const double center_y = Lerp(a.y, b.y, index.fraction);
  double n = base_n;
  for (const Ramp& ramp : ramps_) {
    n += CosineRamp(wrapped_s, ramp.start_s, ramp.end_s, ramp.from_offset,
                    ramp.to_offset)
             .offset;
  }
  return PlannedPathSample{wrapped_s,
                           center_x + n * unit_n_x,
                           center_y + n * unit_n_y,
                           Lerp(a.z, b.z, index.fraction),
                           n,
                           unit_n_x,
                           unit_n_y};
}

double PlannedPath::OffsetAt(double s) const { return SampleAt(s).n; }

double PlannedPath::CurvatureAt(double s) const {
  const IndexSample index = IndexAt(s);
  return Lerp(base_curvature_[index.low], base_curvature_[index.high],
              index.fraction);
}

double PlannedPath::VCapAt(double s) const {
  if (!speed_profile_.has_value()) {
    throw std::logic_error("path has no baked speed profile");
  }
  const IndexSample index = IndexAt(s);
  return Lerp(speed_profile_->v_cap[index.low],
              speed_profile_->v_cap[index.high], index.fraction);
}

void PlannedPath::SetGripSpeedCap(std::vector<double> v_cap) {
  if (!speed_profile_.has_value() ||
      v_cap.size() != speed_profile_->v_cap.size()) {
    throw std::invalid_argument("grip speed plan does not match the path");
  }
  grip_v_cap_ = std::move(v_cap);
}

double PlannedPath::GripVCapAt(double s) const {
  if (grip_v_cap_.empty()) return VCapAt(s);
  const IndexSample index = IndexAt(s);
  return Lerp(grip_v_cap_[index.low], grip_v_cap_[index.high], index.fraction);
}

void PlannedPath::SetPaceSpeedCap(std::vector<double> v_cap) {
  if (!speed_profile_.has_value() ||
      v_cap.size() != speed_profile_->v_cap.size()) {
    throw std::invalid_argument("pace speed plan does not match the path");
  }
  pace_v_cap_ = std::move(v_cap);
}

double PlannedPath::PaceVCapAt(double s) const {
  if (pace_v_cap_.empty()) return VCapAt(s);
  const IndexSample index = IndexAt(s);
  return Lerp(pace_v_cap_[index.low], pace_v_cap_[index.high], index.fraction);
}

void PlannedPath::SetClearSpeedCap(std::vector<double> v_cap) {
  if (!speed_profile_.has_value() ||
      v_cap.size() != speed_profile_->v_cap.size()) {
    throw std::invalid_argument("clear-road speed plan does not match the path");
  }
  clear_v_cap_ = std::move(v_cap);
}

double PlannedPath::ClearVCapAt(double s) const {
  if (clear_v_cap_.empty()) return PaceVCapAt(s);
  const IndexSample index = IndexAt(s);
  return Lerp(clear_v_cap_[index.low], clear_v_cap_[index.high],
              index.fraction);
}

void PlannedPath::SetCautiousSpeedCap(std::vector<double> v_cap) {
  if (!speed_profile_.has_value() ||
      v_cap.size() != speed_profile_->v_cap.size()) {
    throw std::invalid_argument("cautious speed plan does not match the path");
  }
  cautious_v_cap_ = std::move(v_cap);
}

double PlannedPath::CautiousVCapAt(double s) const {
  if (cautious_v_cap_.empty()) return VCapAt(s);
  const IndexSample index = IndexAt(s);
  return Lerp(cautious_v_cap_[index.low], cautious_v_cap_[index.high],
              index.fraction);
}

double PlannedPath::WetPlaceShareAt(double s) const {
  constexpr double kRampM = 40.0;
  double share = 1.0;
  for (const WetPlace& place : wet_places_) {
    const auto away = [&](double at) {
      return std::max({place.from_m - at, at - place.to_m, 0.0});
    };
    double distance = away(s);
    if (centerline_.closed) {
      distance = std::min({distance, away(s + centerline_.length),
                           away(s - centerline_.length)});
    }
    share = std::min(share, 1.0 - (1.0 - place.share) *
                                      std::max(0.0, 1.0 - distance / kRampM));
  }
  return share;
}

double PlannedPath::RoadHeightAt(double s) const {
  if (road_height_.empty()) return 0.0;
  const IndexSample index = IndexAt(s);
  return Lerp(road_height_[index.low], road_height_[index.high],
              index.fraction);
}

double PlannedPath::RoadGradeAt(double s) const {
  if (road_grade_.empty()) return 0.0;
  const IndexSample index = IndexAt(s);
  return Lerp(road_grade_[index.low], road_grade_[index.high], index.fraction);
}

double PlannedPath::VerticalCurvatureAt(double s) const {
  if (vertical_curvature_.empty()) return 0.0;
  const IndexSample index = IndexAt(s);
  return Lerp(vertical_curvature_[index.low], vertical_curvature_[index.high],
              index.fraction);
}

PlannedPathPoint PlannedPath::PointAt(double s) const {
  const PlannedPathSample sample = SampleAt(s);
  return PlannedPathPoint{sample.x, sample.y, sample.z, sample.s, sample.n};
}

LaneBounds PlannedPath::LaneBoundsAt(double s, double margin_m) const {
  const IndexSample index = IndexAt(s);
  const CenterlineSample& a = centerline_.samples[index.low];
  const CenterlineSample& b = centerline_.samples[index.high];
  const double base_offset =
      Lerp(base_offsets_[index.low], base_offsets_[index.high], index.fraction);
  const double width_negative = Lerp(a.w_l, b.w_l, index.fraction);
  const double width_positive = Lerp(a.w_r, b.w_r, index.fraction);
  double lower = -width_negative + margin_m - base_offset;
  double upper = width_positive - margin_m - base_offset;
  if (lower > upper) {
    const double midpoint = (lower + upper) * 0.5;
    lower = midpoint;
    upper = midpoint;
  }
  return LaneBounds{lower, upper};
}

LaneBounds PlannedPath::OpenBoundsAt(double s, double margin_m) const {
  const IndexSample index = IndexAt(s);
  const CenterlineSample& a = centerline_.samples[index.low];
  const CenterlineSample& b = centerline_.samples[index.high];
  LaneBounds bounds = LaneBoundsAt(s, margin_m);
  bounds.minimum_offset_m -= std::min(a.open_l, b.open_l);
  bounds.maximum_offset_m += std::min(a.open_r, b.open_r);
  return bounds;
}

Vec2 PlannedPath::TangentAt(double s, std::optional<double> span_m) const {
  const double span = span_m.has_value()
                          ? *span_m
                          : std::max(centerline_.ds * 0.5, 1e-6);
  const PlannedPathPoint before = PointAt(s - span);
  const PlannedPathPoint after = PointAt(s + span);
  const double dx = after.x - before.x;
  const double dy = after.y - before.y;
  const double length = std::hypot(dx, dy);
  if (length > 1e-12) {
    return Vec2{dx / length, dy / length};
  }
  const PlannedPathSample sample = SampleAt(s);
  return Vec2{sample.n_y, -sample.n_x};
}

PathProjection PlannedPath::Project(const Vec2& position,
                                    std::optional<double> hint_s,
                                    int window_samples) const {
  const int count = static_cast<int>(centerline_.samples.size());
  int center_index = 0;
  if (hint_s.has_value() && std::isfinite(*hint_s)) {
    const double clamped_hint =
        centerline_.closed ? Wrap(*hint_s, centerline_.length)
                           : Clamp(*hint_s, 0.0, centerline_.length);
    center_index = static_cast<int>(
        std::lround(clamped_hint / centerline_.ds));
  }
  const int window = std::min(count, 2 * window_samples + 1);
  const int half_window = window / 2;
  if (!hint_s.has_value() && !centerline_.closed && window >= count) {
    // The whole road: an open one does not go on from its end at its start.
    center_index = half_window;
  }
  int nearest_index = 0;
  double nearest_distance_squared = std::numeric_limits<double>::infinity();
  for (int offset = 0; offset < window; ++offset) {
    const int raw = center_index - half_window + offset;
    const int index =
        centerline_.closed
            ? ((raw % count) + count) % count
            : static_cast<int>(Clamp(raw, 0, count - 1));
    const PlannedPathPoint point = PointAt(centerline_.samples[index].s);
    const double dx = position.x - point.x;
    const double dy = position.y - point.y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared < nearest_distance_squared) {
      nearest_distance_squared = distance_squared;
      nearest_index = index;
    }
  }

  const int segment_starts[2] = {
      nearest_index,
      centerline_.closed ? (nearest_index - 1 + count) % count
                         : nearest_index - 1};
  bool has_best = false;
  double best_s = 0.0;
  double best_distance_squared = 0.0;
  for (int index : segment_starts) {
    const int next =
        centerline_.closed ? (index + 1) % count : index + 1;
    if (index < 0 || index >= count || next < 0 || next >= count) {
      continue;
    }
    const double start_s = centerline_.samples[index].s;
    const double end_s = centerline_.closed && next == 0
                             ? centerline_.length
                             : centerline_.samples[next].s;
    const double period = end_s - start_s;
    if (!(period > 1e-9)) {
      continue;
    }
    const PlannedPathPoint a = PointAt(start_s);
    const PlannedPathPoint b = PointAt(end_s);
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    const double fraction =
        length_squared > 1e-12
            ? Clamp(((position.x - a.x) * dx + (position.y - a.y) * dy) /
                        length_squared,
                    0.0, 1.0)
            : 0.0;
    const double x = a.x + dx * fraction;
    const double y = a.y + dy * fraction;
    const double distance_squared = (position.x - x) * (position.x - x) +
                                    (position.y - y) * (position.y - y);
    if (!has_best || distance_squared < best_distance_squared) {
      const double raw_s = start_s + period * fraction;
      best_s = centerline_.closed ? Wrap(raw_s, centerline_.length)
                                  : Clamp(raw_s, 0.0, centerline_.length);
      best_distance_squared = distance_squared;
      has_best = true;
    }
  }
  if (!has_best) {
    best_s = centerline_.samples[nearest_index].s;
    best_distance_squared = nearest_distance_squared;
  }
  const PlannedPathPoint point = PointAt(best_s);
  const Vec2 tangent = TangentAt(best_s);
  const double signed_lateral =
      (position.x - point.x) * -tangent.y +
      (position.y - point.y) * tangent.x;
  return PathProjection{best_s,
                        signed_lateral,
                        point.x,
                        point.y,
                        tangent.x,
                        tangent.y,
                        std::atan2(tangent.y, tangent.x),
                        std::sqrt(best_distance_squared)};
}

PathProjection PlannedPath::ProjectAnywhere(const Vec2& position,
                                            const Vec2& heading) const {
  // A pass the other way counts as this much further off. More than a street is
  // wide, less than it takes to prefer another street.
  constexpr double kOtherWayM = 15.0;
  const auto& samples = centerline_.samples;
  std::size_t nearest = 0;
  double least = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < samples.size(); ++index) {
    const PlannedPathPoint point = PointAt(samples[index].s);
    const bool other_way = samples[index].t_x * heading.x +
                               samples[index].t_y * heading.y < 0.0;
    const double distance =
        std::hypot(position.x - point.x, position.y - point.y) +
        (other_way ? kOtherWayM : 0.0);
    if (distance < least) {
      least = distance;
      nearest = index;
    }
  }
  return Project(position, samples[nearest].s, 3);
}

}  // namespace race_ai::core
