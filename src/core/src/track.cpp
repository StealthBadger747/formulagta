#include "race_ai/core/track.hpp"

#include "race_ai/core/math.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace race_ai::core {
namespace {

constexpr int kSplineSubdivisions = 64;

struct DensePoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double width_left = 0.0;
  double width_right = 0.0;
};

struct DenseTrack {
  std::vector<DensePoint> points;
  std::vector<double> cumulative;
  double length = 0.0;
};

double Knot(const DensePoint& a, const DensePoint& b) {
  return std::max(std::sqrt(std::hypot(b.x - a.x, b.y - a.y, b.z - a.z)), 1e-6);
}

DensePoint InterpolateAt(const DensePoint& a, const DensePoint& b, double t,
                         double ta, double tb) {
  const double fraction = (t - ta) / (tb - ta);
  return DensePoint{a.x + (b.x - a.x) * fraction,
                    a.y + (b.y - a.y) * fraction,
                    a.z + (b.z - a.z) * fraction, 0.0, 0.0};
}

DensePoint InterpolateCentripetal(const DensePoint& p0, const DensePoint& p1,
                                  const DensePoint& p2, const DensePoint& p3,
                                  double u) {
  const double t0 = 0.0;
  const double t1 = t0 + Knot(p0, p1);
  const double t2 = t1 + Knot(p1, p2);
  const double t3 = t2 + Knot(p2, p3);
  const double t = t1 + (t2 - t1) * u;

  const DensePoint a1 = InterpolateAt(p0, p1, t, t0, t1);
  const DensePoint a2 = InterpolateAt(p1, p2, t, t1, t2);
  const DensePoint a3 = InterpolateAt(p2, p3, t, t2, t3);
  const DensePoint b1 = InterpolateAt(a1, a2, t, t0, t2);
  const DensePoint b2 = InterpolateAt(a2, a3, t, t1, t3);
  return InterpolateAt(b1, b2, t, t1, t2);
}

DensePoint ExtendedCheckpoint(const std::vector<Checkpoint>& checkpoints,
                              int index, bool closed) {
  const int count = static_cast<int>(checkpoints.size());
  if (closed) {
    const Checkpoint& checkpoint = checkpoints[((index % count) + count) % count];
    return DensePoint{checkpoint.x, checkpoint.y, checkpoint.z,
                      checkpoint.width_left, checkpoint.width_right};
  }
  if (index < 0) {
    const Checkpoint& first = checkpoints[0];
    const Checkpoint& second = checkpoints[1];
    return DensePoint{2.0 * first.x - second.x, 2.0 * first.y - second.y,
                      2.0 * first.z - second.z, 0.0, 0.0};
  }
  if (index >= count) {
    const Checkpoint& last = checkpoints[count - 1];
    const Checkpoint& previous = checkpoints[count - 2];
    return DensePoint{2.0 * last.x - previous.x, 2.0 * last.y - previous.y,
                      2.0 * last.z - previous.z, 0.0, 0.0};
  }
  const Checkpoint& checkpoint = checkpoints[index];
  return DensePoint{checkpoint.x, checkpoint.y, checkpoint.z,
                    checkpoint.width_left, checkpoint.width_right};
}

DenseTrack Densify(const Track& track) {
  const int checkpoint_count = static_cast<int>(track.checkpoints.size());
  const int segment_count = track.closed ? checkpoint_count : checkpoint_count - 1;
  DenseTrack dense;
  dense.points.reserve(segment_count * kSplineSubdivisions + 1);
  for (int segment = 0; segment < segment_count; ++segment) {
    const DensePoint p0 = ExtendedCheckpoint(track.checkpoints, segment - 1,
                                             track.closed);
    const DensePoint p1 = ExtendedCheckpoint(track.checkpoints, segment,
                                             track.closed);
    const DensePoint p2 = ExtendedCheckpoint(track.checkpoints, segment + 1,
                                             track.closed);
    const DensePoint p3 = ExtendedCheckpoint(track.checkpoints, segment + 2,
                                             track.closed);
    for (int part = segment == 0 ? 0 : 1; part <= kSplineSubdivisions; ++part) {
      const double u = static_cast<double>(part) / kSplineSubdivisions;
      DensePoint position = InterpolateCentripetal(p0, p1, p2, p3, u);
      position.width_left =
          p1.width_left + (p2.width_left - p1.width_left) * u;
      position.width_right =
          p1.width_right + (p2.width_right - p1.width_right) * u;
      dense.points.push_back(position);
    }
  }
  dense.cumulative.resize(dense.points.size(), 0.0);
  for (std::size_t index = 1; index < dense.points.size(); ++index) {
    dense.cumulative[index] =
        dense.cumulative[index - 1] +
        std::hypot(dense.points[index].x - dense.points[index - 1].x,
                   dense.points[index].y - dense.points[index - 1].y);
  }
  dense.length = dense.cumulative.empty() ? 0.0 : dense.cumulative.back();
  return dense;
}

DensePoint PointAtDistance(const DenseTrack& dense, double distance) {
  const auto lower = std::lower_bound(dense.cumulative.begin(),
                                      dense.cumulative.end(), distance);
  const int raw_index = static_cast<int>(lower - dense.cumulative.begin());
  const int index = std::min(static_cast<int>(dense.points.size()) - 1,
                             std::max(1, raw_index));
  const int before = index - 1;
  const double span = dense.cumulative[index] - dense.cumulative[before];
  const double fraction =
      span > 1e-12 ? (distance - dense.cumulative[before]) / span : 0.0;
  const DensePoint& a = dense.points[before];
  const DensePoint& b = dense.points[index];
  return DensePoint{a.x + (b.x - a.x) * fraction,
                    a.y + (b.y - a.y) * fraction,
                    a.z + (b.z - a.z) * fraction,
                    a.width_left + (b.width_left - a.width_left) * fraction,
                    a.width_right + (b.width_right - a.width_right) * fraction};
}

std::vector<double> MedianWidths(const std::vector<double>& values, bool closed,
                                 int radius = 2) {
  const int count = static_cast<int>(values.size());
  std::vector<double> result(values.size(), 0.0);
  for (int index = 0; index < count; ++index) {
    std::vector<double> window;
    window.reserve(static_cast<std::size_t>(radius * 2 + 1));
    for (int offset = -radius; offset <= radius; ++offset) {
      int target = index + offset;
      target = closed ? ((target % count) + count) % count
                      : std::min(count - 1, std::max(0, target));
      window.push_back(values[target]);
    }
    result[index] = Median(window);
  }
  return result;
}

void ValidateTrack(const Track& track, double requested_spacing_m) {
  if (!(requested_spacing_m > 0.0) || !std::isfinite(requested_spacing_m)) {
    throw std::range_error("sample spacing must be positive");
  }
  if (track.id.empty()) {
    throw std::invalid_argument("track.id must be a non-empty string");
  }
  if (track.checkpoints.size() < 3) {
    throw std::invalid_argument("track.checkpoints must contain at least three points");
  }
  for (const Checkpoint& checkpoint : track.checkpoints) {
    if (!std::isfinite(checkpoint.x) || !std::isfinite(checkpoint.y) ||
        !std::isfinite(checkpoint.z) || !std::isfinite(checkpoint.width_left) ||
        !std::isfinite(checkpoint.width_right)) {
      throw std::invalid_argument("checkpoint contains a non-finite value");
    }
    if (!(checkpoint.width_left > 0.0) || !(checkpoint.width_right > 0.0)) {
      throw std::range_error("checkpoint widths must be positive");
    }
  }
}

}  // namespace

Centerline BuildCenterline(const Track& track, double requested_spacing_m) {
  ValidateTrack(track, requested_spacing_m);
  const DenseTrack dense = Densify(track);
  const int count = track.closed
                        ? std::max(3, static_cast<int>(std::lround(
                                          dense.length / requested_spacing_m)))
                        : std::max(2, static_cast<int>(std::ceil(
                                          dense.length / requested_spacing_m -
                                          1e-12)) +
                                          1);
  const double actual_spacing =
      track.closed ? dense.length / count
                   : count > 1 ? dense.length / (count - 1)
                               : requested_spacing_m;

  Centerline result;
  result.id = track.id;
  result.name = track.name;
  result.closed = track.closed;
  result.length = dense.length;
  result.requested_spacing_m = requested_spacing_m;
  result.ds = actual_spacing;
  result.samples.resize(static_cast<std::size_t>(count));
  for (int index = 0; index < count; ++index) {
    const double s = index * actual_spacing;
    const DensePoint point = PointAtDistance(dense, std::min(dense.length, s));
    result.samples[index] = CenterlineSample{
        s, point.x, point.y, point.z, point.width_left, point.width_right,
        0.0, 0.0, 0.0, 0.0};
  }

  std::vector<double> width_left(count, 0.0);
  std::vector<double> width_right(count, 0.0);
  for (int index = 0; index < count; ++index) {
    width_left[index] = result.samples[index].w_l;
    width_right[index] = result.samples[index].w_r;
  }
  const std::vector<double> filtered_left =
      MedianWidths(width_left, track.closed);
  const std::vector<double> filtered_right =
      MedianWidths(width_right, track.closed);
  for (int index = 0; index < count; ++index) {
    const int previous = track.closed
                             ? (index - 1 + count) % count
                             : std::max(0, index - 1);
    const int next = track.closed ? (index + 1) % count
                                  : std::min(count - 1, index + 1);
    const Normalized2 tangent = Normalize2(
        result.samples[next].x - result.samples[previous].x,
        result.samples[next].y - result.samples[previous].y);
    CenterlineSample& sample = result.samples[index];
    sample.w_l = filtered_left[index];
    sample.w_r = filtered_right[index];
    sample.t_x = tangent.x;
    sample.t_y = tangent.y;
    sample.n_x = -tangent.y;
    sample.n_y = tangent.x;
  }
  return result;
}

Track TrackFromJson(const JsonValue& value) {
  if (!value.IsObject()) {
    throw std::invalid_argument("track must be a JSON object");
  }
  const JsonValue* id = value.Find("id");
  const JsonValue* closed = value.Find("closed");
  const JsonValue* checkpoints = value.Find("checkpoints");
  if (!id || !id->IsString() || id->AsString().empty()) {
    throw std::invalid_argument("track.id must be a non-empty string");
  }
  if (!closed || !closed->IsBool()) {
    throw std::invalid_argument("track.closed must be boolean");
  }
  if (!checkpoints || !checkpoints->IsArray() ||
      checkpoints->AsArray().size() < 3) {
    throw std::invalid_argument(
        "track.checkpoints must contain at least three points");
  }
  Track track;
  track.id = id->AsString();
  if (const JsonValue* name = value.Find("name"); name && name->IsString()) {
    track.name = name->AsString();
  }
  track.closed = closed->AsBool();
  for (const JsonValue& candidate : checkpoints->AsArray()) {
    if (!candidate.IsObject()) {
      throw std::invalid_argument("track checkpoint must be an object");
    }
    const JsonValue* x = candidate.Find("x");
    const JsonValue* y = candidate.Find("y");
    const JsonValue* z = candidate.Find("z");
    const JsonValue* width_left = candidate.Find("widthLeft");
    const JsonValue* width_right = candidate.Find("widthRight");
    if (!x || !y || !z || !width_left || !width_right || !x->IsNumber() ||
        !y->IsNumber() || !z->IsNumber() || !width_left->IsNumber() ||
        !width_right->IsNumber()) {
      throw std::invalid_argument("track checkpoint has invalid fields");
    }
    track.checkpoints.push_back(Checkpoint{x->AsNumber(), y->AsNumber(),
                                           z->AsNumber(),
                                           width_left->AsNumber(),
                                           width_right->AsNumber()});
  }
  ValidateTrack(track, 2.0);
  return track;
}

}  // namespace race_ai::core
