#include "race_ai/core/project.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace race_ai::core {
namespace {

struct CandidateRange {
  int start = 0;
  int count = 0;
};

struct SegmentProjection {
  int segment = 0;
  int next = 0;
  double fraction = 0.0;
  double x = 0.0;
  double y = 0.0;
  double distance_squared = 0.0;
};

CandidateRange CandidateSamples(const Centerline& centerline,
                                std::optional<double> hint_s,
                                int window_samples) {
  const int count = static_cast<int>(centerline.samples.size());
  if (!hint_s.has_value() || !std::isfinite(*hint_s)) {
    return CandidateRange{0, count};
  }
  const double clamped_hint =
      centerline.closed ? Wrap(*hint_s, centerline.length)
                        : Clamp(*hint_s, 0.0, centerline.length);
  const int center = static_cast<int>(
      std::lround(clamped_hint / centerline.ds));
  const int size = std::min(count, 2 * window_samples + 1);
  return CandidateRange{center - window_samples, size};
}

SegmentProjection ProjectSegment(const Vec2& position, int segment, int next,
                                 const CenterlineSample& a,
                                 const CenterlineSample& b) {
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
  return SegmentProjection{
      segment, next, fraction, x, y,
      (position.x - x) * (position.x - x) +
          (position.y - y) * (position.y - y)};
}

}  // namespace

Projection ProjectToCenterline(const Centerline& centerline, const Vec2& position,
                               std::optional<double> hint_s,
                               int window_samples) {
  const std::vector<CenterlineSample>& samples = centerline.samples;
  const int count = static_cast<int>(samples.size());
  const CandidateRange range =
      CandidateSamples(centerline, hint_s, window_samples);
  int nearest_index = 0;
  double nearest_distance_squared = std::numeric_limits<double>::infinity();
  for (int offset = 0; offset < range.count; ++offset) {
    const int raw = range.start + offset;
    const int index =
        centerline.closed ? ((raw % count) + count) % count
                          : static_cast<int>(Clamp(raw, 0, count - 1));
    const double dx = position.x - samples[index].x;
    const double dy = position.y - samples[index].y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared < nearest_distance_squared) {
      nearest_index = index;
      nearest_distance_squared = distance_squared;
    }
  }

  const int segment_count = centerline.closed ? count : count - 1;
  const int segments[2] = {
      nearest_index,
      centerline.closed ? (nearest_index - 1 + count) % count
                        : nearest_index - 1};
  bool has_best = false;
  SegmentProjection best;
  for (int segment : segments) {
    if (segment < 0 || segment >= segment_count) {
      continue;
    }
    const int next = (segment + 1) % count;
    const SegmentProjection projection =
        ProjectSegment(position, segment, next, samples[segment], samples[next]);
    if (!has_best || projection.distance_squared < best.distance_squared) {
      best = projection;
      has_best = true;
    }
  }

  const CenterlineSample& a = samples[best.segment];
  const CenterlineSample& b = samples[best.next];
  const double fraction = best.fraction;
  const double n_x = a.n_x + (b.n_x - a.n_x) * fraction;
  const double n_y = a.n_y + (b.n_y - a.n_y) * fraction;
  const double raw_normal_length = std::hypot(n_x, n_y);
  const double normal_length = raw_normal_length != 0.0 ? raw_normal_length : 1.0;
  const double n = ((position.x - best.x) * n_x +
                    (position.y - best.y) * n_y) /
                   normal_length;
  double s = a.s + centerline.ds * fraction;
  if (centerline.closed && s >= centerline.length) {
    s = 0.0;
  }
  double delta_s = 0.0;
  if (hint_s.has_value() && std::isfinite(*hint_s)) {
    delta_s =
        centerline.closed
            ? WrapSigned(s - Wrap(*hint_s, centerline.length), centerline.length)
            : s - Clamp(*hint_s, 0.0, centerline.length);
  }
  return Projection{s, n, best.x, best.y, std::sqrt(best.distance_squared),
                    delta_s};
}

}  // namespace race_ai::core
