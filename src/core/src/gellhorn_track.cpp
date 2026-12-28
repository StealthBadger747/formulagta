#include "race_ai/core/gellhorn_track.hpp"

#include "race_ai/core/math.hpp"

#include <cstddef>
#include <vector>

namespace race_ai::core {
namespace {

struct GellhornTrackRow {
  double x;
  double y;
  double z;
  double width_negative;
  double width_positive;
};

#include "gellhorn_track_data.inc"

}  // namespace

Centerline GellhornCenterline() {
  Centerline centerline;
  centerline.id = "gellhorn-v024-fit";
  centerline.name = "Gellhorn fitted race corridor";
  centerline.closed = true;
  centerline.length = kGellhornLengthM;
  centerline.requested_spacing_m = 2.0;
  centerline.ds = kGellhornSpacingM;
  const std::size_t count =
      sizeof(kGellhornRows) / sizeof(kGellhornRows[0]);
  centerline.samples.resize(count);
  for (std::size_t index = 0; index < count; ++index) {
    const GellhornTrackRow& row = kGellhornRows[index];
    const GellhornTrackRow& previous =
        kGellhornRows[(index + count - 1) % count];
    const GellhornTrackRow& next = kGellhornRows[(index + 1) % count];
    const Normalized2 tangent =
        Normalize2(next.x - previous.x, next.y - previous.y);
    CenterlineSample& sample = centerline.samples[index];
    sample.s = static_cast<double>(index) * kGellhornSpacingM;
    sample.x = row.x;
    sample.y = row.y;
    sample.z = row.z;
    // PlannedPath treats w_l as capacity toward negative offsets (right) and
    // w_r as capacity toward positive offsets (left).
    sample.w_l = row.width_negative;
    sample.w_r = row.width_positive;
    sample.t_x = tangent.x;
    sample.t_y = tangent.y;
    sample.n_x = -tangent.y;
    sample.n_y = tangent.x;
  }
  return centerline;
}

std::vector<Vec3> GellhornCheckpoints() {
  return {Vec3{-7120.7, 2172.5, 14.6}, Vec3{-6778.6, 2392.4, 17.6},
          Vec3{-6579.0, 2512.7, 17.6}, Vec3{-6724.2, 2210.4, 17.6},
          Vec3{-7056.5, 1917.6, 16.7}};
}

PlannedPath BakeGellhornPath(const GellhornPathOptions& options) {
  return BakePath(GellhornCenterline(), options);
}

}  // namespace race_ai::core
