#include "race_ai/core/racing_line.hpp"

#include "race_ai/core/curvature.hpp"

#include <algorithm>
#include <cmath>

namespace race_ai::core {
namespace {

constexpr double kNewtonStepM = 0.01;
constexpr double kMaxOffsetStepM = 0.5;
constexpr double kConvergenceM = 0.001;

int WrappedIndex(int index, int count) { return ((index % count) + count) % count; }

Vec2 PointAt(const CenterlineSample& sample, double offset) {
  return Vec2{sample.x + offset * sample.n_x, sample.y + offset * sample.n_y};
}

double OffsetGivingCurvature(const std::vector<CenterlineSample>& samples,
                             const int indices[3],
                             const std::vector<double>& offsets, double target,
                             const std::vector<double>& lower,
                             const std::vector<double>& upper) {
  const int left = indices[0];
  const int middle = indices[1];
  const int right = indices[2];
  const auto curvature_at = [&](double middle_offset) {
    return SignedCurvaturePoints(PointAt(samples[left], offsets[left]),
                                 PointAt(samples[middle], middle_offset),
                                 PointAt(samples[right], offsets[right]));
  };
  const double curvature = curvature_at(offsets[middle]);
  const double curvature_delta =
      curvature_at(offsets[middle] + kNewtonStepM);
  const double slope = (curvature_delta - curvature) / kNewtonStepM;
  if (std::abs(slope) < 1e-12) {
    return offsets[middle];
  }
  const double step = Clamp((target - curvature) / slope, -kMaxOffsetStepM,
                            kMaxOffsetStepM);
  return Clamp(offsets[middle] + step, lower[middle], upper[middle]);
}

}  // namespace

RacingLine BakeRacingLine(const Centerline& centerline,
                          const RacingLineOptions& options) {
  const std::vector<CenterlineSample>& samples = centerline.samples;
  const int count = static_cast<int>(samples.size());
  const bool closed = centerline.closed;
  RacingLine result;
  result.margin = options.vehicle_half_width_m + options.edge_margin_m;
  result.lower.resize(samples.size());
  result.upper.resize(samples.size());
  result.offsets.resize(samples.size());
  for (int index = 0; index < count; ++index) {
    result.lower[index] = -samples[index].w_l + result.margin;
    result.upper[index] = samples[index].w_r - result.margin;
    result.offsets[index] =
        Clamp(0.0, result.lower[index], result.upper[index]);
  }

  for (int step : options.levels) {
    if (step <= 0) {
      continue;
    }
    for (int iteration = 0; iteration < options.iterations_per_level;
         ++iteration) {
      double maximum_change = 0.0;
      for (int index = 0; index < count; index += step) {
        if (!closed && (index == 0 || index == count - 1)) {
          continue;
        }
        const int raw[5] = {index - 2 * step, index - step, index, index + step,
                            index + 2 * step};
        if (!closed && (raw[0] < 0 || raw[4] >= count)) {
          continue;
        }
        const int a = closed ? WrappedIndex(raw[0], count) : raw[0];
        const int b = closed ? WrappedIndex(raw[1], count) : raw[1];
        const int c = closed ? WrappedIndex(raw[3], count) : raw[3];
        const int d = closed ? WrappedIndex(raw[4], count) : raw[4];
        const double k_previous = SignedCurvaturePoints(
            PointAt(samples[a], result.offsets[a]),
            PointAt(samples[b], result.offsets[b]),
            PointAt(samples[index], result.offsets[index]));
        const double k_next = SignedCurvaturePoints(
            PointAt(samples[index], result.offsets[index]),
            PointAt(samples[c], result.offsets[c]),
            PointAt(samples[d], result.offsets[d]));
        const double target = (k_previous + k_next) / 2.0;
        const int indices[3] = {b, index, c};
        const double next = OffsetGivingCurvature(
            samples, indices, result.offsets, target, result.lower,
            result.upper);
        maximum_change =
            std::max(maximum_change, std::abs(next - result.offsets[index]));
        result.offsets[index] = next;
      }
      if (maximum_change < kConvergenceM) {
        break;
      }
    }

    if (step > 1) {
      const int half = step / 2;
      for (int index = half; index < count; index += step) {
        int before = index - half;
        int after = index + half;
        if (closed) {
          before = WrappedIndex(before, count);
          after = WrappedIndex(after, count);
        }
        if (before < 0 || after >= count) {
          continue;
        }
        result.offsets[index] =
            Clamp((result.offsets[before] + result.offsets[after]) / 2.0,
                  result.lower[index], result.upper[index]);
      }
    }
  }

  result.points.resize(samples.size());
  for (int index = 0; index < count; ++index) {
    result.points[index] = PointAt(samples[index], result.offsets[index]);
  }
  result.kappa = ComputeCurvature(result.points, closed);
  return result;
}

}  // namespace race_ai::core
