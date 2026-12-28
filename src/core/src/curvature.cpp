#include "race_ai/core/curvature.hpp"

#include <cmath>

namespace race_ai::core {

double SignedCurvaturePoints(const Vec2& a, const Vec2& b, const Vec2& c) {
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double bcx = c.x - b.x;
  const double bcy = c.y - b.y;
  const double cax = c.x - a.x;
  const double cay = c.y - a.y;
  const double ab = std::hypot(abx, aby);
  const double bc = std::hypot(bcx, bcy);
  const double ca = std::hypot(cax, cay);
  const double denominator = ab * bc * ca;
  return denominator > 1e-12 ? (2.0 * Cross2(abx, aby, bcx, bcy)) / denominator
                             : 0.0;
}

std::vector<double> ComputeCurvature(const std::vector<Vec2>& points,
                                     bool closed) {
  const int count = static_cast<int>(points.size());
  std::vector<double> raw(points.size(), 0.0);
  for (int index = 0; index < count; ++index) {
    const int previous =
        closed ? (index - 1 + count) % count : std::max(0, index - 1);
    const int next = closed ? (index + 1) % count : std::min(count - 1, index + 1);
    raw[index] = SignedCurvaturePoints(points[previous], points[index], points[next]);
  }
  std::vector<double> smoothed(points.size(), 0.0);
  for (int index = 0; index < count; ++index) {
    const int previous =
        closed ? (index - 1 + count) % count : std::max(0, index - 1);
    const int next = closed ? (index + 1) % count : std::min(count - 1, index + 1);
    smoothed[index] = (raw[previous] + raw[index] + raw[next]) / 3.0;
  }
  return smoothed;
}

double OffsetCurvature(double kappa, double offset_m) {
  const double denominator = 1.0 - offset_m * kappa;
  if (std::abs(denominator) < 1e-6) {
    const double sign = kappa != 0.0 ? (kappa > 0.0 ? 1.0 : -1.0) : 1.0;
    return sign * 1e6;
  }
  return kappa / denominator;
}

}  // namespace race_ai::core
