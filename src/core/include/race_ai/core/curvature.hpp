#pragma once

#include "race_ai/core/math.hpp"

#include <vector>

namespace race_ai::core {

double SignedCurvaturePoints(const Vec2& a, const Vec2& b, const Vec2& c);
std::vector<double> ComputeCurvature(const std::vector<Vec2>& points,
                                     bool closed);
double OffsetCurvature(double kappa, double offset_m);

}  // namespace race_ai::core
