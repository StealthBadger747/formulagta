#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace race_ai::core {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = kPi * 2.0;

template <typename T>
constexpr T Clamp(T value, T minimum, T maximum) {
  return std::min(maximum, std::max(minimum, value));
}

constexpr double Lerp(double a, double b, double t) {
  return a + (b - a) * t;
}

inline double InverseLerp(double a, double b, double value) {
  return a == b ? 0.0 : (value - a) / (b - a);
}

constexpr double Remap(double value, double in_min, double in_max,
                       double out_min, double out_max) {
  return out_min + (out_max - out_min) * ((value - in_min) / (in_max - in_min));
}

inline double Wrap(double value, double period) {
  if (!(period > 0.0)) {
    throw std::range_error("wrap period must be positive");
  }
  const double result = std::fmod(std::fmod(value, period) + period, period);
  return result == period ? 0.0 : result;
}

inline double WrapSigned(double value, double period) {
  return Wrap(value + period / 2.0, period) - period / 2.0;
}

inline double WrapAngle(double angle) { return WrapSigned(angle, kTau); }

inline double AngleDifference(double target, double current) {
  return WrapAngle(target - current);
}

inline double SignedPow(double value, double exponent) {
  const double magnitude = std::pow(std::abs(value), exponent);
  return value > 0.0 ? magnitude : value < 0.0 ? -magnitude : 0.0;
}

inline double MoveToward(double current, double target, double max_delta) {
  if (std::abs(target - current) <= max_delta) {
    return target;
  }
  return current + (target > current ? max_delta : -max_delta);
}

inline double Smoothstep(double t) {
  const double x = Clamp(t, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

inline double Median(std::vector<double> values) {
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  return values.size() % 2 == 0 ? (values[middle - 1] + values[middle]) / 2.0
                                : values[middle];
}

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

struct Normalized2 {
  double x = 0.0;
  double y = 0.0;
  double length = 0.0;
};

inline Normalized2 Normalize2(double x, double y) {
  const double length = std::hypot(x, y);
  return length > 0.0 ? Normalized2{x / length, y / length, length}
                      : Normalized2{0.0, 0.0, 0.0};
}

constexpr double Cross2(double ax, double ay, double bx, double by) {
  return ax * by - ay * bx;
}

constexpr double Dot2(double ax, double ay, double bx, double by) {
  return ax * bx + ay * by;
}

}  // namespace race_ai::core
