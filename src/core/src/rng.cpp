#include "race_ai/core/rng.hpp"

#include "race_ai/core/math.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace race_ai::core {
namespace {

constexpr double kUint32Range = 4294967296.0;
constexpr double kNumberEpsilon = 2.220446049250313e-16;

std::uint32_t Mix32(std::uint32_t value) {
  value = (value ^ (value >> 16)) * 0x7feb352du;
  value = (value ^ (value >> 15)) * 0x846ca68bu;
  return value ^ (value >> 16);
}

std::uint32_t ToUint32(double value) {
  if (!std::isfinite(value)) {
    return 0;
  }
  const double truncated = std::trunc(value);
  const double wrapped = std::fmod(truncated, kUint32Range);
  return static_cast<std::uint32_t>(wrapped < 0.0 ? wrapped + kUint32Range
                                                   : wrapped);
}

}  // namespace

std::uint32_t HashSeed(double race_seed, double driver_index) {
  const std::uint32_t race = ToUint32(race_seed);
  const std::uint32_t driver = ToUint32(driver_index);
  return Mix32(race ^ Mix32(driver + 0x9e3779b9u));
}

SeededRng::SeededRng(std::uint32_t seed)
    : state_(seed == 0 ? 0x6d2b79f5u : seed) {}

SeededRng SeededRng::ForDriver(double race_seed, double driver_index) {
  return SeededRng(HashSeed(race_seed, driver_index));
}

SeededRng SeededRng::Clone() const {
  SeededRng copy(0);
  copy.state_ = state_;
  copy.spare_gaussian_ = spare_gaussian_;
  return copy;
}

std::uint32_t SeededRng::NextUint32() {
  state_ += 0x6d2b79f5u;
  std::uint32_t value = state_;
  value = (value ^ (value >> 15)) * (value | 1u);
  value ^= value + (value ^ (value >> 7)) * (value | 61u);
  return value ^ (value >> 14);
}

double SeededRng::Next() { return NextUint32() / kUint32Range; }

double SeededRng::Uniform(double minimum, double maximum) {
  return minimum + (maximum - minimum) * Next();
}

std::int64_t SeededRng::Integer(std::int64_t minimum_inclusive,
                                std::int64_t maximum_inclusive) {
  if (maximum_inclusive < minimum_inclusive) {
    throw std::range_error("invalid integer range");
  }
  const double span = static_cast<double>(maximum_inclusive - minimum_inclusive) + 1.0;
  return minimum_inclusive +
         static_cast<std::int64_t>(std::floor(Next() * span));
}

bool SeededRng::Bool(double probability) { return Next() < probability; }

double SeededRng::Gaussian() {
  if (spare_gaussian_.has_value()) {
    const double result = *spare_gaussian_;
    spare_gaussian_.reset();
    return result;
  }

  double u = 0.0;
  do {
    u = Next();
  } while (u <= kNumberEpsilon);
  const double v = Next();
  const double radius = std::sqrt(-2.0 * std::log(u));
  spare_gaussian_ = radius * std::sin(kTau * v);
  return radius * std::cos(kTau * v);
}

}  // namespace race_ai::core
