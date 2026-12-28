#include "race_ai/core/stability_governor.hpp"

#include <algorithm>
#include <cmath>

namespace race_ai::core {
namespace {

double Clamp(double value, double low, double high) {
  return std::max(low, std::min(value, high));
}

double Lerp(double a, double b, double t) {
  return a + (b - a) * t;
}

}  // namespace

void StabilityGovernor::Reset() noexcept {
  active_ = false;
  initialized_ = false;
  last_sec_ = 0.0;
  settle_elapsed_sec_ = 0.0;
}

StabilityGovernorOutput StabilityGovernor::Update(
    double now_sec, double instability, double lateral_error_m,
    double yaw_error_radps, double speed_mps, double skill) noexcept {
  if (!std::isfinite(now_sec) || !std::isfinite(instability) ||
      !std::isfinite(lateral_error_m) || !std::isfinite(yaw_error_radps) ||
      !std::isfinite(speed_mps)) {
    Reset();
    return StabilityGovernorOutput{};
  }
  const double dt = initialized_ && now_sec >= last_sec_ &&
                            now_sec - last_sec_ <= 1.0
                        ? now_sec - last_sec_
                        : 0.0;
  if (!initialized_ || now_sec < last_sec_) settle_elapsed_sec_ = 0.0;
  initialized_ = true;
  last_sec_ = now_sec;

  const double clamped_skill = Clamp(skill, 0.0, 1.0);
  const double enter_threshold = Lerp(0.60, 0.75, clamped_skill);
  const double calm_instability = 0.18;
  const double calm_lateral_m = 5.0;
  const double calm_yaw_error_radps = 0.45;
  const double settle_hold_sec = 0.45;
  if (!active_) {
    if (std::max(0.0, instability) >= enter_threshold) {
      active_ = true;
      settle_elapsed_sec_ = 0.0;
    }
  } else {
    const bool aligned =
        instability <= calm_instability &&
        std::abs(lateral_error_m) <= calm_lateral_m &&
        std::abs(yaw_error_radps) <= calm_yaw_error_radps;
    if (aligned) {
      settle_elapsed_sec_ += dt;
      if (settle_elapsed_sec_ >= settle_hold_sec) {
        active_ = false;
        settle_elapsed_sec_ = 0.0;
      }
    } else {
      settle_elapsed_sec_ = 0.0;
    }
  }
  return StabilityGovernorOutput{active_, active_ ? 0.0 : 1.0,
                                 settle_elapsed_sec_};
}

}  // namespace race_ai::core
