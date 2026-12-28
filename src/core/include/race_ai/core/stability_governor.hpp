#pragma once

namespace race_ai::core {

struct StabilityGovernorOutput {
  bool recovery_active = false;
  double throttle_scale = 1.0;
  double settle_elapsed_sec = 0.0;
};

// Latches a high-instability event until the car has been aligned and calm for
// a continuous hold interval. Throttle is zero throughout recovery.
class StabilityGovernor {
 public:
  void Reset() noexcept;

  [[nodiscard]] StabilityGovernorOutput Update(
      double now_sec, double instability, double lateral_error_m,
      double yaw_error_radps, double speed_mps, double skill) noexcept;

 private:
  bool active_ = false;
  bool initialized_ = false;
  double last_sec_ = 0.0;
  double settle_elapsed_sec_ = 0.0;
};

}  // namespace race_ai::core
