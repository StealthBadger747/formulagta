#pragma once

#include "race_ai/core/controller.hpp"
#include "race_ai/core/driver_policy.hpp"
#include "race_ai/core/json.hpp"
#include "race_ai/core/racing_line.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace race_ai::core {

struct ConfigWarning {
  std::string path;
  std::string message;
};

struct ConfigValidationResult {
  bool ok = false;
  JsonValue config;
  std::vector<ConfigWarning> warnings;
};

struct LineConfig {
  double sample_spacing_m = 0.0;
  double edge_margin_m = 0.0;
  double default_half_width_m = 0.0;
  std::vector<int> levels;
  int iterations_per_level = 0;

  [[nodiscard]] RacingLineOptions RacingLine(double vehicle_half_width_m) const;
};

// Validate a parsed candidate against the last known-good object. Invalid
// fields retain the last good value; numeric values are clamped and reported.
ConfigValidationResult ValidateConfig(const JsonValue& candidate,
                                      const JsonValue& last_good);

// Parse and validate config text. Parse or root-shape failures keep last_good.
ConfigValidationResult ParseAndValidateConfig(std::string_view text,
                                              const JsonValue& last_good);

ControllerConfig ControllerConfigFromJson(const JsonValue& validated_config);
LineConfig LineConfigFromJson(const JsonValue& validated_config);
DriverPolicyConfig DriverPolicyConfigFromJson(const JsonValue& config);

// What the running mod takes from race_ai.json. Whatever is missing or of the
// wrong kind keeps its default, and numbers are held to their range, so that no
// edit of the file can stop the game.
struct DriverSettings {
  DriverPolicyConfig policy;
  std::uint32_t seed = 0;
  bool native_catchup_disabled = true;
};
// Nothing when there is no driverSkill section.
std::optional<DriverSettings> DriverSettingsFromJson(const JsonValue& config);

}  // namespace race_ai::core
