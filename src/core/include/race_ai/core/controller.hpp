#pragma once

#include "race_ai/core/path.hpp"

#include <limits>
#include <optional>

namespace race_ai::core {

struct ControllerConfig {
  double lookahead_time_sec = 0.0;
  double lookahead_base_m = 0.0;
  double lookahead_min_m = 0.0;
  double lookahead_max_m = 0.0;
  double speed_preview_sec = 0.0;
  double throttle_base = 0.0;
  double throttle_kp = 0.0;
  double brake_kp = 0.0;
  double brake_deadband_mps = 0.0;
  double coast_throttle = 0.0;
  double k_yaw_damp = 0.0;
  double yaw_damping_max = 0.0;
  double countersteer_gain = 0.0;
  double countersteer_max = 0.0;
  double stability_throttle_cut_min = 0.0;
  double stability_throttle_cut_max = 0.0;
  double slip_limit_rad = 0.0;
  double yaw_error_limit = 0.0;
  double airborne_throttle_max = 0.0;
  bool dynamic_compensation_enabled = false;
  double lateral_accel_fraction = 0.0;
  double tire_capacity_fraction = 0.0;
  double steering_response_sec = 0.0;
  double max_yaw_accel_rad_per_sec2 = 0.0;
  double min_yaw_speed_mps = 0.0;
  double traction_grip_fraction = 0.0;
  double traction_throttle_min = 0.0;
  double traction_throttle_max = 0.0;
  double adaptive_yaw_rate_gain = 0.0;
  double adaptive_yaw_steer_max = 0.0;
};

struct ControlSkill {
  double throttle_exit = 1.0;
  double recovery_skill = 1.0;
};

struct VehicleDynamicsState {
  double x = 0.0;
  double y = 0.0;
  double psi = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double r = 0.0;
};

struct VehicleDynamicsParams {
  std::optional<double> wheelbase_m;
  std::optional<double> wheelbase;
  std::optional<double> cg_to_front_m;
  std::optional<double> cg_to_rear_m;
  std::optional<double> grip_mu;
  std::optional<double> grip;
  std::optional<double> mu;
  std::optional<double> gravity_mps2;
  std::optional<double> gravity;
  std::optional<double> mass_kg;
  std::optional<double> mass;
  std::optional<double> max_steer_rad;
  std::optional<double> yaw_inertia_kg_m2;
  std::optional<double> cornering_stiffness_n_per_rad;
  std::optional<double> minimum_slip_speed_mps;
};

struct VehicleControlInput {
  VehicleDynamicsState state;
  VehicleDynamicsParams params;
  std::optional<double> speed_mps;
};

struct SteeringResult {
  double steer = 0.0;
  double pure_pursuit_steer = 0.0;
  double desired_yaw_rate = 0.0;
  double yaw_error = 0.0;
  double slip_angle = 0.0;
  double instability = 0.0;
  bool stability_active = false;
  bool dynamic_compensation_active = false;
};

struct PedalControls {
  double throttle = 0.0;
  double brake = 0.0;
};

SteeringResult SteeringForTarget(const VehicleControlInput& vehicle,
                                 const Vec2& target_point,
                                 const ControllerConfig& config,
                                 const ControlSkill& skill = {});

PedalControls SpeedControls(const VehicleControlInput& vehicle,
                            const ControllerConfig& config, double target_speed,
                            double steer,
                            const ControlSkill& skill = {},
                            int wheels_on_ground = 4, double instability = 0.0);

struct ControllerTarget {
  PathProjection projection;
  double target_s = 0.0;
  PlannedPathPoint point;
};

struct GuidedTarget {
  PlannedPathPoint point;
  double speed = 0.0;
};

struct ControllerInputs {
  double steer = 0.0;
  double throttle = 0.0;
  double brake = 0.0;
  bool handbrake = false;
  bool boost = false;
  bool stability_active = false;
  bool dynamic_compensation_active = false;
  double target_s = 0.0;
  double path_s = 0.0;
  double target_speed = 0.0;
  double desired_yaw_rate = 0.0;
  double yaw_error = 0.0;
  double slip_angle = 0.0;
  double instability = 0.0;
  double pure_pursuit_steer = 0.0;
};

class Controller {
 public:
  explicit Controller(ControllerConfig config);

  [[nodiscard]] double LookaheadDistance(double speed_mps) const;
  [[nodiscard]] ControllerTarget TargetFor(
      const VehicleControlInput& vehicle, const PlannedPath& path,
      std::optional<double> s = std::nullopt) const;
  [[nodiscard]] ::race_ai::core::GuidedTarget GuidedTarget(
      const VehicleControlInput& vehicle, const PlannedPath& path,
      std::optional<double> s = std::nullopt,
      double speed_cap = std::numeric_limits<double>::infinity()) const;
  [[nodiscard]] ControllerInputs ComputeInputs(
      const VehicleControlInput& vehicle, const PlannedPath& path,
      std::optional<double> s = std::nullopt,
      double speed_cap = std::numeric_limits<double>::infinity(),
      const ControlSkill& skill = {}, int wheels_on_ground = 4) const;

 private:
  ControllerConfig config_;
};

}  // namespace race_ai::core
