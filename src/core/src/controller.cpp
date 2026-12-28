#include "race_ai/core/controller.hpp"

#include "race_ai/core/math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace race_ai::core {
namespace {

constexpr double kDefaultGravityMps2 = 9.81;
constexpr double kMinTargetDistanceM = 1.0;
constexpr double kDefaultMinForwardSpeedMps = 0.5;
constexpr double kTanhLimit = 0.999999;

double VehicleWheelbase(const VehicleDynamicsParams& params) {
  if (params.wheelbase_m.has_value()) return *params.wheelbase_m;
  if (params.wheelbase.has_value()) return *params.wheelbase;
  return params.cg_to_front_m.value_or(0.0) +
         params.cg_to_rear_m.value_or(0.0);
}

double VehicleGrip(const VehicleDynamicsParams& params) {
  if (params.grip_mu.has_value()) return *params.grip_mu;
  if (params.grip.has_value()) return *params.grip;
  if (params.mu.has_value()) return *params.mu;
  return 0.9;
}

double VehicleGravity(const VehicleDynamicsParams& params) {
  if (params.gravity_mps2.has_value()) return *params.gravity_mps2;
  if (params.gravity.has_value()) return *params.gravity;
  return kDefaultGravityMps2;
}

std::optional<double> VehicleMass(const VehicleDynamicsParams& params) {
  if (params.mass_kg.has_value()) return params.mass_kg;
  if (params.mass.has_value()) return params.mass;
  return std::nullopt;
}

double VehicleSpeed(const VehicleControlInput& vehicle) {
  return vehicle.speed_mps.value_or(
      std::hypot(vehicle.state.vx, vehicle.state.vy));
}

bool HasDynamicBicycleModel(const VehicleControlInput& vehicle) {
  const VehicleDynamicsParams& params = vehicle.params;
  const std::optional<double> mass = VehicleMass(params);
  const double lf = params.cg_to_front_m.value_or(0.0);
  const double lr = params.cg_to_rear_m.value_or(0.0);
  return mass.has_value() && std::isfinite(*mass) && *mass > 0.0 &&
         params.cg_to_front_m.has_value() && lf >= 0.0 &&
         params.cg_to_rear_m.has_value() && lr >= 0.0 && lf + lr > 0.0 &&
         params.yaw_inertia_kg_m2.has_value() &&
         *params.yaw_inertia_kg_m2 > 0.0 &&
         params.cornering_stiffness_n_per_rad.has_value() &&
         *params.cornering_stiffness_n_per_rad > 0.0 &&
         std::isfinite(VehicleGrip(params)) && VehicleGrip(params) > 0.0;
}

std::optional<double> DynamicCompensationSteer(
    const VehicleControlInput& vehicle, double speed, double desired_yaw_rate,
    double lateral_accel_limit, const ControllerConfig& config) {
  const VehicleDynamicsParams& params = vehicle.params;
  const std::optional<double> mass_value = VehicleMass(params);
  const double lf = *params.cg_to_front_m;
  const double lr = *params.cg_to_rear_m;
  const double wheelbase = lf + lr;
  const double grip = VehicleGrip(params);
  const double gravity = VehicleGravity(params);
  if (!params.max_steer_rad.has_value() ||
      !(std::isfinite(*params.max_steer_rad) && *params.max_steer_rad > 0.0) ||
      !mass_value.has_value()) {
    return std::nullopt;
  }
  const double mass = *mass_value;
  const double lateral_acceleration =
      Clamp(speed * desired_yaw_rate, -lateral_accel_limit, lateral_accel_limit);
  const double yaw_acceleration = Clamp(
      (desired_yaw_rate - vehicle.state.r) / config.steering_response_sec,
      -config.max_yaw_accel_rad_per_sec2,
      config.max_yaw_accel_rad_per_sec2);
  const double total_lateral_force = mass * lateral_acceleration;
  const double front_capacity = config.tire_capacity_fraction * grip * mass *
                                gravity * (lr / wheelbase);
  const double front_force = Clamp(
      (lr * total_lateral_force + *params.yaw_inertia_kg_m2 * yaw_acceleration) /
          wheelbase,
      -front_capacity, front_capacity);
  if (!(front_capacity > 0.0) || !std::isfinite(front_force)) {
    return std::nullopt;
  }
  const double normalised_force =
      Clamp(front_force / front_capacity, -kTanhLimit, kTanhLimit);
  const double front_slip_angle =
      (std::atanh(normalised_force) * front_capacity) /
      *params.cornering_stiffness_n_per_rad;
  const double min_forward_speed =
      params.minimum_slip_speed_mps.value_or(kDefaultMinForwardSpeedMps);
  const double front_velocity_angle =
      std::atan2(vehicle.state.vy + lf * vehicle.state.r,
                 std::max(std::abs(vehicle.state.vx), min_forward_speed));
  const double steer_angle = front_slip_angle + front_velocity_angle;
  if (!std::isfinite(steer_angle)) {
    return std::nullopt;
  }
  return std::make_optional(Clamp(steer_angle / *params.max_steer_rad, -1.0, 1.0));
}

}  // namespace

SteeringResult SteeringForTarget(const VehicleControlInput& vehicle,
                                 const Vec2& target_point,
                                 const ControllerConfig& config,
                                 const ControlSkill& skill) {
  const VehicleDynamicsState& state = vehicle.state;
  const VehicleDynamicsParams& params = vehicle.params;
  const double speed = VehicleSpeed(vehicle);
  const double wheelbase = VehicleWheelbase(params);
  const double max_steer_rad = params.max_steer_rad.value_or(0.0);
  const double dx = target_point.x - state.x;
  const double dy = target_point.y - state.y;
  const double distance = std::max(kMinTargetDistanceM, std::hypot(dx, dy));
  const double target_heading = std::atan2(dy, dx);
  const double heading_error = AngleDifference(target_heading, state.psi);
  const double pure_pursuit_angle =
      std::atan((2.0 * wheelbase * std::sin(heading_error)) / distance);
  const double pure_pursuit_steer =
      Clamp(pure_pursuit_angle / max_steer_rad, -1.0, 1.0);
  const double min_forward_speed =
      params.minimum_slip_speed_mps.value_or(kDefaultMinForwardSpeedMps);
  const double course_heading =
      state.psi + std::atan2(state.vy,
                             std::max(std::abs(state.vx), min_forward_speed));
  const double course_error = AngleDifference(target_heading, course_heading);
  const double pure_pursuit_curvature = (2.0 * std::sin(course_error)) / distance;
  const double grip = VehicleGrip(params);
  const double gravity = VehicleGravity(params);
  const double lateral_accel_limit =
      grip * gravity * config.lateral_accel_fraction;
  const double yaw_rate_limit =
      lateral_accel_limit / std::max(speed, config.min_yaw_speed_mps);
  const double desired_yaw_rate =
      Clamp(speed * pure_pursuit_curvature, -yaw_rate_limit, yaw_rate_limit);

  double steer = pure_pursuit_steer;
  bool dynamic_active = false;
  if (config.dynamic_compensation_enabled &&
      HasDynamicBicycleModel(vehicle)) {
    const std::optional<double> dynamic =
        DynamicCompensationSteer(vehicle, speed, desired_yaw_rate,
                                 lateral_accel_limit, config);
    if (dynamic.has_value()) {
      steer = *dynamic;
      dynamic_active = true;
    }
  }
  if (!dynamic_active) {
    const double adaptive_angle =
        Clamp(config.adaptive_yaw_rate_gain * (desired_yaw_rate - state.r),
              -config.adaptive_yaw_steer_max, config.adaptive_yaw_steer_max);
    steer += adaptive_angle / max_steer_rad;
  }
  const double yaw_error = state.r - desired_yaw_rate;
  steer += Clamp(-config.k_yaw_damp * yaw_error, -config.yaw_damping_max,
                 config.yaw_damping_max);
  const double yaw_excess =
      std::abs(yaw_error) <= config.yaw_error_limit
          ? 0.0
          : (std::abs(yaw_error) - config.yaw_error_limit) /
                config.yaw_error_limit;
  const double slip_angle =
      std::atan2(state.vy,
                 std::max(std::abs(state.vx), min_forward_speed));
  const double slip_excess =
      std::abs(slip_angle) <= config.slip_limit_rad
          ? 0.0
          : (std::abs(slip_angle) - config.slip_limit_rad) /
                config.slip_limit_rad;
  const double instability = Clamp(std::max(yaw_excess, slip_excess), 0.0, 1.0);
  if (instability > 0.0) {
    steer += Clamp(config.countersteer_gain *
                       (desired_yaw_rate - state.r) * skill.recovery_skill,
                   -config.countersteer_max, config.countersteer_max);
  }
  return SteeringResult{Clamp(steer, -1.0, 1.0),
                        pure_pursuit_steer,
                        desired_yaw_rate,
                        yaw_error,
                        slip_angle,
                        instability,
                        instability > 0.0,
                        dynamic_active};
}

PedalControls SpeedControls(const VehicleControlInput& vehicle,
                            const ControllerConfig& config, double target_speed,
                            double steer, const ControlSkill& skill,
                            int wheels_on_ground, double instability) {
  const VehicleDynamicsState& state = vehicle.state;
  const VehicleDynamicsParams& params = vehicle.params;
  const double speed = VehicleSpeed(vehicle);
  const double grip = VehicleGrip(params);
  const double gravity = VehicleGravity(params);
  const double lateral_use = Clamp(
      (speed * std::abs(state.r)) /
          std::max(grip * gravity * config.traction_grip_fraction, 1e-6),
      0.0, 1.0);
  const double traction_ceiling =
      Lerp(config.traction_throttle_min, config.traction_throttle_max,
           std::sqrt(std::max(0.0, 1.0 - lateral_use * lateral_use)));
  const double skill_ceiling =
      1.0 - (1.0 - skill.throttle_exit) * std::abs(steer);
  const double throttle_ceiling = std::min(traction_ceiling, skill_ceiling);
  const double error = target_speed - speed;
  double throttle = 0.0;
  double brake = 0.0;
  if (error > 0.0) {
    throttle = Clamp(config.throttle_base + config.throttle_kp * error, 0.0,
                     throttle_ceiling);
  } else if (error < -config.brake_deadband_mps) {
    brake = Clamp(config.brake_kp * -error, 0.0, 1.0);
  } else {
    throttle = std::min(config.coast_throttle, throttle_ceiling);
  }
  if (wheels_on_ground == 0) {
    throttle = std::min(throttle, config.airborne_throttle_max);
    brake = 0.0;
  } else if (instability > 0.0) {
    const double cut = Lerp(config.stability_throttle_cut_min,
                            config.stability_throttle_cut_max, instability);
    throttle *= 1.0 - cut;
  }
  return PedalControls{Clamp(throttle, 0.0, 1.0), Clamp(brake, 0.0, 1.0)};
}

Controller::Controller(ControllerConfig config) : config_(config) {}

double Controller::LookaheadDistance(double speed_mps) const {
  return Clamp(config_.lookahead_time_sec * speed_mps +
                   config_.lookahead_base_m,
               config_.lookahead_min_m, config_.lookahead_max_m);
}

ControllerTarget Controller::TargetFor(const VehicleControlInput& vehicle,
                                       const PlannedPath& path,
                                       std::optional<double> s) const {
  const double speed = VehicleSpeed(vehicle);
  const Vec2 position{vehicle.state.x, vehicle.state.y};
  const PathProjection projection = path.Project(position, s);
  const double target_s = projection.s + LookaheadDistance(speed);
  return ControllerTarget{projection, target_s, path.PointAt(target_s)};
}

GuidedTarget Controller::GuidedTarget(const VehicleControlInput& vehicle,
                                      const PlannedPath& path,
                                      std::optional<double> s,
                                      double speed_cap) const {
  const double speed = VehicleSpeed(vehicle);
  const ControllerTarget target = TargetFor(vehicle, path, s);
  const double preview_s =
      target.projection.s + speed * config_.speed_preview_sec;
  return race_ai::core::GuidedTarget{
      target.point, std::min(speed_cap, path.VCapAt(preview_s))};
}

ControllerInputs Controller::ComputeInputs(
    const VehicleControlInput& vehicle, const PlannedPath& path,
    std::optional<double> s, double speed_cap, const ControlSkill& skill,
    int wheels_on_ground) const {
  const double speed = VehicleSpeed(vehicle);
  const ControllerTarget target = TargetFor(vehicle, path, s);
  const double preview_s =
      target.projection.s + speed * config_.speed_preview_sec;
  const double target_speed = std::min(speed_cap, path.VCapAt(preview_s));
  const SteeringResult steering = SteeringForTarget(
      vehicle, Vec2{target.point.x, target.point.y}, config_, skill);
  const PedalControls pedals = SpeedControls(
      vehicle, config_, target_speed, steering.steer, skill, wheels_on_ground,
      steering.instability);
  return ControllerInputs{wheels_on_ground == 0 ? 0.0 : steering.steer,
                          pedals.throttle,
                          pedals.brake,
                          false,
                          false,
                          steering.stability_active,
                          steering.dynamic_compensation_active,
                          target.target_s,
                          target.projection.s,
                          target_speed,
                          steering.desired_yaw_rate,
                          steering.yaw_error,
                          steering.slip_angle,
                          steering.instability,
                          steering.pure_pursuit_steer};
}

}  // namespace race_ai::core
