#include "race_ai/core/road_manners.hpp"

#include <algorithm>
#include <cmath>

namespace race_ai::core {

namespace {

// Readings closer together than this say too little about speed, and ones
// further apart nothing about the way between them.
constexpr double kShortestSec = 0.03;
constexpr double kLongestSec = 0.6;
// A car not seen for this long is no longer there.
constexpr double kForgetSec = 1.0;
constexpr double kFastestMps = 120.0;
constexpr double kSmoothSec = 0.15;
// Below this speed the direction of travel is not known well enough to follow.
constexpr double kSlowMps = 3.0;
// A turn eases off: less of it than now lies ahead.
constexpr double kTurnKept = 0.7;
constexpr double kStoreyM = 4.0;

}  // namespace

RoadManners::Car* RoadManners::Seat(std::uint64_t id,
                                    double now_sec) noexcept {
  Car* oldest = &cars_[0];
  for (Car& car : cars_) {
    if (car.id == id) return &car;
    if (car.id == 0 || car.t < oldest->t) oldest = &car;
    if (car.id == 0) break;
  }
  if (oldest->id != 0 && now_sec - oldest->t < kForgetSec) return nullptr;
  *oldest = Car{};
  oldest->id = id;
  return oldest;
}

void RoadManners::Move(Car* car, double vx, double vy, double dt) noexcept {
  if (!car->moving_known) {
    car->vx = vx;
    car->vy = vy;
    car->turn_radps = 0.0;
    car->gain_mps2 = 0.0;
    car->moving_known = true;
    return;
  }
  const double alpha = 1.0 - std::exp(-dt / kSmoothSec);
  const double before = std::hypot(car->vx, car->vy);
  const double old_vx = car->vx;
  const double old_vy = car->vy;
  car->vx += alpha * (vx - car->vx);
  car->vy += alpha * (vy - car->vy);
  const double after = std::hypot(car->vx, car->vy);
  double turn = 0.0;
  if (before > kSlowMps && after > kSlowMps) {
    turn = std::atan2(old_vx * car->vy - old_vy * car->vx,
                      old_vx * car->vx + old_vy * car->vy) /
           dt;
  }
  car->turn_radps += alpha * (std::clamp(turn, -1.5, 1.5) - car->turn_radps);
  car->gain_mps2 +=
      alpha * (std::clamp((after - before) / dt, -14.0, 8.0) - car->gain_mps2);
}

void RoadManners::See(std::uint64_t id, double x, double y, double z,
                      double now_sec) noexcept {
  if (id == 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return;
  }
  Car* car = Seat(id, now_sec);
  if (car == nullptr) return;
  const double dt = now_sec - car->t;
  if (car->t > 0.0 && dt >= 0.0 && dt < kShortestSec) return;
  const double vx = (x - car->x) / dt;
  const double vy = (y - car->y) / dt;
  if (car->t > 0.0 && dt > 0.0 && dt <= kLongestSec &&
      std::hypot(vx, vy) < kFastestMps) {
    Move(car, vx, vy, dt);
  } else {
    car->moving_known = false;
    car->vx = car->vy = car->turn_radps = car->gain_mps2 = 0.0;
  }
  car->x = x;
  car->y = y;
  car->z = z;
  car->t = now_sec;
}

void RoadManners::SeeMoving(std::uint64_t id, double x, double y, double z,
                            double velocity_x, double velocity_y,
                            double now_sec) noexcept {
  if (id == 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      !(std::hypot(velocity_x, velocity_y) < kFastestMps)) {
    return;
  }
  Car* car = Seat(id, now_sec);
  if (car == nullptr) return;
  const double dt = now_sec - car->t;
  if (car->t > 0.0 && dt >= 0.0 && dt < kShortestSec) return;
  if (!(car->t > 0.0) || !(dt > 0.0) || dt > kLongestSec) {
    car->moving_known = false;
  }
  Move(car, velocity_x, velocity_y, std::max(dt, kShortestSec));
  car->x = x;
  car->y = y;
  car->z = z;
  car->t = now_sec;
}

double RoadManners::SpeedLimitMps(
    std::uint64_t id, double now_sec,
    const RoadMannersOptions& options) const noexcept {
  const Car* own = nullptr;
  for (const Car& car : cars_) {
    if (car.id == id) {
      own = &car;
      break;
    }
  }
  if (own == nullptr || !own->moving_known || now_sec - own->t > kLongestSec) {
    return -1.0;
  }
  const double speed = std::hypot(own->vx, own->vy);
  if (speed < kSlowMps) return -1.0;
  const double hx = own->vx / speed;
  const double hy = own->vy / speed;
  double bend = kTurnKept * own->turn_radps / speed;
  if (std::abs(bend) < 1e-4) bend = bend < 0.0 ? -1e-4 : 1e-4;
  const double radius = 1.0 / bend;
  double limit = -1.0;
  for (const Car& other : cars_) {
    if (other.id == 0 || other.id == id || !other.moving_known ||
        now_sec - other.t > kLongestSec ||
        std::abs(other.z - own->z) > kStoreyM) {
      continue;
    }
    // Both where they are now, seen from the own car.
    const double dx = other.x + other.vx * (now_sec - other.t) - own->x -
                      own->vx * (now_sec - own->t);
    const double dy = other.y + other.vy * (now_sec - other.t) - own->y -
                      own->vy * (now_sec - own->t);
    const double ahead = dx * hx + dy * hy;
    if (ahead < 1.0) continue;
    const double left = -dx * hy + dy * hx;
    // Along the own turn, and beside it.
    const double angle = std::atan2(bend * ahead, 1.0 - bend * left);
    const double along = angle * radius;
    if (along < 2.0) continue;
    const double beside =
        radius - std::copysign(std::hypot(ahead, radius - left), radius);
    const double tx = hx * std::cos(angle) - hy * std::sin(angle);
    const double ty = hy * std::cos(angle) + hx * std::sin(angle);
    const double crossing = -other.vx * ty + other.vy * tx;
    const double theirs = std::max(
        0.0, other.vx * tx + other.vy * ty +
                 options.slowing_sec * std::min(0.0, other.gain_mps2));
    const double closing = std::max(0.1, speed - theirs);
    if (along > options.room_m + 2.0 + closing * options.look_sec) continue;
    const double until = std::clamp((along - options.room_m) / closing, 0.0, 1.0);
    if (std::min(std::abs(beside), std::abs(beside + crossing * until)) >
        options.width_m) {
      continue;
    }
    const double allowed =
        std::max(options.least_mps,
                 theirs + std::sqrt(2.0 * options.brake_mps2 *
                                    std::max(0.0, along - options.room_m)));
    if (limit < 0.0 || allowed < limit) limit = allowed;
  }
  return limit;
}

}  // namespace race_ai::core
