#include "race_ai/core/gearbox.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace race_ai::core {
namespace {

template <typename T>
T At(const std::uint8_t (&bytes)[kGearboxBytes], std::size_t offset) {
  T value{};
  std::memcpy(&value, bytes + offset, sizeof(value));
  return value;
}

}  // namespace

GearboxReading ReadGearbox(const std::uint8_t (&bytes)[kGearboxBytes]) {
  GearboxReading box;
  box.owner = At<std::uint64_t>(bytes, 0x00);
  box.ratios = At<std::uint64_t>(bytes, 0x28);
  box.clutch = At<float>(bytes, 0x58);
  box.final_ratio = At<float>(bytes, 0x78);
  box.wait_after_down = At<float>(bytes, 0xa0);
  box.wait_after_lift = At<float>(bytes, 0xa4);
  box.wait_after_up = At<float>(bytes, 0xac);
  box.pedal = At<float>(bytes, kGearboxPedalOffset);
  box.up_rpm = At<float>(bytes, 0xb8);
  box.down_rpm = At<float>(bytes, 0xbc);
  box.gear = At<std::int32_t>(bytes, 0xc4);
  box.target = At<std::int32_t>(bytes, kGearboxTargetOffset);
  box.count = At<std::int32_t>(bytes, 0xd4);
  box.highest = At<std::int32_t>(bytes, kGearboxHighestOffset);
  box.lowest = At<std::int32_t>(bytes, kGearboxLowestOffset);
  box.first = At<std::int32_t>(bytes, 0xe8);
  const auto in_box = [&box](int gear) {
    return gear >= 0 && gear < box.count;
  };
  box.known = box.owner != 0 && box.ratios != 0 && box.count >= 2 &&
              box.count <= 16 && in_box(box.gear) && in_box(box.target) &&
              in_box(box.first) && in_box(box.lowest) && in_box(box.highest) &&
              box.lowest <= box.highest && std::isfinite(box.final_ratio) &&
              std::isfinite(box.up_rpm) && std::isfinite(box.down_rpm) &&
              std::isfinite(box.clutch) && box.up_rpm < 40000.0;
  return box;
}

double EngineRpm(double speed_mps, double wheel_radius_m, double ratio) {
  if (!(wheel_radius_m > 0.05) || !std::isfinite(speed_mps) ||
      !std::isfinite(ratio)) {
    return 0.0;
  }
  constexpr double kRpmPerRadps = 9.549296585513721;
  return std::abs(speed_mps) / wheel_radius_m * std::abs(ratio) * kRpmPerRadps;
}

bool HoldsPedal(double throttle, double brake) {
  return throttle >= GearCaller::kFootDown && brake < 0.02;
}

GearLimits GearHold::Limits(const GearCallInput& input, const GearLimits& own) {
  const GearboxReading& box = input.box;
  GearLimits limits = own;
  if (!box.known || box.gear != box.target || box.gear < box.first ||
      !(box.down_rpm > 500.0) || !HoldsPedal(input.throttle, input.brake)) {
    return limits;
  }
  if (box.gear > box.first && box.gear <= own.highest &&
      input.rpm >= box.down_rpm * kStayShare &&
      input.rpm < box.down_rpm * kFreeShare) {
    limits.lowest = std::max(own.lowest, box.gear);
  }
  if (box.gear < own.highest && box.gear >= own.lowest &&
      input.rpm < box.up_rpm && input.next_rpm < box.down_rpm * kStayShare) {
    limits.highest = box.gear;
  }
  return limits;
}

bool GearCaller::Observe(const GearCallInput& input) {
  const double dt = std::clamp(input.dt_sec, 0.0, 0.25);
  since_call_sec_ = std::min(kNextCallSec, since_call_sec_ + dt);
  const GearboxReading& box = input.box;
  // The next gear must leave the engine enough to stay in it.
  const bool due = box.known && box.gear == box.target &&
                   box.gear >= box.first && box.gear < box.highest &&
                   box.gear + 1 < box.count && box.up_rpm > 500.0 &&
                   HoldsPedal(input.throttle, input.brake) &&
                   input.rpm >= box.up_rpm &&
                   input.next_rpm >
                       box.down_rpm *
                           (input.holds ? GearHold::kStayShare + 0.05 : 1.05);
  due_sec_ = due ? due_sec_ + dt : 0.0;
  if (due_sec_ < kWaitSec || since_call_sec_ < kNextCallSec) return false;
  due_sec_ = 0.0;
  since_call_sec_ = 0.0;
  return true;
}

int StubbornBox::Observe(const GearCallInput& input, bool called) {
  const double dt = std::clamp(input.dt_sec, 0.0, 0.25);
  const GearboxReading& box = input.box;
  since_put_sec_ = std::min(kNextSec, since_put_sec_ + dt);
  suspect_sec_ = std::max(0.0, suspect_sec_ - dt);
  if (!box.known) return 0;
  if (box.gear != gear_) {
    gear_ = box.gear;
    calls_ = 0;
    too_tall_sec_ = 0.0;
    level_sec_ = 0.0;
  }
  if (called) ++calls_;
  const bool suspect = suspect_sec_ > 0.0;
  const bool foot_down = HoldsPedal(input.throttle, input.brake);
  const bool too_tall = foot_down && box.gear > box.first &&
                        box.gear > box.lowest && box.down_rpm > 500.0 &&
                        input.rpm < box.down_rpm * (suspect ? kTooTallShareOwn
                                                            : kTooTallShare);
  too_tall_sec_ = too_tall ? too_tall_sec_ + dt : 0.0;
  const bool level = foot_down && box.gear == box.target &&
                     input.rpm >= box.up_rpm * kStuckShare &&
                     input.next_rpm > box.down_rpm * GearHold::kStayShare &&
                     std::abs(input.rpm - level_rpm_) < 0.03 * level_rpm_;
  if (level) {
    level_sec_ += dt;
  } else {
    level_sec_ = 0.0;
    level_rpm_ = input.rpm;
  }
  if (since_put_sec_ < kNextSec) return 0;
  int step = 0;
  if (((called && calls_ >= (suspect ? 1 : kInVain)) ||
       level_sec_ >= (suspect ? 0.5 * kStuckSec : kStuckSec)) &&
      box.gear >= box.first && box.gear < box.highest &&
      box.gear + 1 < box.count) {
    step = 1;
  } else if (too_tall_sec_ >= (suspect ? 0.3 : kTooTallSec)) {
    step = -1;
  }
  if (step == 0) return 0;
  calls_ = 0;
  too_tall_sec_ = 0.0;
  level_sec_ = 0.0;
  since_put_sec_ = 0.0;
  suspect_sec_ = kRemembersSec;
  return step;
}

}  // namespace race_ai::core
