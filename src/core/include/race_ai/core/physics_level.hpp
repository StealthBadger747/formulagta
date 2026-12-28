#pragma once

#include <cstdint>

namespace race_ai::core {

// How thoroughly the game simulates a car. It lowers the level with distance from
// the player, and a car on a lower one corners harder and pulls less than it can
// near the player.
enum class PhysicsLevel : std::uint8_t {
  kUnknown = 0,
  kFull = 1,
  kReduced = 2,
  kMinimal = 3,
};

// The game's own flags that ask it not to lower a car's level: to the minimal one
// and to the reduced one. It obeys only where it can.
inline constexpr std::uint32_t kRefuseMinimalPhysics = 0x4u;
inline constexpr std::uint32_t kRefuseReducedPhysics = 0x400u;
inline constexpr std::uint32_t kKeepFullPhysics =
    kRefuseMinimalPhysics | kRefuseReducedPhysics;

// Deep under ground a car on full physics can run into the end of the loaded part
// of a tunnel when the player is far away; on the minimal level it drives on. All
// open roads lie above sea level (height 0).
inline constexpr double kDeepUnderGroundM = -5.0;

// Whether to ask for full physics at this height, or leave the level to the game.
[[nodiscard]] inline bool MayKeepFullPhysics(double height_m) {
  return !(height_m < kDeepUnderGroundM);
}

// What the game's record of a car says about it.
struct PhysicsReading {
  bool known = false;
  std::uint32_t policy = 0;  // the flags above among others
  std::uint32_t state = 0;

  [[nodiscard]] PhysicsLevel level() const {
    if (!known) return PhysicsLevel::kUnknown;
    if ((state & 0x2u) != 0) return PhysicsLevel::kReduced;
    return (state & 0x4u) != 0 ? PhysicsLevel::kMinimal : PhysicsLevel::kFull;
  }
};

// One number for recordings. Zero, as in older ones, is unknown.
[[nodiscard]] inline std::uint64_t PackPhysics(const PhysicsReading& reading) {
  if (!reading.known) return 0;
  return (1ull << 63) |
         (static_cast<std::uint64_t>(reading.state & 0x7fffffffu) << 32) |
         reading.policy;
}

[[nodiscard]] inline PhysicsReading UnpackPhysics(std::uint64_t packed) {
  PhysicsReading reading;
  reading.known = (packed >> 63) != 0;
  if (!reading.known) return reading;
  reading.state = static_cast<std::uint32_t>(packed >> 32) & 0x7fffffffu;
  reading.policy = static_cast<std::uint32_t>(packed);
  return reading;
}

}  // namespace race_ai::core
