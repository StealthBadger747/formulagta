#pragma once

#include <cstddef>
#include <cstdint>

namespace race_ai::core {

// The part of a car's automatic gearbox that decides when it changes gear. The
// box changes up once the engine passes `up_rpm`, but not while one of its
// waiting times runs, and not while the driven wheels slip more than a little.
// Out of slow corners it left our cars on the limiter for seconds.
struct GearboxReading {
  bool known = false;
  int gear = 0;
  int target = 0;
  int first = 0;
  int count = 0;
  int lowest = 0;
  int highest = 0;
  double final_ratio = 0.0;
  double up_rpm = 0.0;
  double down_rpm = 0.0;
  double clutch = 0.0;
  // The pedal the box last took note of. Any pedal below it counts as a lift.
  double pedal = 0.0;
  // Seconds left of the waits after changing down, lifting and changing up.
  double wait_after_down = 0.0;
  double wait_after_lift = 0.0;
  double wait_after_up = 0.0;
  std::uint64_t owner = 0;
  std::uint64_t ratios = 0;
};

constexpr std::size_t kGearboxBytes = 0x100;
// Where in those bytes the gear the box is to change to is kept.
constexpr std::size_t kGearboxGearOffset = 0xc4;
constexpr std::size_t kGearboxTargetOffset = 0xcc;
constexpr std::size_t kGearboxPedalOffset = 0xc0;
// The highest and the lowest gear the box may choose.
constexpr std::size_t kGearboxHighestOffset = 0xd8;
constexpr std::size_t kGearboxLowestOffset = 0xdc;

// `known` only when the numbers can be those of a gearbox.
[[nodiscard]] GearboxReading ReadGearbox(
    const std::uint8_t (&bytes)[kGearboxBytes]);

// Engine speed that goes with this road speed in a gear, without wheelspin.
[[nodiscard]] double EngineRpm(double speed_mps, double wheel_radius_m,
                               double ratio);

struct GearCallInput {
  double dt_sec = 0.0;
  GearboxReading box;
  // From the road speed, in this gear and in the next.
  double rpm = 0.0;
  double next_rpm = 0.0;
  double throttle = 0.0;
  double brake = 0.0;
  // He also holds gears (HoldGear).
  bool holds = false;
};

// Whether the driver holds the accelerator down. The box takes the smallest dip
// in the pedal, 1.0000 to 0.9999, for a lift, and then does not change up for
// up to 1.7 seconds. A trigger held down by a player never dips, and neither do
// the game's own drivers; ours trembled, and were in that wait for nine tenths
// of their full throttle. So while he holds it down, the box is made to forget
// the last pedal.
[[nodiscard]] bool HoldsPedal(double throttle, double brake);

struct GearLimits {
  int lowest = 0;
  int highest = 0;
  [[nodiscard]] bool operator==(const GearLimits& other) const {
    return lowest == other.lowest && highest == other.highest;
  }
};

// A driver who holds a gear, as a player does with the paddles. Out of a slow
// corner the driven wheels spin, so the engine reaches the revs for changing up
// while the car is still too slow for the next gear. There the box finds the
// engine a little below the revs for changing down, goes back, and so on: about
// once a second, with the clutch open most of the time and hardly any drive, for
// up to ten seconds. In the recordings the higher gear pulls as hard at those
// speeds. So with the accelerator down he stays in a gear that is only a little
// too tall, and does not take one that is much too tall.
class GearHold {
 public:
  // Shares of the revs at which the box changes down.
  static constexpr double kStayShare = 0.80;
  static constexpr double kFreeShare = 1.10;

  // The gears the box may choose from now, given those the game allows it.
  [[nodiscard]] static GearLimits Limits(const GearCallInput& input,
                                         const GearLimits& own);
};

// A driver who changes up himself when the box should have and did not.
class GearCaller {
 public:
  static constexpr double kFootDown = 0.85;
  static constexpr double kWaitSec = 0.12;
  static constexpr double kNextCallSec = 0.5;

  // Whether to change up one gear now.
  [[nodiscard]] bool Observe(const GearCallInput& input);

 private:
  double due_sec_ = 0.0;
  double since_call_sec_ = kNextCallSec;
};

// A box that does not change gear when it should, whoever asks. Seen on the Full
// Loop: cars that stood in a pile-up far from the player, where the game keeps
// them on its simplest physics, drove on for three minutes at the rev limit of
// one low gear, with every call for the next one ignored. After two calls in vain
// the driver puts the gear in himself.
class StubbornBox {
 public:
  static constexpr int kInVain = 2;
  static constexpr double kTooTallSec = 1.5;
  // Of the revs for changing down; the second once he does the changing.
  static constexpr double kTooTallShare = 0.55;
  static constexpr double kTooTallShareOwn = 0.80;
  // Foot down, high revs, and the car gains nothing for this long.
  static constexpr double kStuckSec = 3.0;
  static constexpr double kStuckShare = 0.80;  // Of the revs for changing up.
  static constexpr double kNextSec = 0.4;
  // How long a box stays under suspicion after it had to be helped.
  static constexpr double kRemembersSec = 20.0;

  // `called`: the next gear was just asked for. Returns +1 or -1 when the gear is
  // to be put in now, else 0.
  [[nodiscard]] int Observe(const GearCallInput& input, bool called);

 private:
  int gear_ = -1;
  int calls_ = 0;
  double too_tall_sec_ = 0.0;
  double level_rpm_ = 0.0;
  double level_sec_ = 0.0;
  double since_put_sec_ = kNextSec;
  double suspect_sec_ = 0.0;
};

}  // namespace race_ai::core
