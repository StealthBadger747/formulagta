#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace race_ai::core {

// Splits a field between the game's own drivers and ours, so that one race
// compares them. Cars of the same model go to both sides evenly, the sides are
// never more than one car apart in all, and in the next race the spare car of
// each model goes to the other side as far as that allows, whatever order the
// cars come in.
//
// The whole field is dealt at once. All its cars turn up within a moment, and
// dealing them one by one gave five of ours against ten of the game's: the
// first car of every pair went to us, every single one to the game to make up
// for it, and then every second one of a pair to the game too (v0.81, Basic).
class MixedGrid {
 public:
  struct Seat {
    std::uint64_t vehicle = 0;
    std::uint32_t model = 0;
    bool game = false;
    double seen_sec = 0.0;
  };

  // A course was chosen for a race about to start. The game can choose twice
  // for one start: a choice less than kSameStartSec after the last new race
  // leaves the sides as they are.
  static constexpr double kSameStartSec = 60.0;
  // The field is dealt again for every car that turns up this soon after its
  // first one. Later cars join the smaller side and nobody changes.
  static constexpr double kDealSec = 1.5;
  // Seats of cars not seen for this long are given up when a new car arrives:
  // the race was started again with new cars.
  static constexpr double kGoneSec = 5.0;

  void NewRace(double now_sec);
  // Whether the game keeps this car. The answer stays the same for the race.
  bool GameDrives(std::uint64_t vehicle, std::uint32_t model, double now_sec);
  // This car is in nobody's side after all: it is the player's.
  void Release(std::uint64_t vehicle, double now_sec);
  [[nodiscard]] const std::vector<Seat>& seats() const { return seats_; }

 private:
  // Which side had one car more of a model in the last race.
  struct Spare {
    std::uint32_t model = 0;
    int lead = 0;
  };

  void Deal();

  std::vector<Seat> seats_;
  std::vector<Spare> spares_;
  bool game_first_ = false;
  bool started_ = false;
  double started_sec_ = 0.0;
  double dealt_sec_ = 0.0;
};

}  // namespace race_ai::core
