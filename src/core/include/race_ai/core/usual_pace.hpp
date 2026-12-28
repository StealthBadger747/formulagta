#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace race_ai::core {

// How fast each car model usually goes at each place when the game drives it.
// The game asks its drivers for one high speed all round and works out the
// corners by itself, so asking for a share of that changes nothing where the
// track is tight. Difficulty reaches these drivers as a share of the speed they
// usually do at the place where they are. Learned while they race, kept in a file.
class UsualPace {
 public:
  static constexpr std::size_t kPlaces = std::size_t{1} << 17;
  static constexpr std::size_t kCars = 64;
  static constexpr double kPlaceM = 16.0;
  // A car that starts or was stopped is not at its usual speed for a while.
  static constexpr double kSettleSec = 12.0;
  static constexpr double kMovingMps = 5.0;
  // The usual speed is the one that this share of the passes stays below: half
  // the passes are slowed by others, and a cap at their mean costs too much.
  static constexpr double kShareBelow = 0.67;
  static constexpr int kEnough = 2;
  // The model a place goes by for all cars together. Until enough cars of a
  // model have come by, it is held to what the others usually do there.
  static constexpr std::uint32_t kAnyModel = 0;
  // A place nobody knows yet does not let a held car go for this long.
  static constexpr double kBridgeSec = 1.5;
  // Nobody is held below this speed.
  static constexpr double kLeastMps = 6.0;

  struct Place {
    std::uint32_t model = 0;
    std::int16_t x = 0;
    std::int16_t y = 0;
    std::uint16_t in_cmps = 0;   // The usual speed on the way in,
    std::uint16_t out_cmps = 0;  // and on the way out; 0 is not known.
    std::uint8_t way = 0;
    std::uint8_t passes = 0;  // 0: empty.
    std::uint16_t spare = 0;
  };
  static_assert(sizeof(Place) == 16);

  // One reading of a car the game drives. `share` is the part of the usual speed
  // it may do, 1 at full difficulty. Returns the most it may do, or a negative
  // number when it may do what it likes.
  double See(std::uint64_t id, std::uint32_t model, double x, double y,
             double now_sec, double share) noexcept;

  // For the file: places in the order of the table, empty ones left out.
  // Looks through at most 4096 of the table from *next on, and moves it.
  std::size_t Copy(std::size_t* next, Place* out,
                   std::size_t capacity) const noexcept;
  void Put(const Place& place) noexcept;

  [[nodiscard]] std::size_t places() const noexcept { return used_; }
  // Goes up with everything learned.
  [[nodiscard]] std::uint64_t changes() const noexcept { return changes_; }

 private:
  struct Car {
    std::uint64_t id = 0;
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double settled_sec = 0.0;
    double free_sec = 0.0;  // Since when nothing has held it.
    double limit = -1.0;
    double known_sec = -10.0;  // When a known place last gave it that limit.
    double in_place_m = 0.0;  // How far it has come in the place it is in.
    // For its own model and for all cars: that place, plus one, and whether it
    // told the place its speed.
    std::array<std::uint32_t, 2> place{};
    std::array<bool, 2> taught{};
  };

  [[nodiscard]] Place* Find(const Place& key, bool make) noexcept;
  static void Learn(std::uint16_t* usual_cmps, double speed_mps,
                    int passes) noexcept;

  std::array<Car, kCars> cars_{};
  std::array<Place, kPlaces> table_{};
  std::size_t used_ = 0;
  std::uint64_t changes_ = 0;
};

}  // namespace race_ai::core
