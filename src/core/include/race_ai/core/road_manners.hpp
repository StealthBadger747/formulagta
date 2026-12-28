#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace race_ai::core {

struct RoadMannersOptions {
  // The braking counted on to get down to the speed of a car ahead.
  double brake_mps2 = 5.0;
  // How far beside the own way a car still counts as in it, centre to centre.
  double width_m = 3.0;
  // The distance kept to it, centre to centre.
  double room_m = 8.0;
  // How far ahead in time to look.
  double look_sec = 2.5;
  // How long a car ahead that slows is taken to go on slowing.
  double slowing_sec = 0.7;
  // Nobody is held below this speed, so that no car waits behind a wreck.
  double least_mps = 6.0;
};

// Ambrosia Raceway, where the event is a demolition derby: its drivers are meant
// to hit each other. The three courses the game has there, and 25 m around them.
[[nodiscard]] constexpr bool IsDerbyArena(double x, double y) noexcept {
  return x > -3089.0 && x < -2825.0 && y > 4627.0 && y < 4812.0;
}

// Eyes for the game's own drivers on courses ours do not race. They drive their
// usual speed into a corner whoever is in front of them: 71% of their hits from
// behind in 26 races fell in the third of the lap that leads into corners. This
// needs no map: it follows each car's present turn, and says how fast it may go
// to still fall in behind whoever is in the way.
class RoadManners {
 public:
  static constexpr std::size_t kCars = 320;

  // One reading of a car. Its speed and turn come from consecutive readings.
  void See(std::uint64_t id, double x, double y, double z,
           double now_sec) noexcept;
  // The same for a car whose velocity is known.
  void SeeMoving(std::uint64_t id, double x, double y, double z,
                 double velocity_x, double velocity_y,
                 double now_sec) noexcept;
  // The most this car may do, or a negative number when nobody is in its way.
  [[nodiscard]] double SpeedLimitMps(
      std::uint64_t id, double now_sec,
      const RoadMannersOptions& options = {}) const noexcept;
  void Clear() noexcept { cars_ = {}; }

 private:
  struct Car {
    std::uint64_t id = 0;
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double turn_radps = 0.0;
    double gain_mps2 = 0.0;
    bool moving_known = false;
  };

  [[nodiscard]] Car* Seat(std::uint64_t id, double now_sec) noexcept;
  static void Move(Car* car, double vx, double vy, double dt) noexcept;

  std::array<Car, kCars> cars_{};
};

}  // namespace race_ai::core
