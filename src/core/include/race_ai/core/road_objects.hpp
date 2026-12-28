#pragma once

#include "race_ai/core/path.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace race_ai::core {

struct TrafficObservation;

// Something on or beside the road that is not racing: an ordinary vehicle,
// driving, parked or left standing. In road coordinates.
struct RoadObject {
  double s = 0.0;
  // From the road's centreline to its centre, positive to the left.
  double offset_m = 0.0;
  // Below zero when it comes towards us.
  double along_mps = 0.0;
  double lateral_mps = 0.0;
  // Along and across the road, whichever way the vehicle points.
  double half_length_m = 2.4;
  double half_width_m = 1.0;
};

// A path through standing vehicles, as offsets from the road's centreline at
// even steps along the road.
struct ThreadPath {
  static constexpr std::size_t kMostSteps = 64;
  static constexpr double kStepM = 2.0;
  // None when zero.
  std::size_t count = 0;
  double s = 0.0;
  // The lane he wanted when he chose it.
  double wanted_lane_m = 0.0;
  // Round vehicles that drive, or on the way back from there.
  bool by_line = false;
  std::array<double, kMostSteps> offset_m{};
};

// What a driver knows about his own car when he looks for a way round.
struct ObjectView {
  double s = 0.0;
  double speed_mps = 0.0;
  // From the road's centreline.
  double offset_m = 0.0;
  // Lanes are offsets from the racing line: the present one, the one he would
  // like, and the one he last chose to get round something.
  double lane_m = 0.0;
  double wanted_lane_m = 0.0;
  double chosen_lane_m = 0.0;
  bool chosen = false;
  double edge_margin_m = 1.2;
  // How fast he can move across the road.
  double move_mps = 3.5;
  // How far the car has settled from the lane it was asked for, as in a bend it
  // is only just getting round. Positive when it is left of it.
  double lag_m = 0.0;
  // The next gap hardly wider than a car: when he gets there, when he is through,
  // and the lanes that fit. Nobody changes lanes in there.
  double narrow_from_sec = std::numeric_limits<double>::infinity();
  double narrow_to_sec = 0.0;
  double narrow_low_m = 0.0;
  double narrow_high_m = 0.0;
  // Slow down for what does not fit at this speed but would at a lower one,
  // instead of stopping for it.
  bool ease_off = false;
  // Find a path between standing vehicles where no single lane clears them all.
  bool thread = false;
  // Also when something nearby moves, past a single vehicle, and across an open
  // junction (v0.94).
  bool thread_moving = false;
  // Also round vehicles that drive, as beside the place where he will meet them.
  // A lane keeps its distance from the racing line, which swings across the road
  // while they keep to theirs: drivers saw a free lane close up in front of them,
  // or none where half the road was free (The Tunnel, 2026-12-28).
  bool thread_driving = false;
  // How freely he drives past something that stands, from 0 (at most 38 m/s as
  // soon as there is less room than he likes) to 1 (faster the more room there
  // is, up to any speed).
  double pass_ease = 0.0;
  // When to take such a path: 0 whenever one lane at this speed does not do, 1
  // only when one lane at some speed is slower, except where that lane leads
  // into something further on, 2 there too.
  int thread_last = 0;
  // He is on his way past another racer, in the lane he would like, and how much
  // more than usual a path has to respect that. 0 ignores it: with a parked car
  // in sight, as nearly always on a street, a quick car then sat behind a slow
  // one for a mile (The Tunnel, 2026-12-27).
  bool passing = false;
  double pass_racer = 0.0;
  // On such a pass, what he gets to later than this can wait: he uses the gaps
  // between parked cars. A lane that clears them all is the same for everybody,
  // and nobody ever got past there.
  double pass_look_sec = 100.0;
  // Metres to the left per metre along the road, as the car points now.
  double slope = 0.0;
  // Below one on a wet road.
  double grip = 1.0;
  // The path he is on already, if any. He stays on it while it is good, so that
  // drifting off it shows.
  ThreadPath thread_kept;
};

struct ObjectPlan {
  // Something is in the way or close enough to it to matter.
  bool active = false;
  // No lane gets past it at this speed.
  bool blocked = false;
  // And all that is in the way stands still, or no more than creeps.
  bool standing_only = false;
  bool slow_only = false;
  // Something in reach drives our way or towards us.
  bool driving = false;
  // The lane chosen runs into something further on, to be left in time.
  bool weaving = false;
  double lane_m = 0.0;
  double speed_cap_mps = std::numeric_limits<double>::infinity();
  double brake_decel_mps2 = 0.0;
  // The one met first, for the log: how far ahead its near end is, the lane it
  // is in and how fast it goes our way.
  double object_front_m = 0.0;
  double object_lane_m = 0.0;
  double object_along_mps = 0.0;
  // Drive along this instead of the lane.
  ThreadPath thread;
  // It goes round something that drives and bends no more than the racing line
  // and a change of lane: a matter for the ordinary steering.
  bool thread_by_line = false;
};

// Where the path is at `s`, from the centreline. Past its end it keeps its
// distance from the racing line.
[[nodiscard]] double ThreadOffsetAt(const ThreadPath& thread,
                                    const PlannedPath& path, double s);

// Finds the lane that stays clear of ordinary vehicles for longest, and the
// speed that goes with it. Racers alongside are only kept clear of here;
// following and passing them is the planner's business.
[[nodiscard]] ObjectPlan PlanRoundObjects(const PlannedPath& path,
                                          const ObjectView& view,
                                          const RoadObject* objects,
                                          std::size_t object_count,
                                          const TrafficObservation* racers,
                                          std::size_t racer_count);

// One look at a vehicle, as the game has it.
struct VehicleReading {
  std::uint64_t id = 0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double heading_x = 1.0;
  double heading_y = 0.0;
  double half_length_m = 2.4;
  double half_width_m = 1.0;
  std::uint32_t model = 0;
};

// Where a vehicle's number, place and record are in the game's own object, and
// how much of it holds them.
inline constexpr std::size_t kVehicleBytes = 0xa0;
// Reads the place and heading out of such a copy. False when it holds no vehicle,
// or none that makes sense.
[[nodiscard]] bool ReadVehicle(const std::uint8_t* bytes,
                               VehicleReading* reading);
// The size out of the record all vehicles of a model share: its lowest and
// highest corner, four numbers each. Keeps the usual size if it makes no sense.
inline constexpr std::size_t kVehicleSizeOffset = 0x30;
void ReadVehicleSize(const float* corners, VehicleReading* reading);

// Remembers the vehicles near a course from look to look, and places them on
// it. Their speeds come from where they were before.
class RoadUsers {
 public:
  static constexpr std::size_t kMost = 192;

  // Another course, or none. Forgets everyone.
  void SetPath(const PlannedPath* path);
  void See(const VehicleReading& reading, double now_sec);
  // This vehicle is racing after all, or is the player's.
  void Forget(std::uint64_t id);
  // Everyone still there, moved on to `now_sec`.
  [[nodiscard]] std::size_t Objects(double now_sec, RoadObject* out,
                                    std::size_t most) const;
  [[nodiscard]] std::size_t size() const;

 private:
  // A course can use the same road twice, so a vehicle can be in the way at
  // several places along it.
  static constexpr std::size_t kMostPlaces = 3;

  struct User {
    std::uint64_t id = 0;
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    bool moving_known = false;
    std::size_t places = 0;
    std::array<RoadObject, kMostPlaces> at{};
  };

  [[nodiscard]] bool Place(User* user, const VehicleReading& reading);

  const PlannedPath* path_ = nullptr;
  // Which samples of the course lie in which square of the map.
  std::unordered_map<std::int64_t, std::vector<int>> squares_;
  std::vector<int> near_;
  std::array<User, kMost> users_{};
};

}  // namespace race_ai::core
