#include "race_ai/core/mixed_grid.hpp"

#include <algorithm>
#include <cstdlib>

namespace race_ai::core {
namespace {

// Far more than a race has. A longer list means something is wrong; the cars
// beyond it are ours, as without a mixed grid.
constexpr std::size_t kMaximumSeats = 64;

}  // namespace

void MixedGrid::NewRace(double now_sec) {
  const double since = now_sec - started_sec_;
  if (started_ && since >= 0.0 && since < kSameStartSec) return;
  started_ = true;
  started_sec_ = now_sec;
  if (!seats_.empty()) {
    spares_.clear();
    for (const Seat& seat : seats_) {
      if (seat.model == 0) continue;
      Spare* found = nullptr;
      for (Spare& spare : spares_) {
        if (spare.model == seat.model) found = &spare;
      }
      if (found == nullptr) {
        spares_.push_back(Spare{seat.model, 0});
        found = &spares_.back();
      }
      found->lead += seat.game ? 1 : -1;
    }
  }
  seats_.clear();
  game_first_ = !game_first_;
}

void MixedGrid::Deal() {
  // The cars of each model, in the order the models first turned up. A car
  // whose model could not be read is a model of its own.
  struct Group {
    std::uint32_t model = 0;
    std::vector<std::size_t> cars;
    int lead = 0;  // the side with one car more: 1 the game's, -1 ours
    bool remembered = false;
  };
  std::vector<Group> groups;
  for (std::size_t index = 0; index < seats_.size(); ++index) {
    Group* found = nullptr;
    for (Group& group : groups) {
      if (seats_[index].model != 0 && group.model == seats_[index].model) {
        found = &group;
      }
    }
    if (found == nullptr) {
      groups.push_back(Group{seats_[index].model, {}, 0, false});
      found = &groups.back();
    }
    found->cars.push_back(index);
  }
  int total = 0;
  for (Group& group : groups) {
    if (group.cars.size() % 2 == 0) continue;
    for (const Spare& spare : spares_) {
      if (spare.model != group.model || spare.lead == 0) continue;
      group.lead = spare.lead > 0 ? -1 : 1;
      group.remembered = true;
    }
    total += group.lead;
  }
  bool game_next = game_first_;
  for (Group& group : groups) {
    if (group.cars.size() % 2 == 0 || group.lead != 0) continue;
    group.lead = total != 0 ? (total > 0 ? -1 : 1) : (game_next ? 1 : -1);
    total += group.lead;
  }
  // Swapping every spare car can leave one side ahead when the field is not the
  // last race's. An even race matters more.
  for (auto group = groups.rbegin();
       group != groups.rend() && std::abs(total) > 1; ++group) {
    if (group->lead * total <= 0) continue;
    group->lead = -group->lead;
    total += 2 * group->lead;
  }
  for (const Group& group : groups) {
    // The side with the spare car has the first one too, and then in turn.
    bool game = group.lead != 0 ? group.lead > 0 : game_next;
    if (group.lead == 0) game_next = !game_next;
    for (const std::size_t car : group.cars) {
      seats_[car].game = game;
      game = !game;
    }
  }
}

bool MixedGrid::GameDrives(std::uint64_t vehicle, std::uint32_t model,
                           double now_sec) {
  if (vehicle == 0) return false;
  for (Seat& seat : seats_) {
    // A model that could not be read is the same car, not another one.
    if (seat.vehicle == vehicle &&
        (seat.model == model || seat.model == 0 || model == 0)) {
      seat.seen_sec = now_sec;
      return seat.game;
    }
  }
  seats_.erase(std::remove_if(seats_.begin(), seats_.end(),
                              [&](const Seat& seat) {
                                return seat.vehicle == vehicle ||
                                       now_sec - seat.seen_sec > kGoneSec;
                              }),
               seats_.end());
  if (seats_.size() >= kMaximumSeats) return false;
  if (seats_.empty()) dealt_sec_ = now_sec;
  Seat seat;
  seat.vehicle = vehicle;
  seat.model = model;
  seat.seen_sec = now_sec;
  int same_model = 0;  // game's cars of this model less ours
  int everyone = 0;
  for (const Seat& other : seats_) {
    everyone += other.game ? 1 : -1;
    if (other.model == model) same_model += other.game ? 1 : -1;
  }
  seat.game = everyone != 0     ? everyone < 0
              : same_model != 0 ? same_model < 0
                                : game_first_;
  seats_.push_back(seat);
  if (now_sec - dealt_sec_ <= kDealSec) Deal();
  return seats_.back().game;
}

void MixedGrid::Release(std::uint64_t vehicle, double now_sec) {
  const auto end = std::remove_if(
      seats_.begin(), seats_.end(),
      [&](const Seat& seat) { return seat.vehicle == vehicle; });
  if (end == seats_.end()) return;
  seats_.erase(end, seats_.end());
  if (now_sec - dealt_sec_ <= kDealSec) Deal();
}

}  // namespace race_ai::core
