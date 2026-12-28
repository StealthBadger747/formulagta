#include "race_ai/core/road_objects.hpp"

#include "race_ai/core/math.hpp"
#include "race_ai/core/track_guide.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace race_ai::core {
namespace {

constexpr double kOwnHalfLengthM = 2.4;
constexpr double kOwnHalfWidthM = 1.0;
// Paint does not touch paint: the least room, centre distance beyond the two
// half widths.
constexpr double kTouchM = 0.2;
// Until a car answers the wheel.
constexpr double kAnswerSec = 0.25;
constexpr double kBrakeMps2 = 6.0;
constexpr double kLookSec = 3.0;
// The gap left behind something we have to stop for, bumper to bumper.
constexpr double kStopGapM = 2.5;
// Beside something that moves, on a road with no room to spare for both. Its own
// speed would keep the two side by side for good, as on the exit ramp of Freeway
// Run. Where the sides are clear: this much faster than it, and hold the gap.
constexpr double kSlipPastMps = 5.0;
// Where they touch: this much slower, to get in behind.
constexpr double kDropBackMps = 3.0;
// Unless our middle is past its middle, or will be this soon. Then go on.
constexpr double kPastItSec = 0.4;
// Passing something with no room to spare: this much faster than it, and this
// much more with all the room a driver likes.
constexpr double kSqueezeMps = 10.0;
constexpr double kEasyMps = 28.0;
// A vehicle still beside the road stops for the race, as far as anyone can tell
// from further away than this.
constexpr double kEmergeSec = 1.5;
// Sideways movement below this is a car keeping its lane.
constexpr double kDriftMps = 1.0;
constexpr double kDriftSec = 2.0;
// Racers this close along the road are alongside.
constexpr double kAlongsideM = 7.0;
constexpr double kAlongsideRoomM = 2.6;
constexpr double kAlongsideSec = 0.6;
constexpr double kInLaneM = 1.2;
constexpr double kRollingMps = 5.0;
// Between standing vehicles, the room on one side that is all a driver likes.
constexpr double kThreadEasyM = 0.9;
// What he tries when it does not fit at the present speed: shares of it, and no
// slower than this.
constexpr double kEaseOff[] = {0.85, 0.7, 0.55, 0.42, 0.32, 0.24, 0.18};
constexpr double kCrawlMps = 2.5;
// Below this speed he dares to pass closer than kTouchM.
constexpr double kCarefulMps = 8.0;
constexpr double kStillObjectMps = 0.7;
constexpr double kCreepMps = 3.0;
// What a metre away from the lane we would like, and from the one we are in, is
// worth against room to spare, and a change of mind against staying with it.
constexpr double kFromWanted = 0.2;
constexpr double kFromPresent = 0.2;
constexpr double kChangeOfMind = 0.8;
// What a metre is worth that he will be short of the lane past the next vehicle.
constexpr double kShortOfLane = 6.0;

// Where and when we would meet one object, in lanes (offsets from our line).
struct Meeting {
  // As we draw up to it, are beside it, and leave it behind. Our line can swing
  // metres across the road in between.
  struct Moment {
    double sec = 0.0;
    double low = 0.0;
    double high = 0.0;
    double least = 0.0;
    double most = 0.0;
  };
  std::array<Moment, 3> moments{};
  double from_sec = 0.0;
  double low = 0.0;
  double high = 0.0;
  double margin = 0.0;
  // From our middle to its middle, and from our nose to its tail.
  double gap_m = 0.0;
  double front_m = 0.0;
  double closing_mps = 0.0;
  double along_mps = 0.0;
  // It stands still, so there is no guessing where it will be.
  bool still = false;
  // Or goes so slowly that it might as well.
  bool creeps = false;
};

struct Passing {
  bool hit = false;
  // Even with all the time in the world, this lane leads into it.
  double inside_m = 0.0;
  // Room beyond touching, as a share of what a driver likes.
  double room_share = 1.0;
  double depth_m = 0.0;
};

double LaneAfter(double now, double lane, double sec, double move_mps) {
  const double move = move_mps * std::max(0.0, sec - kAnswerSec);
  return now + Clamp(lane - now, -move, move);
}

// The same with a gap between here and there that holds everybody in line.
double LaneThrough(const ObjectView& view, double now, double lane, double sec,
                   double move_mps) {
  if (sec < view.narrow_from_sec) return LaneAfter(now, lane, sec, move_mps);
  const double inside = Clamp(lane, view.narrow_low_m, view.narrow_high_m);
  const double held =
      Clamp(LaneAfter(now, inside, view.narrow_from_sec, move_mps),
            view.narrow_low_m, view.narrow_high_m);
  return sec <= view.narrow_to_sec
             ? held
             : LaneAfter(held, lane, sec - view.narrow_to_sec, move_mps);
}

Passing PassOn(const ObjectView& view, const Meeting& meeting, double lane_now,
               double lane, double move_mps, double lag_m) {
  Passing passing;
  for (const Meeting::Moment& moment : meeting.moments) {
    const double there = moment.least <= moment.most
                             ? Clamp(lane, moment.least, moment.most)
                             : 0.5 * (moment.least + moment.most);
    if (there > moment.low && there < moment.high) {
      passing.inside_m = std::max(
          passing.inside_m, std::min(there - moment.low, moment.high - there));
    }
    const double at =
        LaneThrough(view, lane_now, there + lag_m, moment.sec, move_mps);
    if (at > moment.low && at < moment.high) {
      passing.hit = true;
      passing.depth_m = std::max(
          passing.depth_m, std::min(at - moment.low, moment.high - at));
      passing.room_share = 0.0;
    } else {
      const double room = at <= moment.low ? moment.low - at
                                           : at - moment.high;
      passing.room_share =
          std::min(passing.room_share, Clamp(room / meeting.margin, 0.0, 1.0));
    }
  }
  return passing;
}

// How far it is from `lane` to the nearest one past this vehicle, or infinity
// when the road leaves none.
double WayAcross(const Meeting& meeting, double lane, double rightmost,
                 double leftmost) {
  double nearest = std::numeric_limits<double>::infinity();
  for (const double other : {meeting.low - 0.4 * meeting.margin,
                             meeting.high + 0.4 * meeting.margin}) {
    bool open = other >= rightmost && other <= leftmost;
    for (const Meeting::Moment& moment : meeting.moments) {
      open = open && other >= moment.least && other <= moment.most;
    }
    if (open) nearest = std::min(nearest, std::abs(other - lane));
  }
  return nearest;
}

// Whether some lane past this one is within `reach` metres of `lane`.
bool CanChangeFor(const Meeting& meeting, double lane, double reach,
                  double rightmost, double leftmost) {
  for (const double other : {meeting.low - 0.4 * meeting.margin,
                             meeting.high + 0.4 * meeting.margin}) {
    bool open = std::abs(other - lane) <= reach && other >= rightmost &&
                other <= leftmost;
    for (const Meeting::Moment& moment : meeting.moments) {
      open = open && other >= moment.least && other <= moment.most;
    }
    if (open) return true;
  }
  return false;
}

// Far enough to stop from any speed.
double LookSec(double speed) { return kLookSec + speed / (2.0 * kBrakeMps2); }

// The way round at the speed in `view`, held all the way. `rolling` is the least
// speed reckoned with; whatever is within `look_m` counts, however long it takes
// to get there.
ObjectPlan PlanAtSpeed(const PlannedPath& path, const ObjectView& view,
                       double rolling, double look_m, const RoadObject* objects,
                       std::size_t object_count,
                       const TrafficObservation* racers,
                       std::size_t racer_count) {
  ObjectPlan plan;
  plan.lane_m = view.wanted_lane_m;
  if (objects == nullptr || object_count == 0) return plan;
  constexpr std::size_t kMostMeetings = 12;
  std::array<Meeting, kMostMeetings> meetings{};
  std::size_t count = 0;
  const double length = WrapLengthM(path);
  // Plan as if rolling, so that a car at rest still looks where it will go.
  const double speed = std::max(rolling, view.speed_mps);
  // A car only moves across the road as it moves along it.
  const double move_mps =
      std::min(view.move_mps, 0.5 + 0.25 * std::max(0.0, view.speed_mps));
  const double look_sec = LookSec(speed);
  for (std::size_t index = 0; index < object_count; ++index) {
    const RoadObject& object = objects[index];
    if (!std::isfinite(object.s) || !std::isfinite(object.offset_m)) continue;
    const double gap = WrapSigned(object.s - view.s, length);
    const double reach = object.half_length_m + kOwnHalfLengthM;
    if (gap + reach < 0.0) continue;
    const double front = gap - reach;
    double closing = speed - object.along_mps;
    if (closing < 0.5) {
      // As fast as we are. Only worth a thought right in front of us.
      if (front > 4.0) continue;
      closing = 0.5;
    }
    Meeting meeting;
    meeting.from_sec = std::max(0.0, front) / closing;
    if (meeting.from_sec > look_sec && front > look_m) continue;
    const double to_sec =
        std::min(meeting.from_sec + 1.5, std::max(0.0, gap + reach) / closing);
    meeting.gap_m = gap;
    meeting.front_m = front;
    meeting.closing_mps = closing;
    meeting.along_mps = object.along_mps;
    meeting.still = std::abs(object.along_mps) + std::abs(object.lateral_mps) <
                    kStillObjectMps;
    meeting.creeps =
        std::abs(object.along_mps) + std::abs(object.lateral_mps) < kCreepMps;
    const LaneBounds road = path.LaneBoundsAt(object.s, 0.0);
    const double object_line = path.OffsetAt(object.s);
    const double beside =
        std::max(object.offset_m - object.half_width_m -
                     (object_line + road.maximum_offset_m),
                 (object_line + road.minimum_offset_m) -
                     (object.offset_m + object.half_width_m));
    double drift = std::abs(object.lateral_mps) > kDriftMps
                       ? Clamp(object.lateral_mps, -25.0, 25.0)
                       : 0.0;
    if (beside > 0.0 && meeting.from_sec > kEmergeSec) drift = 0.0;
    const double touch =
        view.ease_off && meeting.still
            ? kTouchM * Clamp(view.speed_mps / kCarefulMps, 0.0, 1.0)
            : kTouchM;
    const double half = object.half_width_m + kOwnHalfWidthM + touch;
    double least = -std::numeric_limits<double>::infinity();
    double most = std::numeric_limits<double>::infinity();
    meeting.low = std::numeric_limits<double>::infinity();
    meeting.high = -std::numeric_limits<double>::infinity();
    for (std::size_t part = 0; part < meeting.moments.size(); ++part) {
      Meeting::Moment& moment = meeting.moments[part];
      const double share = 0.5 * static_cast<double>(part);
      moment.sec = meeting.from_sec + share * (to_sec - meeting.from_sec);
      const double at = object.s + object.along_mps * moment.sec +
                        (2.0 * share - 1.0) * object.half_length_m;
      const double there = object.offset_m +
                           drift * std::min(moment.sec, kDriftSec) -
                           path.OffsetAt(at);
      const LaneBounds bounds = path.LaneBoundsAt(at, view.edge_margin_m);
      moment.low = there - half;
      moment.high = there + half;
      moment.least = bounds.minimum_offset_m;
      moment.most = bounds.maximum_offset_m;
      least = std::max(least, moment.least);
      most = std::min(most, moment.most);
      meeting.low = std::min(meeting.low, moment.low);
      meeting.high = std::max(meeting.high, moment.high);
    }
    // More room the faster we go by, and for one that may still move.
    meeting.margin = Clamp(0.4 + 0.02 * closing, 0.5, 1.4);
    if (std::abs(object.along_mps) + std::abs(object.lateral_mps) > 1.0) {
      meeting.margin += 0.2 + std::min(0.4, 0.1 * meeting.from_sec);
    }
    if (meeting.high + meeting.margin < least - 0.5 ||
        meeting.low - meeting.margin > most + 0.5) {
      // Clear of every lane, unless our own car is out there.
      const double own = view.offset_m - path.OffsetAt(view.s);
      if (own < meeting.low - meeting.margin ||
          own > meeting.high + meeting.margin) {
        continue;
      }
    }
    if (count < kMostMeetings) {
      meetings[count++] = meeting;
    } else {
      Meeting* latest = &meetings[0];
      for (Meeting& other : meetings) {
        if (other.from_sec > latest->from_sec) latest = &other;
      }
      if (meeting.from_sec < latest->from_sec) *latest = meeting;
    }
  }
  if (count == 0) return plan;
  for (std::size_t index = 0; index < count; ++index) {
    plan.driving = plan.driving || !meetings[index].creeps;
  }

  const Meeting* first = &meetings[0];
  for (std::size_t index = 1; index < count; ++index) {
    if (meetings[index].from_sec < first->from_sec) first = &meetings[index];
  }
  plan.object_front_m = first->front_m;
  plan.object_lane_m = 0.5 * (first->low + first->high);
  plan.object_along_mps = first->along_mps;
  const double lane_now = view.offset_m - path.OffsetAt(view.s);
  // Racers alongside are walls until they are gone.
  double rightmost = -std::numeric_limits<double>::infinity();
  double leftmost = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; racers != nullptr && index < racer_count;
       ++index) {
    const TrafficObservation& racer = racers[index];
    if (!std::isfinite(racer.s) || !std::isfinite(racer.center_offset_m)) {
      continue;
    }
    const double gap = WrapSigned(racer.s - view.s, length);
    const double later =
        gap + kAlongsideSec * (racer.speed_mps - view.speed_mps);
    if (std::min(gap, later) > kAlongsideM ||
        std::max(gap, later) < -kAlongsideM) {
      continue;
    }
    const double theirs = racer.center_offset_m - path.OffsetAt(racer.s);
    if (std::abs(theirs - lane_now) < kInLaneM) continue;  // Ahead or behind.
    if (theirs > lane_now) {
      leftmost = std::min(leftmost,
                          std::max(lane_now, theirs - kAlongsideRoomM));
    } else {
      rightmost = std::max(rightmost,
                           std::min(lane_now, theirs + kAlongsideRoomM));
    }
  }
  const auto reachable = [&](double lane) {
    return Clamp(lane, rightmost, leftmost);
  };
  // On his way past a racer the lane he wants counts for more, and he is not
  // held to the one he is in: the Comet pulled out to pass a Sultan, and this put
  // it back behind him at once, for a mile, with both lanes free.
  const bool on_pass = view.passing && view.pass_racer > 0.0;
  const double from_wanted =
      on_pass ? kFromWanted * (1.0 + view.pass_racer) : kFromWanted;
  const auto cost_of = [&](double lane) {
    double cost = from_wanted * std::abs(lane - view.wanted_lane_m) +
                  (on_pass ? 0.0 : kFromPresent * std::abs(lane - view.lane_m));
    if (view.chosen) {
      cost += kChangeOfMind * std::min(1.0, std::abs(lane - view.chosen_lane_m));
    }
    for (std::size_t index = 0; index < count; ++index) {
      const Meeting& meeting = meetings[index];
      if (on_pass && meeting.from_sec > view.pass_look_sec) continue;
      const Passing passing =
          PassOn(view, meeting, lane_now, lane, move_mps, view.lag_m);
      // What comes after the first can still be dealt with once it is behind us.
      // How far away the first is does not matter: a lane that looks good from
      // far off and bad from close by means changing sides at the last moment.
      const double after = meeting.from_sec - first->from_sec;
      const double weight = 1.0 / (1.0 + 1.5 * after * after);
      if (passing.hit && view.ease_off && meeting.still && first->still &&
          &meeting != first) {
        // Between the two he has to get across. Stay close enough to the first
        // to manage it.
        const double way = WayAcross(meeting, lane, rightmost, leftmost);
        const double reach =
            move_mps * std::max(0.0, meeting.from_sec - first->moments[2].sec -
                                         kAnswerSec);
        if (std::isfinite(way)) {
          const double crossing =
              way > reach ? 10.0 + kShortOfLane * (way - reach)
                          : 10.0 * (way / std::max(0.1, reach));
          // Never cheaper than it was: a lane clear of both is better still.
          cost += std::max(crossing, weight * (passing.inside_m > 0.0
                                                   ? 30.0 + 4.0 * passing.inside_m
                                                   : 10.0 + 12.0 * passing.depth_m));
          continue;
        }
      }
      if (passing.hit) {
        // A good lane reached too late is still better than turning back.
        cost += weight * (passing.inside_m > 0.0 ? 30.0 + 4.0 * passing.inside_m
                                                 : 10.0 + 12.0 * passing.depth_m);
      } else {
        const double lack = 1.0 - passing.room_share;
        cost += weight * 6.0 * lack * lack;
      }
    }
    return cost;
  };

  double best = reachable(view.wanted_lane_m);
  double best_cost = cost_of(best);
  const double wanted_cost = best_cost;
  const auto consider = [&](double lane) {
    // Lanes only have to exist where something is met; the first one counts.
    const Meeting::Moment& beside = first->moments[1];
    lane = reachable(
        Clamp(lane, beside.least, std::max(beside.least, beside.most)));
    const double cost = cost_of(lane);
    if (cost < best_cost - 1e-9) {
      best_cost = cost;
      best = lane;
    }
  };
  consider(view.lane_m);
  if (view.chosen) consider(view.chosen_lane_m);
  for (std::size_t index = 0; index < count; ++index) {
    const Meeting& meeting = meetings[index];
    consider(meeting.low - meeting.margin - 0.02);
    consider(meeting.high + meeting.margin + 0.02);
    consider(meeting.low - 0.4 * meeting.margin);
    consider(meeting.high + 0.4 * meeting.margin);
    for (const Meeting::Moment& moment : meeting.moments) {
      consider(moment.low - 0.4 * meeting.margin);
      consider(moment.high + 0.4 * meeting.margin);
      consider(moment.least);
      consider(moment.most);
    }
  }
  plan.lane_m = best;
  plan.active = std::abs(best - view.wanted_lane_m) > 0.05 || wanted_cost > 0.3 ||
                view.chosen;

  bool moving_in_the_way = false;
  bool driving_in_the_way = false;
  for (std::size_t index = 0; index < count; ++index) {
    const Meeting& meeting = meetings[index];
    if (on_pass && meeting.from_sec > view.pass_look_sec) continue;
    const Passing passing =
        PassOn(view, meeting, lane_now, best, move_mps, view.lag_m);
    const double theirs = std::max(0.0, meeting.along_mps);
    if (passing.hit && &meeting != first &&
        CanChangeFor(meeting, best,
                     move_mps * (meeting.from_sec - first->moments[2].sec -
                                 kAnswerSec),
                     rightmost, leftmost)) {
      plan.weaving = plan.weaving || (meeting.still && first->still);
      continue;  // Its turn comes once the first is behind us.
    }
    const bool beside = meeting.along_mps > kCreepMps && meeting.front_m < 0.0;
    if (passing.hit && beside) {
      plan.active = true;
      if (meeting.gap_m <
          kPastItSec * std::max(0.0, view.speed_mps - meeting.along_mps)) {
        continue;
      }
      const Meeting::Moment& now = meeting.moments[0];
      const Meeting::Moment& later = meeting.moments[2];
      const bool right_of_it = lane_now <= now.low + kTouchM;
      if (right_of_it || lane_now >= now.high - kTouchM) {
        plan.speed_cap_mps =
            std::min(plan.speed_cap_mps, theirs + kSlipPastMps);
        if (&meeting == first) {
          plan.lane_m = right_of_it ? later.low - (now.low - lane_now)
                                    : later.high + (lane_now - now.high);
        }
        continue;
      }
    }
    if (passing.hit) {
      plan.active = true;
      plan.blocked = true;
      moving_in_the_way = moving_in_the_way || !meeting.still;
      driving_in_the_way = driving_in_the_way || !meeting.creeps;
      // Of the road between us and something coming, only our share is ours.
      const double ours =
          meeting.along_mps < 0.0
              ? meeting.front_m * speed / std::max(1.0, meeting.closing_mps)
              : meeting.front_m;
      const double room = std::max(0.0, ours - kStopGapM);
      plan.speed_cap_mps =
          std::min(plan.speed_cap_mps,
                   theirs + std::sqrt(2.0 * kBrakeMps2 * room));
      if (beside) {
        plan.speed_cap_mps =
            std::min(plan.speed_cap_mps, std::max(0.0, theirs - kDropBackMps));
      }
      const double over = std::max(0.0, view.speed_mps - theirs);
      const double need = over * over / (2.0 * std::max(1.0, room));
      if (need > 0.5 * kBrakeMps2) {
        plan.brake_decel_mps2 = std::max(plan.brake_decel_mps2, need);
      }
    } else if (passing.room_share < 1.0 && meeting.along_mps > -2.0) {
      // What stands stays where it is, so with nearly all the room he likes
      // there is no reason to brake. A limit that fell from any speed to 38 m/s
      // for a hand's breadth had the whole field crawl past parked cars (The
      // Tunnel, 2026-12-27).
      const double ease = meeting.still ? Clamp(view.pass_ease, 0.0, 1.0) : 0.0;
      const double pass =
          theirs + kSqueezeMps +
          kEasyMps * passing.room_share /
              std::max(0.02, 1.0 - ease * passing.room_share);
      if (speed > pass) {
        plan.speed_cap_mps = std::min(
            plan.speed_cap_mps,
            std::sqrt(pass * pass +
                      2.0 * kBrakeMps2 * std::max(0.0, meeting.front_m)));
      }
    }
  }
  plan.standing_only = plan.blocked && !moving_in_the_way;
  plan.slow_only = plan.blocked && !driving_in_the_way;
  return plan;
}

// The straightest way between vehicles that stand still, found on a grid.
//
// A lane is an offset from the racing line, and that line can swing across the
// road between two of them. Rialto Run, 6,900 m: straight on past a row of
// parked cars and a taxi standing opposite is a change of 2.5 m in lane, which
// every car of ours took for too much and stopped (v0.90, v0.91).
constexpr double kThreadCellM = 0.2;
constexpr std::size_t kMostCells = 121;
constexpr int kMostCellsAside = 5;
constexpr double kThreadPastM = 16.0;
// Never closer than this, and the room he would like.
constexpr double kThreadTouchM = 0.05;
constexpr double kThreadRoomM = 0.7;
// Costs: of slope squared per metre, of turning from the way the car points, of
// no room left per metre, and of a metre squared away from the wanted lane.
constexpr double kSlopeCost = 20.0;
constexpr double kTurnCost = 60.0;
constexpr double kNoRoomCost = 1.5;
constexpr double kAwayCost = 0.004;
constexpr double kThreadAccelMps2 = 8.0;
constexpr double kLineAccelMps2 = 14.0;
constexpr double kSameBend = 3.0e-4;
// A bend nearer than this comes too soon to brake for.
constexpr double kTooLateSec = 0.25;
constexpr double kBumpSec = 0.2;
// A lane wanted for passing a racer that is this far from the one the path was
// made for asks for another path.
constexpr double kOtherLaneM = 0.8;
// Further off his path than this he looks for another.
constexpr double kThreadOffM = 0.9;
// Round vehicles that drive, at speed, he strays further before he plans anew.
constexpr double kDrivingOffM = 1.4;
// A racer alongside is a wall that moves along with the racing line: this long,
// this far to either end of him, and this much room between the two cars.
constexpr double kBesideSec = 2.5;
// Back on his lane, near enough and pointing along it, he is done.
constexpr double kReturnedM = 0.5;
constexpr double kReturnedSlope = 0.03;
constexpr double kReturnSec = 2.0;
constexpr double kReturnFromMps = 15.0;
constexpr double kBesideM = 6.0;
constexpr double kBesideRoomM = 2.6;
// A path that bends tighter than this no car can follow. Rather than that he
// goes closer to the edge of the road than he otherwise would. Rialto Run,
// 6,917 m: two cars standing across the road left a slot 10 cm wide within his
// usual distance from the edge, and he stopped in front of it (v1.0.1).
constexpr double kThreadSharpest = 0.10;
constexpr double kThreadEdgeM = 0.5;
// What moves is taken to be everywhere it gets to until he is past it, or for
// this long, and what creeps (kCreepMps) is as good as standing. Rialto Run:
// a queue at a traffic light that others were still joining made him stop in it
// (v0.92, v0.93).
constexpr double kSweepSec = 3.0;
// The extra room one that drives gets.
constexpr double kDrivingRoomM = 0.25;
// Past one that drives he goes this much faster than past one that stands, for
// the same room and speed difference.
constexpr double kDrivingEasyMps = 20.0;

// When he gets to each step ahead at the pace of his plan. One who counted on
// the speed he had before a bend met them elsewhere than he had planned for.
constexpr double kPlanBrakeMps2 = 8.0;
constexpr double kPlanPullMps2 = 3.0;

void ArrivalTimes(const PlannedPath& path, double s, double speed,
                  std::array<double, ThreadPath::kMostSteps>* arrival) {
  constexpr double kStep = ThreadPath::kStepM;
  constexpr std::size_t kMost = ThreadPath::kMostSteps;
  // What he brakes for further on counts here as well.
  constexpr std::size_t kBeyond = 48;
  std::array<double, kMost> fastest{};
  double square = std::numeric_limits<double>::infinity();
  for (std::size_t step = kMost + kBeyond; step-- > 0;) {
    const double cap = path.PaceVCapAt(s + kStep * static_cast<double>(step));
    square = std::min(square + 2.0 * kPlanBrakeMps2 * kStep, cap * cap);
    if (step < kMost) fastest[step] = std::sqrt(square);
  }
  double now = speed;
  (*arrival)[0] = 0.0;
  for (std::size_t step = 1; step < kMost; ++step) {
    const double next = std::max(
        kRollingMps,
        std::min(fastest[step], std::sqrt(now * now +
                                          2.0 * kPlanPullMps2 * kStep)));
    (*arrival)[step] = (*arrival)[step - 1] + 2.0 * kStep / (now + next);
    now = next;
  }
}

struct ThreadStep {
  double low = 0.0;   // The road's own edges for the car's middle.
  double high = 0.0;
  double wanted = 0.0;
  // How far a car that keeps to his way moves across the road up to the next
  // step: with the racing line at speed, not at all among standing cars.
  double drift = 0.0;
};

// Room between the car's middle at `y` and the nearest vehicle standing beside
// step `s`; below zero inside one. `along` gets how fast that one goes our way.
double ThreadRoom(const RoadObject* const* standing, std::size_t count,
                  double length, double s, double y, double* along = nullptr) {
  double room = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < count; ++index) {
    const RoadObject& object = *standing[index];
    if (std::abs(WrapSigned(object.s - s, length)) >
        object.half_length_m + kOwnHalfLengthM) {
      continue;
    }
    const double here = std::abs(y - object.offset_m) -
                        (object.half_width_m + kOwnHalfWidthM + kThreadTouchM);
    if (here < room && along != nullptr) *along = object.along_mps;
    room = std::min(room, here);
  }
  return room;
}

// How the road itself bends, along its middle.
double RoadCurvature(const PlannedPath& path, double s) {
  constexpr double kSpanM = 3.0;
  const PlannedPathSample before = path.SampleAt(s - kSpanM);
  const PlannedPathSample after = path.SampleAt(s + kSpanM);
  return std::atan2(before.n_x * after.n_y - before.n_y * after.n_x,
                    before.n_x * after.n_x + before.n_y * after.n_y) /
         (2.0 * kSpanM);
}

double ThreadCurvature(const PlannedPath& path, const ThreadPath& thread,
                       std::size_t step) {
  constexpr double kStep = ThreadPath::kStepM;
  return RoadCurvature(path, thread.s + kStep * static_cast<double>(step)) +
         (thread.offset_m[step - 2] - 2.0 * thread.offset_m[step] +
          thread.offset_m[step + 2]) /
             (4.0 * kStep * kStep);
}

// Bends the path as little as it can be bent, on the side of each vehicle and
// between the edges the grid found, and back towards the lane he wants. Solved
// exactly for what holds it, over and over until that no longer changes.
constexpr double kClearM = 0.35;
constexpr double kWideM = 0.95;
constexpr double kWideWeight = 1.0e-4;
constexpr double kHoldWeight = 5.0;
constexpr double kHeadingWeight = 30.0;
constexpr double kWantedWeight = 2.5e-6;
constexpr double kBackSec = 1.3;
constexpr double kBackFromMps = 28.0;

void Straighten(const PlannedPath& path, const ObjectView& view,
                const ThreadStep* road, const RoadObject* const* standing,
                std::size_t standing_count, double length, double from,
                double heading, bool by_line, ThreadPath* thread) {
  constexpr std::size_t kMost = ThreadPath::kMostSteps;
  constexpr double kStep = ThreadPath::kStepM;
  constexpr double kPerStep2 = 1.0 / (kStep * kStep);
  const std::size_t count = thread->count;
  // At speed the racing line is the quickest way there is, so the least bend is
  // the least beside it, and he comes back to it no quicker than his speed
  // allows.
  const double back =
      by_line ? 1.0 / std::pow(kBackSec * std::max(kBackFromMps, view.speed_mps),
                               4.0)
              : kWantedWeight;
  std::array<double, kMost> bend{};
  std::array<double, kMost> low{};
  std::array<double, kMost> high{};
  std::array<bool, kMost> beside{};
  std::array<bool, kMost> low_car{};
  std::array<bool, kMost> high_car{};
  for (std::size_t step = 0; step < count; ++step) {
    const double at = view.s + kStep * static_cast<double>(step);
    const double grid = thread->offset_m[step];
    bend[step] = RoadCurvature(path, at);
    low[step] = std::min(grid, road[step].low);
    high[step] = std::max(grid, road[step].high);
    for (std::size_t index = 0; index < standing_count; ++index) {
      const RoadObject& object = *standing[index];
      if (std::abs(WrapSigned(object.s - at, length)) >
          object.half_length_m + kOwnHalfLengthM + 0.5 * kStep) {
        continue;
      }
      const double reach =
          object.half_width_m + kOwnHalfWidthM + kThreadTouchM;
      if (grid >= object.offset_m) {
        low[step] = std::max(low[step], object.offset_m + reach);
        low_car[step] = true;
      } else {
        high[step] = std::min(high[step], object.offset_m - reach);
        high_car[step] = true;
      }
      beside[step] = true;
    }
  }
  if (by_line) {
    for (std::size_t step = 1; step + 1 < count; ++step) {
      bend[step] = (2.0 * road[step].wanted - road[step - 1].wanted -
                    road[step + 1].wanted) *
                   kPerStep2;
    }
  }
  std::array<double, kMost>& y = thread->offset_m;
  std::array<double, kMost> bottom{};
  std::array<double, kMost> top{};
  std::array<double, kMost> wide_bottom{};
  std::array<double, kMost> wide_top{};
  // Pointing across the road, the car takes more of it.
  const auto set_room = [&]() {
    for (std::size_t step = 1; step < count; ++step) {
      const double slope = (y[std::min(step + 1, count - 1)] - y[step - 1]) /
                           (2.0 * kStep);
      const double clear =
          beside[step] ? kClearM + kOwnHalfLengthM *
                                       std::min(0.25, std::abs(slope))
                       : 0.0;
      bottom[step] = low[step] + clear;
      top[step] = high[step] - clear;
      if (bottom[step] > top[step]) {
        bottom[step] = top[step] = 0.5 * (low[step] + high[step]);
      }
      // So much room that he need not slow down, where the road has it. Only a
      // wish: held to it, the path took on every bump of the road's edge.
      wide_bottom[step] = -std::numeric_limits<double>::infinity();
      wide_top[step] = std::numeric_limits<double>::infinity();
      if (by_line && beside[step]) {
        const double more = std::max(0.0, kWideM - clear);
        const double wants = more * ((low_car[step] ? 1.0 : 0.0) +
                                     (high_car[step] ? 1.0 : 0.0));
        const double share =
            std::min(1.0, (top[step] - bottom[step]) / std::max(0.01, wants));
        if (low_car[step]) wide_bottom[step] = bottom[step] + share * more;
        if (high_car[step]) wide_top[step] = top[step] - share * more;
      }
    }
  };
  const auto energy = [&](const std::array<double, kMost>& at) {
    const double turn = at[1] - at[0] - heading * kStep;
    double sum = 1.0e4 * (at[0] - from) * (at[0] - from) +
                 kHeadingWeight * turn * turn;
    for (std::size_t step = 1; step < count; ++step) {
      if (step + 1 < count) {
        const double bent =
            bend[step] +
            (at[step - 1] - 2.0 * at[step] + at[step + 1]) * kPerStep2;
        sum += kStep * bent * bent;
      }
      const double away = at[step] - road[step].wanted;
      const double over = std::max(
          0.0, std::max(bottom[step] - at[step], at[step] - top[step]));
      const double short_of =
          std::max(0.0, std::max(wide_bottom[step] - at[step],
                                 at[step] - wide_top[step]));
      sum += kStep * (back * away * away + kHoldWeight * over * over +
                      kWideWeight * short_of * short_of);
    }
    return sum;
  };
  set_room();
  y[0] = from;
  double now = energy(y);
  constexpr int kPasses = 40;
  for (int pass = 0; pass < kPasses; ++pass) {
    if (pass == kPasses / 2) {
      set_room();
      now = energy(y);
    }
    // Diagonals of the symmetric system, and its right side.
    std::array<double, kMost> main{};
    std::array<double, kMost> one{};
    std::array<double, kMost> two{};
    std::array<double, kMost> right{};
    for (std::size_t step = 1; step + 1 < count; ++step) {
      const double weight = kStep * kPerStep2 * kPerStep2;
      const double pull = -kStep * kPerStep2 * bend[step];
      main[step - 1] += weight;
      main[step] += 4.0 * weight;
      main[step + 1] += weight;
      one[step - 1] -= 2.0 * weight;
      one[step] -= 2.0 * weight;
      two[step - 1] += weight;
      right[step - 1] += pull;
      right[step] -= 2.0 * pull;
      right[step + 1] += pull;
    }
    main[0] += 1.0e4 + kHeadingWeight;
    main[1] += kHeadingWeight;
    one[0] -= kHeadingWeight;
    right[0] += 1.0e4 * from - kHeadingWeight * heading * kStep;
    right[1] += kHeadingWeight * heading * kStep;
    for (std::size_t step = 1; step < count; ++step) {
      main[step] += kStep * back;
      right[step] += kStep * back * road[step].wanted;
      if (y[step] < wide_bottom[step] || y[step] > wide_top[step]) {
        main[step] += kStep * kWideWeight;
        right[step] += kStep * kWideWeight *
                       (y[step] < wide_bottom[step] ? wide_bottom[step]
                                                    : wide_top[step]);
      }
      if (y[step] >= bottom[step] && y[step] <= top[step]) continue;
      main[step] += kStep * kHoldWeight;
      right[step] += kStep * kHoldWeight *
                     (y[step] < bottom[step] ? bottom[step] : top[step]);
    }
    // Solve it: main = D, one and two become the factors below it.
    for (std::size_t step = 0; step < count; ++step) {
      const double first = one[step] / main[step];
      const double second = two[step] / main[step];
      if (step + 1 < count) {
        main[step + 1] -= first * one[step];
        one[step + 1] -= first * two[step];
        right[step + 1] -= first * right[step];
      }
      if (step + 2 < count) {
        main[step + 2] -= second * two[step];
        right[step + 2] -= second * right[step];
      }
      right[step] /= main[step];
      one[step] = first;
      two[step] = second;
    }
    for (std::size_t step = count; step-- > 0;) {
      if (step + 1 < count) right[step] -= one[step] * right[step + 1];
      if (step + 2 < count) right[step] -= two[step] * right[step + 2];
    }
    // As far that way as it helps.
    double share = 1.0;
    double then = now;
    std::array<double, kMost> tried{};
    for (; share > 1.0e-3; share *= 0.5) {
      for (std::size_t step = 0; step < count; ++step) {
        tried[step] = y[step] + share * (right[step] - y[step]);
      }
      then = energy(tried);
      if (then < now) break;
    }
    const bool settled = !(now - then > 1.0e-3 * now);
    if (then < now) {
      y = tried;
      now = then;
    }
    if (settled) {
      if (pass >= kPasses / 2) break;
      pass = kPasses / 2 - 1;  // Once more with the room it takes this way.
    }
  }
}

bool Thread(const PlannedPath& path, const ObjectView& view,
            const RoadObject* objects, std::size_t object_count,
            const TrafficObservation* racers, std::size_t racer_count,
            ObjectPlan* plan) {
  const double length = WrapLengthM(path);
  const double speed = std::max(kRollingMps, view.speed_mps);
  const double most_ahead = std::min(
      speed * LookSec(speed),
      ThreadPath::kStepM * (ThreadPath::kMostSteps - 1) - kThreadPastM);
  constexpr std::size_t kMostStanding = 24;
  std::array<const RoadObject*, kMostStanding> standing{};
  std::array<RoadObject, kMostStanding> swept{};
  bool any_driving = false;
  std::array<const TrafficObservation*, 4> racer_walls{};
  std::size_t walls = 0;
  std::array<double, ThreadPath::kMostSteps> arrival{};
  std::size_t count = 0;
  double last = 0.0;
  bool any_still = false;
  for (std::size_t index = 0; index < object_count; ++index) {
    RoadObject object = objects[index];
    if (!std::isfinite(object.s) || !std::isfinite(object.offset_m)) continue;
    const bool still = std::abs(object.along_mps) +
                           std::abs(object.lateral_mps) <
                       kStillObjectMps;
    const bool drives = std::abs(object.along_mps) >= kCreepMps;
    if (drives && view.thread_driving) {
      const double nose = WrapSigned(object.s - view.s, length);
      const double half = object.half_length_m + kOwnHalfLengthM;
      if (nose + half < 0.0) continue;
      if (!any_driving) ArrivalTimes(path, view.s, speed, &arrival);
      // From where our nose is at its tail to where our tail is past its nose.
      double from_m = -1.0;
      double to_m = -1.0;
      double met_sec = 0.0;
      for (std::size_t step = 0; step < arrival.size(); ++step) {
        const double here = ThreadPath::kStepM * static_cast<double>(step);
        const double between = nose + object.along_mps * arrival[step] - here;
        if (between > half) continue;
        if (from_m < 0.0) {
          from_m = here;
          met_sec = arrival[step];
        }
        to_m = here;
        if (between < -half) break;
      }
      if (from_m < 0.0 || from_m > most_ahead) continue;
      const double sec = Clamp(met_sec, 0.0, kDriftSec);
      if (std::abs(object.lateral_mps) > kDriftMps) {
        object.offset_m += 0.5 * object.lateral_mps * sec;
        object.half_width_m += 0.5 * std::abs(object.lateral_mps) * sec;
      }
      object.half_width_m += kDrivingRoomM;
      object.s = view.s + 0.5 * (from_m + to_m);
      object.half_length_m =
          std::max(half, 0.5 * (to_m - from_m)) - kOwnHalfLengthM;
      any_driving = true;
    } else if (!still && view.thread_moving) {
      const double there = WrapSigned(object.s - view.s, length) +
                           object.half_length_m + kOwnHalfLengthM;
      if (there < 0.0 && object.along_mps <= speed) continue;
      const double sec = Clamp(there / speed, 0.0, kSweepSec);
      const double along = object.along_mps * sec;
      const double aside = object.lateral_mps * sec;
      object.s += 0.5 * along;
      object.offset_m += 0.5 * aside;
      object.half_length_m += 0.5 * std::abs(along);
      object.half_width_m += 0.5 * std::abs(aside);
    }
    const double gap = WrapSigned(object.s - view.s, length);
    const double reach = object.half_length_m + kOwnHalfLengthM;
    if (gap + reach < 0.0 || gap - reach > most_ahead) continue;
    if (!still && !view.thread_moving) return false;
    if (count == kMostStanding) return false;
    any_still = any_still || still;
    swept[count] = object;
    standing[count] = &swept[count];
    ++count;
    last = std::max(last, gap + reach);
  }
  // Past them all, the way back to his lane is still part of the path: let go
  // there, still pointing away from it, he swung back too hard and slid.
  const bool returning = count == 0 && view.thread_driving &&
                         view.thread_kept.count != 0 &&
                         view.thread_kept.by_line && speed >= kReturnFromMps;
  if (returning) {
    const double line = path.OffsetAt(view.s);
    const double line_slope =
        (path.OffsetAt(view.s + 4.0) - line) / 4.0;
    if (std::abs(view.offset_m - line - view.wanted_lane_m) < kReturnedM &&
        std::abs(view.slope - line_slope) < kReturnedSlope) {
      return false;
    }
    any_driving = true;
    ArrivalTimes(path, view.s, speed, &arrival);
    last = Clamp(kReturnSec * speed, 40.0, most_ahead);
  } else if (view.thread_moving) {
    if (count == 0 || (!any_still && !any_driving && !plan->slow_only &&
                       view.thread_kept.count == 0)) {
      return false;
    }
    last = std::min(last, most_ahead);
  } else if (count < (view.thread_kept.count != 0 ? 1u : 2u)) {
    return false;
  }
  for (std::size_t index = 0; racers != nullptr && index < racer_count;
       ++index) {
    if (std::isfinite(racers[index].s) &&
        std::abs(WrapSigned(racers[index].s - view.s, length)) < kAlongsideM &&
        std::abs(racers[index].center_offset_m - view.offset_m) >= kInLaneM) {
      if (!any_driving || walls == racer_walls.size()) {
        return false;  // Nor with somebody alongside.
      }
      racer_walls[walls++] = &racers[index];
    }
  }
  // How far he may go to either side at a step, for the racers beside him.
  const auto beside_limits = [&](std::size_t step, double* lowest,
                                 double* highest) {
    const double at = view.s + ThreadPath::kStepM * static_cast<double>(step);
    if (step >= arrival.size() || arrival[step] > kBesideSec) return;
    for (std::size_t wall = 0; wall < walls; ++wall) {
      const TrafficObservation& racer = *racer_walls[wall];
      const double between =
          WrapSigned(racer.s + racer.speed_mps * arrival[step] - at, length);
      if (std::abs(between) > kBesideM) continue;
      const double there =
          racer.center_offset_m +
          (racer.follows_line ? path.OffsetAt(at) - path.OffsetAt(racer.s)
                              : 0.0);
      if (racer.center_offset_m > view.offset_m) {
        *highest = std::min(*highest, there - kBesideRoomM);
      } else {
        *lowest = std::max(*lowest, there + kBesideRoomM);
      }
    }
  };

  constexpr double kStep = ThreadPath::kStepM;
  double from = view.offset_m;
  double heading = Clamp(view.slope, -0.5, 0.5);
  ThreadPath& thread = plan->thread;
  bool kept = false;
  if (view.thread_kept.count != 0) {
    const ThreadPath& old = view.thread_kept;
    const double done = WrapSigned(view.s - old.s, length);
    const double left =
        kStep * static_cast<double>(old.count - 1) - done;
    const double on_path = ThreadOffsetAt(old, path, view.s);
    if (done >= 0.0 && left > 0.0 &&
        std::abs(on_path - view.offset_m) <
            (any_driving ? kDrivingOffM : kThreadOffM)) {
      from = on_path;
      heading = Clamp(
          (ThreadOffsetAt(old, path, view.s + kStep) - on_path) / kStep, -0.5,
          0.5);
      kept = left >= (returning ? 0.4 * last
                                : std::min(last + 2.0, most_ahead)) &&
             !(view.passing && view.pass_racer > 0.0 &&
               std::abs(view.wanted_lane_m - old.wanted_lane_m) > kOtherLaneM);
      for (double ahead = 0.0; kept && ahead < left; ahead += 0.5 * kStep) {
        kept = ThreadRoom(standing.data(), count, length, view.s + ahead,
                          ThreadOffsetAt(old, path, view.s + ahead)) >= 0.0;
        if (kept && walls != 0) {
          double lowest = -std::numeric_limits<double>::infinity();
          double highest = std::numeric_limits<double>::infinity();
          beside_limits(static_cast<std::size_t>(ahead / kStep), &lowest,
                        &highest);
          const double there = ThreadOffsetAt(old, path, view.s + ahead);
          const double back = 0.3 + 0.08 * ahead;
          kept = there >= std::min(lowest - 0.3, view.offset_m + back) &&
                 there <= std::max(highest + 0.3, view.offset_m - back);
        }
      }
      if (kept) thread = old;
    }
  }
  std::size_t steps =
      std::min(ThreadPath::kMostSteps,
               static_cast<std::size_t>(
                   std::ceil((last + kThreadPastM) / kStep)) + 1);
  const bool passing = view.passing && view.pass_racer > 0.0;
  const double away_cost =
      kAwayCost * (passing ? 1.0 + 5.0 * view.pass_racer : 1.0);
  const double most_away = passing ? 25.0 : 9.0;
  const auto find = [&](double margin) {
    std::array<ThreadStep, ThreadPath::kMostSteps> road{};
    double lowest = from;
    double highest = from;
    for (std::size_t step = 0; step < steps; ++step) {
      const double at = view.s + kStep * static_cast<double>(step);
      const double line = path.OffsetAt(at);
      const LaneBounds bounds =
          view.thread_moving ? path.OpenBoundsAt(at, margin)
                             : path.LaneBoundsAt(at, margin);
      // From outside the lanes he comes back gently.
      const double back = 0.08 * kStep * static_cast<double>(step);
      road[step] = ThreadStep{
          std::min(line + bounds.minimum_offset_m, from + back),
          std::max(line + bounds.maximum_offset_m, from - back),
          line + view.wanted_lane_m};
      if (any_driving && step > 0) {
        road[step - 1].drift = road[step].wanted - road[step - 1].wanted;
      }
      if (walls != 0) {
        double least = -std::numeric_limits<double>::infinity();
        double most = std::numeric_limits<double>::infinity();
        beside_limits(step, &least, &most);
        // Too near already, he makes room gently.
        road[step].low =
            std::max(road[step].low, std::min(least, from + back));
        road[step].high =
            std::min(road[step].high, std::max(most, from - back));
        if (road[step].low > road[step].high) return false;
      }
      lowest = std::min(lowest, road[step].low);
      highest = std::max(highest, road[step].high);
    }
    const std::size_t cells = std::min(
        kMostCells,
        static_cast<std::size_t>((highest - lowest) / kThreadCellM) + 2);
    const auto cell_y = [&](std::size_t cell) {
      return lowest + kThreadCellM * static_cast<double>(cell);
    };

    constexpr float kNever = 1.0e9f;
    static thread_local std::array<std::array<std::int8_t, kMostCells>,
                                   ThreadPath::kMostSteps>
        onward;
    std::array<float, kMostCells> next{};
    std::array<float, kMostCells> here{};
    for (std::size_t step = steps; step-- > 1;) {
      const double at = view.s + kStep * static_cast<double>(step);
      for (std::size_t cell = 0; cell < cells; ++cell) {
        const double y = cell_y(cell);
        here[cell] = kNever;
        onward[step][cell] = 0;
        if (y < road[step].low - 0.5 * kThreadCellM ||
            y > road[step].high + 0.5 * kThreadCellM) {
          continue;
        }
        const double room =
            ThreadRoom(standing.data(), count, length, at, y);
        if (room < 0.0) continue;
        const double lack = Clamp(1.0 - room / kThreadRoomM, 0.0, 1.0);
        const double away = y - road[step].wanted;
        const double own =
            kStep * (kNoRoomCost * lack * lack +
                     away_cost * std::min(most_away, away * away));
        float best = step + 1 == steps ? 0.0f : kNever;
        if (step + 1 < steps) {
          for (int aside = -kMostCellsAside; aside <= kMostCellsAside;
               ++aside) {
            const int to = static_cast<int>(cell) + aside;
            if (to < 0 || to >= static_cast<int>(cells)) continue;
            const double slope =
                (aside * kThreadCellM - road[step].drift) / kStep;
            const float cost = next[static_cast<std::size_t>(to)] +
                               static_cast<float>(kSlopeCost * kStep * slope *
                                                  slope);
            if (cost < best) {
              best = cost;
              onward[step][cell] = static_cast<std::int8_t>(aside);
            }
          }
        }
        if (best < kNever) here[cell] = best + static_cast<float>(own);
      }
      next = here;
    }
    // From where the car is, whichever way it points.
    float best = kNever;
    std::size_t cell = 0;
    for (std::size_t to = 0; to < cells; ++to) {
      const double slope = (cell_y(to) - from) / kStep;
      if (std::abs(slope) > 0.6 || next[to] >= kNever) continue;
      const double turn = slope - heading;
      const double off_line = slope - road[0].drift / kStep;
      const float cost =
          next[to] + static_cast<float>(kStep * (kSlopeCost * off_line *
                                                     off_line +
                                                 kTurnCost * turn * turn));
      if (cost < best) {
        best = cost;
        cell = to;
      }
    }
    if (best >= kNever) return false;

    thread.s = view.s;
    thread.count = steps;
    thread.wanted_lane_m = view.wanted_lane_m;
    thread.by_line = any_driving;
    thread.offset_m[0] = from;
    for (std::size_t step = 1; step < steps; ++step) {
      thread.offset_m[step] = cell_y(cell);
      cell = static_cast<std::size_t>(static_cast<int>(cell) +
                                      onward[step][cell]);
    }
    Straighten(path, view, road.data(), standing.data(), count, length, from,
               heading, any_driving, &thread);
    for (std::size_t step = 1; step < steps; ++step) {
      if (ThreadRoom(standing.data(), count, length,
                     view.s + kStep * static_cast<double>(step),
                     thread.offset_m[step]) < 0.0) {
        thread.count = 0;
        return false;
      }
    }
    return true;
  };
  if (!kept) {
    const auto sharpest = [&]() {
      double most = 0.0;
      for (std::size_t step = 2; step + 2 < thread.count; ++step) {
        most = std::max(most, std::abs(ThreadCurvature(path, thread, step)));
      }
      return most;
    };
    const bool found = find(view.edge_margin_m);
    const double sharp =
        found ? sharpest() : std::numeric_limits<double>::infinity();
    if (sharp > kThreadSharpest) {
      const ThreadPath usual = thread;
      const bool closer = view.edge_margin_m > kThreadEdgeM &&
                          find(kThreadEdgeM) && sharpest() < sharp;
      if (!closer) thread = usual;
      if (!closer && !found) {
        thread.count = 0;
        return false;
      }
    }
  }

  // As fast as it bends and as the room allows.
  double cap = std::numeric_limits<double>::infinity();
  double need = 0.0;
  steps = thread.count;
  const double done = WrapSigned(view.s - thread.s, length);
  // On the way back his plan for the racing line is limit enough.
  for (std::size_t step = 1; step < steps && !returning; ++step) {
    const double ahead = kStep * static_cast<double>(step) - done;
    if (ahead < 0.5 * kStep) continue;
    const double at = view.s + ahead;
    double fastest = std::numeric_limits<double>::infinity();
    if (step >= 2 && step + 2 < steps) {
      double curvature = 0.0;
      double accel = kThreadAccelMps2;
      if (any_driving) {
        // The racing line's own bend, which his plan already slows him for, and
        // what the path adds to it.
        // A kink in the line that his plan takes no notice of is no bend.
        const double station = view.s + ahead;
        const double line = std::max(1.0, path.PaceVCapAt(station));
        const double most = kLineAccelMps2 / (line * line);
        const double bend = Clamp(path.CurvatureAt(station), -most, most);
        const auto beside = [&](std::size_t index) {
          return thread.offset_m[index] -
                 path.OffsetAt(thread.s + kStep * static_cast<double>(index));
        };
        // Over as much road as he covers in a moment: a bump shorter than that
        // is not a bend to the car.
        const std::size_t span = std::min(
            {std::max<std::size_t>(
                 2, static_cast<std::size_t>(kBumpSec * speed / kStep)),
             step, steps - 1 - step});
        const double apart = kStep * static_cast<double>(span);
        const double added = (beside(step - span) - 2.0 * beside(step) +
                              beside(step + span)) /
                             (apart * apart);
        curvature = bend + added;
        if (std::abs(curvature) <= std::abs(bend) + kSameBend ||
            ahead < kTooLateSec * view.speed_mps) {
          curvature = 0.0;
        }
        accel = Clamp(line * line * std::abs(bend), accel, kLineAccelMps2);
      } else {
        curvature = ThreadCurvature(path, thread, step);
      }
      if (curvature != 0.0) {
        fastest = std::sqrt(accel * view.grip /
                            std::max(1e-4, std::abs(curvature)));
      }
    }
    double along = 0.0;
    const double room = ThreadRoom(standing.data(), count, length, at,
                                   thread.offset_m[step], &along);
    if (std::isfinite(room)) {
      // As above: with room to spare a parked car is no reason to slow down.
      const double share = Clamp(room / kThreadEasyM, 0.0, 1.0);
      const double ease = Clamp(view.pass_ease, 0.0, 1.0);
      const double theirs =
          view.thread_driving && along >= kCreepMps ? along + kDrivingEasyMps
                                                    : 0.0;
      fastest = std::min(fastest,
                         theirs + kSqueezeMps +
                             kEasyMps * share /
                                 std::max(0.02, 1.0 - ease * share));
    }
    if (!std::isfinite(fastest)) continue;
    fastest = std::max(fastest, kRollingMps);
    cap = std::min(cap, std::sqrt(fastest * fastest + 2.0 * kBrakeMps2 * ahead));
    const double over = view.speed_mps * view.speed_mps - fastest * fastest;
    need = std::max(need, over / (2.0 * ahead));
  }
  plan->active = true;
  plan->blocked = false;
  plan->thread_by_line = any_driving;
  plan->speed_cap_mps = cap;
  plan->brake_decel_mps2 = need > 0.5 * kBrakeMps2 ? need : 0.0;
  plan->lane_m =
      ThreadOffsetAt(thread, path, view.s) - path.OffsetAt(view.s);
  return true;
}

// It does not fit at this speed. Before stopping for it, see whether it fits at
// a lower one: with more time a car gets further across the road.
ObjectPlan EasedOff(const PlannedPath& path, const ObjectView& view,
                    const RoadObject* objects, std::size_t object_count,
                    const TrafficObservation* racers, std::size_t racer_count,
                    const ObjectPlan& plan) {
  const double now = std::max(kCrawlMps, view.speed_mps);
  const double rolling = std::max(kRollingMps, view.speed_mps);
  const double look_m = rolling * LookSec(rolling);
  for (const double share : kEaseOff) {
    const double speed = std::max(kCrawlMps, share * now);
    ObjectView slower = view;
    slower.speed_mps = speed;
    slower.lag_m = view.lag_m * (speed / now) * (speed / now);
    ObjectPlan eased = PlanAtSpeed(path, slower, kCrawlMps, look_m, objects,
                                   object_count, racers, racer_count);
    if (!eased.blocked) {
      // It reckons with that speed all the way, so get down to it at once.
      eased.speed_cap_mps = std::min(eased.speed_cap_mps, speed);
      eased.brake_decel_mps2 =
          std::max(eased.brake_decel_mps2, plan.brake_decel_mps2);
      eased.active = true;
      return eased;
    }
    if (speed <= kCrawlMps) break;
  }
  return plan;
}

}  // namespace

double ThreadOffsetAt(const ThreadPath& thread, const PlannedPath& path,
                      double s) {
  if (thread.count == 0) return path.OffsetAt(s);
  const double along =
      WrapSigned(s - thread.s, WrapLengthM(path)) / ThreadPath::kStepM;
  if (!(along > 0.0)) {
    return thread.offset_m[0] +
           std::max(-1.0, along) * (thread.offset_m[1] - thread.offset_m[0]);
  }
  const std::size_t end = thread.count - 1;
  if (along >= static_cast<double>(end)) {
    const double last =
        thread.s + ThreadPath::kStepM * static_cast<double>(end);
    return thread.offset_m[end] - path.OffsetAt(last) + path.OffsetAt(s);
  }
  const std::size_t step = static_cast<std::size_t>(along);
  const double share = along - static_cast<double>(step);
  return thread.offset_m[step] +
         share * (thread.offset_m[step + 1] - thread.offset_m[step]);
}

ObjectPlan PlanRoundObjects(const PlannedPath& path, const ObjectView& view,
                            const RoadObject* objects,
                            std::size_t object_count,
                            const TrafficObservation* racers,
                            std::size_t racer_count) {
  ObjectPlan plan = PlanAtSpeed(path, view, kRollingMps, 0.0, objects,
                                object_count, racers, racer_count);
  if (view.thread &&
      (plan.standing_only || (plan.weaving && !plan.blocked) ||
       (view.thread_moving && plan.slow_only) ||
       (view.thread_driving && plan.driving && plan.active) ||
       view.thread_kept.count != 0)) {
    ObjectPlan way = plan;
    if (Thread(path, view, objects, object_count, racers, racer_count, &way)) {
      // Once on such a path he stays on it to the end.
      if (view.thread_last == 0 || !view.ease_off ||
          (view.thread_driving && (plan.driving || way.thread_by_line)) ||
          (plan.weaving && view.thread_last < 2)) {
        return way;
      }
      const ObjectPlan lane =
          plan.standing_only ? EasedOff(path, view, objects, object_count,
                                        racers, racer_count, plan)
                             : plan;
      // Cars parked along a street had whole fields weave past them at 36 m/s
      // where one lane past them all was as good (The Tunnel, 2026-12-27). One
      // who is on his way through does not turn back for a trifle.
      const double worth = view.thread_kept.count != 0 ? 1.1 : 1.0;
      return lane.blocked || worth * way.speed_cap_mps >= lane.speed_cap_mps
                 ? way
                 : lane;
    }
  }
  if (!view.ease_off || !plan.standing_only) return plan;
  return EasedOff(path, view, objects, object_count, racers, racer_count, plan);
}

namespace {

// Looks closer together than this say too little about speed.
constexpr double kShortestSec = 0.045;
constexpr double kLongestSec = 0.6;
constexpr double kForgetSec = 0.6;
constexpr double kSmoothSec = 0.15;
constexpr double kFastestMps = 110.0;
constexpr double kStillMps = 0.4;
// Vehicles further from the road's centre than this do not matter.
constexpr double kNearM = 28.0;
// Another road above or below.
constexpr double kStoreyM = 3.5;
// Stretches of the course this far apart along it are different passes.
constexpr double kOtherPassM = 60.0;

}  // namespace

bool ReadVehicle(const std::uint8_t* bytes, VehicleReading* reading) {
  std::uint32_t number = 0;
  std::memcpy(&number, bytes + 0x9c, sizeof(number));
  if ((number & 0x3e0000u) != 0x40000u || bytes[0x30] != 2u) return false;
  float heading[3];
  float place[3];
  std::int16_t blocks[2];  // Of 32 m, added to the place.
  std::memcpy(heading, bytes + 0x50, sizeof(heading));
  std::memcpy(place, bytes + 0x70, sizeof(place));
  std::memcpy(blocks, bytes + 0x7c, sizeof(blocks));
  const double size = std::sqrt(static_cast<double>(heading[0]) * heading[0] +
                                static_cast<double>(heading[1]) * heading[1] +
                                static_cast<double>(heading[2]) * heading[2]);
  if (!(std::abs(size - 1.0) < 0.05)) return false;
  reading->x = place[0] + 32.0 * blocks[0];
  reading->y = place[1] + 32.0 * blocks[1];
  reading->z = place[2];
  reading->heading_x = heading[0];
  reading->heading_y = heading[1];
  return std::isfinite(reading->x) && std::isfinite(reading->y) &&
         std::isfinite(reading->z) &&
         std::abs(reading->x) + std::abs(reading->y) > 1.0;
}

void ReadVehicleSize(const float* corners, VehicleReading* reading) {
  const double width = std::max(-corners[0], corners[4]);
  const double length = std::max(-corners[1], corners[5]);
  if (width > 0.2 && width < 4.0 && length > 0.5 && length < 15.0) {
    reading->half_width_m = width;
    reading->half_length_m = length;
  }
}

std::int64_t SquareOf(double x, double y, int dx = 0, int dy = 0) {
  const auto column = static_cast<std::int64_t>(std::floor(x / kNearM)) + dx;
  const auto row = static_cast<std::int64_t>(std::floor(y / kNearM)) + dy;
  return column * 1000003 + row;
}

void RoadUsers::SetPath(const PlannedPath* path) {
  if (path == path_) return;
  path_ = path;
  users_ = {};
  squares_.clear();
  if (path_ == nullptr) return;
  const auto& samples = path_->centerline().samples;
  for (std::size_t index = 0; index < samples.size(); ++index) {
    squares_[SquareOf(samples[index].x, samples[index].y)].push_back(
        static_cast<int>(index));
  }
  near_.reserve(512);
}

bool RoadUsers::Place(User* user, const VehicleReading& reading) {
  user->places = 0;
  const auto& samples = path_->centerline().samples;
  const int total = static_cast<int>(samples.size());
  if (total < 3) return false;
  const auto distance_to = [&](int index) {
    const auto& sample = samples[static_cast<std::size_t>(index)];
    return std::hypot(sample.x - reading.x, sample.y - reading.y);
  };
  near_.clear();
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      const auto square = squares_.find(SquareOf(reading.x, reading.y, dx, dy));
      if (square == squares_.end()) continue;
      for (const int index : square->second) {
        if (std::abs(samples[static_cast<std::size_t>(index)].z - reading.z) <=
                kStoreyM &&
            distance_to(index) <= kNearM) {
          near_.push_back(index);
        }
      }
    }
  }
  if (near_.empty()) return false;
  std::sort(near_.begin(), near_.end());
  const double spacing = std::max(0.1, path_->centerline().ds);
  const int apart = std::max(2, static_cast<int>(kOtherPassM / spacing));
  // The nearest sample of each separate stretch of the course that passes here.
  std::array<int, 8> stretches{};
  std::size_t count = 0;
  int last = 0;
  for (std::size_t index = 0; index < near_.size(); ++index) {
    if (index == 0 || near_[index] - last > apart) {
      if (count == stretches.size()) break;
      stretches[count++] = near_[index];
    } else if (distance_to(near_[index]) < distance_to(stretches[count - 1])) {
      stretches[count - 1] = near_[index];
    }
    last = near_[index];
  }
  if (count > 1 && path_->centerline().closed &&
      near_.front() + total - near_.back() <= apart) {
    // One stretch, across the start line.
    if (distance_to(stretches[count - 1]) < distance_to(stretches[0])) {
      stretches[0] = stretches[count - 1];
    }
    --count;
  }
  std::sort(stretches.begin(), stretches.begin() + count,
            [&](int a, int b) { return distance_to(a) < distance_to(b); });
  const double size = std::hypot(reading.heading_x, reading.heading_y);
  const double half_length = Clamp(reading.half_length_m, 0.5, 12.0);
  const double half_width = Clamp(reading.half_width_m, 0.3, 3.0);
  for (std::size_t index = 0; index < count && user->places < kMostPlaces;
       ++index) {
    const PathProjection projection = path_->Project(
        Vec2{reading.x, reading.y}, stretches[index] * spacing, 6);
    if (!std::isfinite(projection.s) || !std::isfinite(projection.e)) continue;
    const PlannedPathSample at = path_->SampleAt(projection.s);
    // The road may climb: a car under a bridge is as high as the foot of the
    // ramp up to it, but not as high as the road right above it.
    if (std::abs(at.z - reading.z) > kStoreyM) continue;
    const Vec2 tangent = path_->TangentAt(projection.s);
    RoadObject& object = user->at[user->places++];
    object.s = projection.s;
    object.offset_m = projection.e + at.n;
    object.along_mps = user->vx * tangent.x + user->vy * tangent.y;
    object.lateral_mps = user->vx * at.n_x + user->vy * at.n_y;
    const double with =
        size > 0.1 ? std::min(1.0, std::abs(reading.heading_x * tangent.x +
                                            reading.heading_y * tangent.y) /
                                       size)
                   : 1.0;
    const double across = std::sqrt(std::max(0.0, 1.0 - with * with));
    object.half_length_m = with * half_length + across * half_width;
    object.half_width_m = across * half_length + with * half_width;
  }
  return user->places > 0;
}

void RoadUsers::See(const VehicleReading& reading, double now_sec) {
  if (path_ == nullptr || reading.id == 0 || !std::isfinite(reading.x) ||
      !std::isfinite(reading.y) || !std::isfinite(reading.z)) {
    return;
  }
  User* user = nullptr;
  User* spare = nullptr;
  for (User& other : users_) {
    if (other.id == reading.id) {
      user = &other;
      break;
    }
    if (spare == nullptr &&
        (other.id == 0 || now_sec - other.t > kForgetSec)) {
      spare = &other;
    }
  }
  if (user != nullptr && now_sec - user->t > kLongestSec) {
    const std::uint64_t id = user->id;
    *user = User{};
    user->id = id;
  }
  if (user == nullptr) {
    if (spare == nullptr) return;
    User fresh;
    fresh.id = reading.id;
    fresh.t = now_sec;
    fresh.x = reading.x;
    fresh.y = reading.y;
    if (!Place(&fresh, reading)) return;  // Not one of ours: no seat for it.
    *spare = fresh;
    return;
  }
  const double dt = now_sec - user->t;
  if (user->t > 0.0 && dt < kShortestSec) return;
  if (user->t > 0.0) {
    const double vx = (reading.x - user->x) / dt;
    const double vy = (reading.y - user->y) / dt;
    if (std::hypot(vx, vy) > kFastestMps) {
      user->moving_known = false;  // The game put it somewhere else.
      user->vx = user->vy = 0.0;
    } else {
      const double alpha =
          user->moving_known ? 1.0 - std::exp(-dt / kSmoothSec) : 1.0;
      user->vx += alpha * (vx - user->vx);
      user->vy += alpha * (vy - user->vy);
      user->moving_known = true;
    }
    if (std::hypot(vx, vy) < 0.02) user->vx = user->vy = 0.0;
  }
  user->t = now_sec;
  user->x = reading.x;
  user->y = reading.y;
  if (!Place(user, reading)) *user = User{};
}

void RoadUsers::Forget(std::uint64_t id) {
  if (id == 0) return;
  for (User& user : users_) {
    if (user.id == id) user = User{};
  }
}

std::size_t RoadUsers::Objects(double now_sec, RoadObject* out,
                               std::size_t most) const {
  std::size_t count = 0;
  if (path_ == nullptr || out == nullptr) return 0;
  for (const User& user : users_) {
    if (count >= most) break;
    const double age = now_sec - user.t;
    if (user.id == 0 || age > kForgetSec) continue;
    for (std::size_t place = 0; place < user.places && count < most; ++place) {
      RoadObject object = user.at[place];
      if (std::hypot(object.along_mps, object.lateral_mps) < kStillMps) {
        object.along_mps = object.lateral_mps = 0.0;
      }
      object.s += object.along_mps * std::max(0.0, age);
      if (path_->centerline().closed) {
        object.s = Wrap(object.s, path_->centerline().length);
      }
      object.offset_m += object.lateral_mps * std::max(0.0, age);
      out[count++] = object;
    }
  }
  return count;
}

std::size_t RoadUsers::size() const {
  std::size_t count = 0;
  for (const User& user : users_) count += user.id != 0;
  return count;
}

}  // namespace race_ai::core
