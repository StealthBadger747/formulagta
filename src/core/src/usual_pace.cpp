#include "race_ai/core/usual_pace.hpp"

#include <algorithm>
#include <cmath>

namespace race_ai::core {
namespace {

constexpr std::size_t kTries = 24;

bool SamePlace(const UsualPace::Place& a, const UsualPace::Place& b) noexcept {
  return a.model == b.model && a.x == b.x && a.y == b.y && a.way == b.way;
}

std::size_t Hash(const UsualPace::Place& place) noexcept {
  std::uint64_t h = place.model;
  h = h * 0x9E3779B97F4A7C15ull + static_cast<std::uint16_t>(place.x);
  h = h * 0x9E3779B97F4A7C15ull + static_cast<std::uint16_t>(place.y);
  h = h * 0x9E3779B97F4A7C15ull + place.way;
  h ^= h >> 32;
  h *= 0xD6E8FEB86659FD93ull;
  h ^= h >> 32;
  return static_cast<std::size_t>(h);
}

}  // namespace

UsualPace::Place* UsualPace::Find(const Place& key, bool make) noexcept {
  std::size_t at = Hash(key) % kPlaces;
  for (std::size_t i = 0; i < kTries; ++i, at = (at + 1) % kPlaces) {
    Place& place = table_[at];
    if (place.passes == 0) {
      if (!make) return nullptr;
      place = key;
      ++used_;
      return &place;
    }
    if (SamePlace(place, key)) return &place;
  }
  return nullptr;
}

void UsualPace::Learn(std::uint16_t* usual_cmps, double speed_mps,
                      int passes) noexcept {
  const double now = speed_mps * 100.0;
  const double usual = *usual_cmps;
  double next = now;
  if (*usual_cmps != 0) {
    const double step = usual * std::max(0.03, 0.5 / (passes + 1.0));
    next = now > usual ? std::min(now, usual + step * kShareBelow)
                       : std::max(now, usual - step * (1.0 - kShareBelow));
  }
  *usual_cmps = static_cast<std::uint16_t>(std::lround(next));
}

double UsualPace::See(std::uint64_t id, std::uint32_t model, double x, double y,
                      double now_sec, double share) noexcept {
  if (id == 0 || !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(now_sec) || !std::isfinite(share) ||
      std::abs(x) > 5.0e5 || std::abs(y) > 5.0e5) {
    return -1.0;
  }
  Car* car = nullptr;
  Car* oldest = &cars_[0];
  for (Car& seat : cars_) {
    if (seat.id == id) {
      car = &seat;
      break;
    }
    if (seat.id == 0 ? oldest->id != 0 : (oldest->id != 0 && seat.t < oldest->t)) {
      oldest = &seat;
    }
  }
  const double dt = car != nullptr ? now_sec - car->t : 0.0;
  if (car != nullptr && dt >= 0.0 && dt < 0.05) return car->limit;
  if (car == nullptr || dt < 0.0 || dt > 2.0) {
    car = car != nullptr ? car : oldest;
    *car = {};
    car->id = id;
    car->t = now_sec;
    car->x = x;
    car->y = y;
    car->settled_sec = now_sec + kSettleSec;
    car->free_sec = now_sec;
    return -1.0;
  }
  const double vx = (x - car->x) / dt;
  const double vy = (y - car->y) / dt;
  const double speed = std::hypot(vx, vy);
  car->in_place_m += speed * dt;
  car->t = now_sec;
  car->x = x;
  car->y = y;
  const double last_limit = car->limit;
  car->limit = -1.0;
  if (speed > 150.0) {  // It was put somewhere else.
    car->settled_sec = now_sec + kSettleSec;
    car->place = {};
    return -1.0;
  }
  if (speed < kMovingMps) {
    car->settled_sec = now_sec + kSettleSec;
    car->place = {};
    return -1.0;
  }
  Place key;
  key.model = model;
  key.x = static_cast<std::int16_t>(std::floor(x / kPlaceM));
  key.y = static_cast<std::int16_t>(std::floor(y / kPlaceM));
  key.way = static_cast<std::uint8_t>(
      std::abs(vx) >= std::abs(vy) ? (vx >= 0.0 ? 0 : 2) : (vy >= 0.0 ? 1 : 3));
  key.passes = 1;
  key.in_cmps = static_cast<std::uint16_t>(speed * 100.0);
  const bool full = share >= 0.999;
  // What a car does that was held a moment ago is not its own pace.
  const bool own_pace = now_sec >= car->settled_sec &&
                        (full || now_sec - car->free_sec > 3.0);
  std::array<Place*, 2> places{};
  bool entered = false;
  for (std::size_t i = 0; i < places.size(); ++i) {
    if (i == 1) key.model = kAnyModel;
    const std::size_t before = used_;
    Place* place = Find(key, own_pace);
    places[i] = place;
    if (place == nullptr) {
      car->place[i] = 0;
      continue;
    }
    const auto number = static_cast<std::uint32_t>(place - table_.data()) + 1;
    if (car->place[i] == number) continue;
    entered = true;
    const bool made = used_ != before;
    if (own_pace && car->taught[i] && car->place[i] != 0) {
      Place& left = table_[car->place[i] - 1];
      Learn(&left.out_cmps, speed, left.passes);
    }
    car->taught[i] = made || (own_pace && (full || place->passes < kEnough));
    car->place[i] = number;
    if (car->taught[i]) {
      if (!made) {
        Learn(&place->in_cmps, speed, place->passes);
        if (place->passes < 255) ++place->passes;
      }
      ++changes_;
    }
  }
  if (entered) car->in_place_m = 0.0;
  if (full) return -1.0;
  const Place* known = nullptr;
  for (const Place* place : places) {
    if (known == nullptr && place != nullptr && place->passes >= kEnough) {
      known = place;
    }
  }
  if (known == nullptr) {
    if (last_limit >= 0.0 && now_sec - car->known_sec < kBridgeSec) {
      car->limit = last_limit;
    }
    return car->limit;
  }
  const double way = std::clamp(car->in_place_m / kPlaceM, 0.0, 1.0);
  const double usual =
      0.01 * (known->out_cmps == 0
                  ? known->in_cmps
                  : known->in_cmps + way * (known->out_cmps - known->in_cmps));
  car->limit = std::max(kLeastMps, share * usual);
  car->known_sec = now_sec;
  if (speed > car->limit * 0.97) car->free_sec = now_sec;
  return car->limit;
}

std::size_t UsualPace::Copy(std::size_t* next, Place* out,
                            std::size_t capacity) const noexcept {
  const std::size_t stop = std::min(kPlaces, *next + 4096);
  std::size_t count = 0;
  while (*next < stop && count < capacity) {
    const Place& place = table_[(*next)++];
    if (place.passes != 0) out[count++] = place;
  }
  return count;
}

void UsualPace::Put(const Place& place) noexcept {
  if (place.passes == 0 || place.way > 3 || place.in_cmps < 100) return;
  Place* mine = Find(place, true);
  if (mine != nullptr) *mine = place;
}

}  // namespace race_ai::core
