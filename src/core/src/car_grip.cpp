#include "race_ai/core/car_grip.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "race_ai/core/json.hpp"

namespace race_ai::core {
namespace {

// Planned sideways load, m/s2, that makes a bend a corner, and that ends it.
constexpr double kCornerLoad = 12.0;
constexpr double kCornerOverLoad = 7.0;
constexpr double kAfterCornerSec = 1.0;
constexpr double kMinimumSpeedMps = 12.0;
// A car further off its lane than this is already in trouble.
constexpr double kOnLaneM = 2.5;
constexpr double kSlideM = 3.5;
// Share of the planned load that counts as having tried the limit.
constexpr double kAtLimit = 0.92;
// Sliding at a lower share than this has some other cause.
constexpr double kSlideLoad = 0.60;
// Faster than planned by more than this, and it was the braking.
constexpr double kOverspeedMps = 3.0;

// One slide undoes 24 clean corners, so a model settles where it slides in
// about one in twenty-five of the corners it takes at the limit. Raced logs had
// one in ten to one in twenty.
constexpr double kSlideLoss = 0.03;
constexpr double kHeldShare = 1.0 / 24.0;
// The first corners say more than the later ones, both ways.
constexpr double kFirstSlideLoss = 0.06;
constexpr double kLearnedCorners = 20.0;
// Corners elsewhere that count as much as the catalog, and the most one other
// course counts for.
constexpr double kCarryDoubt = 10.0;
constexpr double kCarryMost = 60.0;
// Before the first slide the limit may be far away, and the longer none comes
// the further it must be.
constexpr double kClimbGain = 0.004;
constexpr double kClimbGainPerCorner = 0.0004;
constexpr double kClimbGainMax = 0.015;
constexpr double kFirstSlideLossMax = 0.10;

// Wet entries share the book under the course's name with this behind it.
constexpr std::string_view kWetMark = "#wet";

bool IsWet(std::string_view course) {
  return course.size() >= kWetMark.size() &&
         course.substr(course.size() - kWetMark.size()) == kWetMark;
}

std::string WetName(std::string_view course) {
  return std::string(course) + std::string(kWetMark);
}

double Limit(double grip) {
  return std::min(CarGripBook::kMaximum, std::max(CarGripBook::kMinimum, grip));
}

}  // namespace

GripEvent GripWatch::Observe(const GripWatchInput& input) {
  if (!std::isfinite(input.speed_mps) || !std::isfinite(input.curvature) ||
      !std::isfinite(input.planned_speed_mps) ||
      !std::isfinite(input.lane_error_m) || !std::isfinite(input.dt_sec) ||
      input.dt_sec < 0.0 || input.dt_sec > 0.5) {
    Reset();
    return GripEvent::kNone;
  }
  const double bend = std::abs(input.curvature);
  const double side = input.curvature < 0.0 ? -1.0 : 1.0;
  const double planned_load =
      input.planned_speed_mps * input.planned_speed_mps * bend;
  const double load = input.speed_mps * input.speed_mps * bend;
  const bool cornering = planned_load >= kCornerLoad;

  GripEvent event = GripEvent::kNone;
  const auto judge = [&] {
    if (active_ && valid_) {
      if (slid_) {
        event = GripEvent::kSlid;
      } else if (planned_load_ > 0.0 && load_ >= kAtLimit * planned_load_) {
        event = GripEvent::kHeld;
      }
    }
    Reset();
  };
  if (active_ && cornering && side != side_) judge();

  if (!active_) {
    if (cornering && input.speed_mps >= kMinimumSpeedMps) {
      active_ = true;
      side_ = side;
      valid_ = input.undisturbed && std::abs(input.lane_error_m) <= kOnLaneM;
    }
    if (!active_) return event;
  }
  if (!input.undisturbed) valid_ = false;
  if (!slid_) {
    if (cornering) {
      load_ = std::max(load_, load);
      planned_load_ = std::max(planned_load_, planned_load);
      excess_mps_ =
          std::max(excess_mps_, input.speed_mps - input.planned_speed_mps);
    }
    // The outside of the corner is where the car goes without grip.
    if (-side_ * input.lane_error_m > kSlideM) {
      slid_ = true;
      if (load_ < kSlideLoad * planned_load_ || excess_mps_ > kOverspeedMps) {
        valid_ = false;
      }
    }
  }
  quiet_sec_ =
      planned_load >= kCornerOverLoad ? 0.0 : quiet_sec_ + input.dt_sec;
  if (quiet_sec_ >= kAfterCornerSec) judge();
  return event;
}

const CarGripBook::Entry* CarGripBook::Find(std::uint32_t model,
                                            std::string_view course) const {
  for (const Entry& entry : entries_) {
    if (entry.model == model && entry.course == course) return &entry;
  }
  return nullptr;
}

double CarGripBook::CatalogGrip(std::uint32_t model) const {
  const auto found = std::lower_bound(
      catalog_.begin(), catalog_.end(), model,
      [](const std::pair<std::uint32_t, double>& item, std::uint32_t key) {
        return item.first < key;
      });
  return found != catalog_.end() && found->first == model ? found->second
                                                          : 0.0;
}

double CarGripBook::MedianCatalogGrip(
    const std::vector<std::uint32_t>& models) const {
  std::vector<double> known;
  for (const std::uint32_t model : models) {
    const double grip = CatalogGrip(model);
    if (grip > 0.0) known.push_back(grip);
  }
  if (known.empty()) return 0.0;
  std::sort(known.begin(), known.end());
  const std::size_t half = known.size() / 2;
  return known.size() % 2 != 0 ? known[half]
                               : 0.5 * (known[half - 1] + known[half]);
}

double CarGripBook::SetCourseReference(
    std::string_view course, const std::vector<std::uint32_t>& models) {
  references_.erase(
      std::remove_if(references_.begin(), references_.end(),
                     [&](const std::pair<std::string, double>& item) {
                       return item.first == course;
                     }),
      references_.end());
  const double median = MedianCatalogGrip(models);
  if (!(median > 0.0)) return 0.0;
  references_.emplace_back(std::string(course), median);
  return median;
}

double CarGripBook::CourseReference(std::string_view course) const {
  for (const auto& item : references_) {
    if (item.first == course) return item.second;
  }
  return 0.0;
}

double CarGripBook::Prior(std::uint32_t model, std::string_view course,
                          double catalog_weight) const {
  const double grip = CatalogGrip(model);
  const double reference = CourseReference(course);
  if (!(grip > 0.0) || !(reference > 0.0)) return 0.0;
  const double weight = std::min(1.0, std::max(0.0, catalog_weight));
  // A share measured among supercars stands for what the car did there, with the
  // plan already raised for the whole field. On an ordinary course the plan is
  // not, so the car's own figure has to carry all of it: worked out from that
  // course's reference instead, a Comet was trusted with 9% less grip there than
  // it had shown over 600 hard corners.
  const auto at = std::lower_bound(
      handling_at_.begin(), handling_at_.end(), model,
      [](const std::pair<std::uint32_t, double>& item, std::uint32_t key) {
        return item.first < key;
      });
  if (at != handling_at_.end() && at->first == model &&
      at->second > reference) {
    return Limit(std::pow(grip / at->second, weight) * Handling(model) *
                 at->second / reference);
  }
  return Limit(std::pow(grip / reference, weight) * Handling(model));
}

bool CarGripBook::CatalogFromJson(std::string_view text) {
  const JsonParseResult parsed = ParseJson(text);
  if (!parsed.ok || !parsed.value.IsObject()) return false;
  const JsonValue* cars = parsed.value.Find("cars");
  if (cars == nullptr || !cars->IsArray()) return false;
  std::vector<std::pair<std::uint32_t, double>> catalog;
  std::vector<std::pair<std::uint32_t, double>> brakes;
  std::vector<std::pair<std::uint32_t, double>> handling;
  std::vector<std::pair<std::uint32_t, double>> handling_at;
  for (const JsonValue& car : cars->AsArray()) {
    if (!car.IsObject() || catalog.size() >= kCapacity) continue;
    const JsonValue* model = car.Find("model");
    const JsonValue* grip = car.Find("grip");
    if (model == nullptr || !model->IsString() || grip == nullptr ||
        !grip->IsNumber() || !std::isfinite(grip->AsNumber()) ||
        grip->AsNumber() < 0.2 || grip->AsNumber() > 5.0) {
      continue;
    }
    const auto id = static_cast<std::uint32_t>(
        std::strtoul(model->AsString().c_str(), nullptr, 16));
    if (id == 0) continue;
    catalog.emplace_back(id, grip->AsNumber());
    if (const JsonValue* brake = car.Find("brake");
        brake != nullptr && brake->IsNumber() &&
        std::isfinite(brake->AsNumber()) && brake->AsNumber() >= 3.0 &&
        brake->AsNumber() <= 60.0) {
      brakes.emplace_back(id, brake->AsNumber());
    }
    if (const JsonValue* share = car.Find("handling");
        share != nullptr && share->IsNumber() &&
        std::isfinite(share->AsNumber()) && share->AsNumber() >= 0.6 &&
        share->AsNumber() <= 1.2) {
      handling.emplace_back(id, share->AsNumber());
      if (const JsonValue* at = car.Find("handlingAt");
          at != nullptr && at->IsNumber() && std::isfinite(at->AsNumber()) &&
          at->AsNumber() >= 0.2 && at->AsNumber() <= 5.0) {
        handling_at.emplace_back(id, at->AsNumber());
      }
    }
  }
  std::sort(brakes.begin(), brakes.end());
  std::sort(handling.begin(), handling.end());
  std::sort(handling_at.begin(), handling_at.end());
  std::sort(catalog.begin(), catalog.end());
  catalog.erase(std::unique(catalog.begin(), catalog.end(),
                            [](const auto& a, const auto& b) {
                              return a.first == b.first;
                            }),
                catalog.end());
  catalog_ = std::move(catalog);
  brakes_ = std::move(brakes);
  handling_ = std::move(handling);
  handling_at_ = std::move(handling_at);
  return true;
}

bool CarGripBook::Measured(std::uint32_t model) const {
  const auto found = std::lower_bound(
      handling_.begin(), handling_.end(), model,
      [](const std::pair<std::uint32_t, double>& item, std::uint32_t key) {
        return item.first < key;
      });
  return found != handling_.end() && found->first == model;
}

double CarGripBook::Handling(std::uint32_t model) const {
  const auto found = std::lower_bound(
      handling_.begin(), handling_.end(), model,
      [](const std::pair<std::uint32_t, double>& item, std::uint32_t key) {
        return item.first < key;
      });
  return found != handling_.end() && found->first == model ? found->second
                                                            : 1.0;
}

double CarGripBook::Carried(std::uint32_t model,
                            std::string_view course, bool wet) const {
  double sum = 0.0;
  double weight = kCarryDoubt;
  for (const Entry& entry : entries_) {
    if (entry.model != model || entry.course == course ||
        IsWet(entry.course) != wet || !(entry.start > 0.0) || !(entry.grip > 0.0)) {
      continue;
    }
    const double corners = std::min(
        kCarryMost, static_cast<double>(entry.held) + entry.slid);
    sum += corners * std::log(entry.grip / entry.start);
    weight += corners;
  }
  return std::exp(sum / weight);
}

double CarGripBook::BrakeScale(std::uint32_t model, double weight) const {
  if (!(weight > 0.0)) return 1.0;
  const auto found = std::lower_bound(
      brakes_.begin(), brakes_.end(), model,
      [](const std::pair<std::uint32_t, double>& item, std::uint32_t key) {
        return item.first < key;
      });
  if (found == brakes_.end() || found->first != model) return 1.0;
  return std::pow(
      std::min(2.0, std::max(0.5, found->second / kOrdinaryBrakingMps2)),
      weight);
}

double CarGripBook::HeldToClimbLimit(double grip, std::uint32_t model,
                                     std::string_view course,
                                     double catalog_weight) const {
  if (!(climb_limit_ > 0.0)) return grip;
  const double prior = Prior(model, course, catalog_weight);
  return prior > 0.0 ? std::min(grip, Limit(prior * climb_limit_)) : grip;
}

double CarGripBook::HeldToLimits(double grip, std::uint32_t model,
                                 std::string_view course,
                                 double catalog_weight) const {
  return RaisedToFloor(HeldToClimbLimit(grip, model, course, catalog_weight),
                       model, course, catalog_weight);
}

double CarGripBook::RaisedToFloor(double grip, std::uint32_t model,
                                  std::string_view course,
                                  double catalog_weight) const {
  if (!(floor_ > 0.0)) return grip;
  const double prior = Prior(model, course, catalog_weight);
  if (!(prior > 0.0)) return grip;
  const double floor = Measured(model) ? floor_ : floor_ * kFloorUnmeasured;
  return std::max(grip, Limit(prior * floor));
}

double CarGripBook::Grip(std::uint32_t model, std::string_view course,
                         double catalog_weight) const {
  if (model == 0) return 1.0;
  if (const Entry* entry = Find(model, course)) {
    return HeldToLimits(entry->grip, model, course, catalog_weight);
  }
  // The game's figure, less what the model fell short of it on other roads.
  const double prior = Prior(model, course, catalog_weight);
  if (prior > 0.0) {
    return HeldToLimits(Limit(prior * Carried(model, course)), model, course,
                        catalog_weight);
  }
  double sum = 0.0;
  double weight = 0.0;
  for (const Entry& entry : entries_) {
    if (entry.model != model || IsWet(entry.course)) continue;
    // Courses it has raced more say more, up to a point.
    const double events =
        std::min(100.0, static_cast<double>(entry.held) + entry.slid);
    sum += events * entry.grip;
    weight += events;
  }
  return weight > 0.0 ? Limit(sum / weight) : 1.0;
}

double CarGripBook::WetStart(double dry_grip) {
  if (!std::isfinite(dry_grip)) return 1.0;
  return dry_grip <= kWetPlain ? dry_grip
                               : kWetPlain + 0.5 * (dry_grip - kWetPlain);
}

double CarGripBook::WetGrip(std::uint32_t model, std::string_view course,
                            double dry_grip) const {
  const double start = WetStart(dry_grip);
  if (model == 0) return start;
  const std::string name = WetName(course);
  const Entry* entry = Find(model, name);
  const double grip =
      entry != nullptr ? entry->grip : start * Carried(model, name, true);
  return std::min(kWetClimb * start, std::max(kWetFloor * start, grip));
}

double CarGripBook::ObserveWet(std::uint32_t model, std::string_view course,
                               GripEvent event, double dry_grip) {
  if (model == 0 || event == GripEvent::kNone || !std::isfinite(dry_grip)) {
    return 0.0;
  }
  const std::string name = WetName(course);
  const double start = WetStart(dry_grip);
  Entry* entry = const_cast<Entry*>(Find(model, name));
  if (entry == nullptr) {
    if (entries_.size() >= kCapacity) return 0.0;
    Entry fresh;
    fresh.model = model;
    fresh.course = name;
    fresh.grip = WetGrip(model, course, dry_grip);
    fresh.start = start;
    fresh.seeded = true;
    entries_.push_back(std::move(fresh));
    entry = &entries_.back();
  }
  entry->grip = std::min(
      kWetClimb * start, std::max(kWetFloor * start, Learn(entry, event)));
  ++revision_;
  return entry->grip;
}

double CarGripBook::Learn(Entry* entry, GripEvent event) {
  const double step = std::max(
      kSlideLoss, kFirstSlideLoss /
                      (1.0 + (static_cast<double>(entry->held) + entry->slid) /
                                 kLearnedCorners));
  if (event == GripEvent::kHeld) {
    const double gain =
        entry->slid > 0
            ? step * kHeldShare
            : std::min(kClimbGainMax,
                       kClimbGain + kClimbGainPerCorner * entry->held);
    ++entry->held;
    return Limit(entry->grip * (1.0 + gain));
  }
  double loss = step;
  if (entry->slid == 0 && !entry->seeded && entry->grip > 1.0) {
    // It climbed past the limit, so go back half of the way.
    loss = std::min(kFirstSlideLossMax,
                    std::max(loss, 0.5 * (1.0 - 1.0 / entry->grip)));
  }
  ++entry->slid;
  return Limit(entry->grip * (1.0 - loss));
}

double CarGripBook::Observe(std::uint32_t model, std::string_view course,
                            GripEvent event, double catalog_weight) {
  if (model == 0 || event == GripEvent::kNone) return 0.0;
  Entry* entry = const_cast<Entry*>(Find(model, course));
  if (entry == nullptr) {
    if (entries_.size() >= kCapacity) return 0.0;
    Entry fresh;
    fresh.model = model;
    fresh.course = std::string(course);
    fresh.grip = Grip(model, course, catalog_weight);
    fresh.start = Prior(model, course, catalog_weight);
    fresh.seeded =
        Prior(model, course, catalog_weight) > 0.0 ||
        std::any_of(entries_.begin(), entries_.end(),
                    [&](const Entry& other) {
                      return other.model == model && !IsWet(other.course);
                    });
    entries_.push_back(std::move(fresh));
    entry = &entries_.back();
  }
  entry->grip = Learn(entry, event);
  if (event == GripEvent::kHeld) {
    entry->grip = HeldToClimbLimit(entry->grip, model, course, catalog_weight);
  }
  // What is remembered stays at the floor too. A driver held there goes on
  // sliding now and then, and a figure that sank all the while would never
  // find its way back up.
  if (floor_ > 0.0) {
    entry->grip = RaisedToFloor(entry->grip, model, course, catalog_weight);
  }
  ++revision_;
  return entry->grip;
}

std::string CarGripBook::ToJson(const std::vector<Entry>& entries) {
  std::string text = "{\n  \"version\": 1,\n  \"cars\": [";
  bool first = true;
  for (const Entry& entry : entries) {
    std::string course;
    for (const char letter : entry.course) {
      if (letter == '"' || letter == '\\') course += '\\';
      if (static_cast<unsigned char>(letter) >= 0x20) course += letter;
    }
    char head[64];
    std::snprintf(head, sizeof(head), "%s\n    {\"model\": \"%08X\", \"course\": \"",
                  first ? "" : ",", entry.model);
    char tail[160];
    std::snprintf(tail, sizeof(tail),
                  "\", \"grip\": %.4f, \"held\": %u, \"slid\": %u, "
                  "\"start\": %.4f, \"seeded\": %s}",
                  entry.grip, entry.held, entry.slid, entry.start,
                  entry.seeded ? "true" : "false");
    text += head;
    text += course;
    text += tail;
    first = false;
  }
  text += "\n  ]\n}\n";
  return text;
}

bool CarGripBook::FromJson(std::string_view text) {
  const JsonParseResult parsed = ParseJson(text);
  if (!parsed.ok || !parsed.value.IsObject()) return false;
  const JsonValue* cars = parsed.value.Find("cars");
  if (cars == nullptr || !cars->IsArray()) return false;
  std::vector<Entry> entries;
  for (const JsonValue& car : cars->AsArray()) {
    if (!car.IsObject() || entries.size() >= kCapacity) continue;
    const JsonValue* model = car.Find("model");
    const JsonValue* course = car.Find("course");
    const JsonValue* grip = car.Find("grip");
    if (model == nullptr || !model->IsString() || course == nullptr ||
        !course->IsString() || grip == nullptr || !grip->IsNumber() ||
        !std::isfinite(grip->AsNumber())) {
      continue;
    }
    Entry entry;
    entry.model = static_cast<std::uint32_t>(
        std::strtoul(model->AsString().c_str(), nullptr, 16));
    if (entry.model == 0) continue;
    entry.course = course->AsString();
    entry.grip = Limit(grip->AsNumber());
    const auto count = [&car](const char* key) {
      const JsonValue* value = car.Find(key);
      return value != nullptr && value->IsNumber() && value->AsNumber() > 0.0
                 ? static_cast<std::uint32_t>(
                       std::min(4.0e9, value->AsNumber()))
                 : 0u;
    };
    entry.held = count("held");
    entry.slid = count("slid");
    if (const JsonValue* start = car.Find("start");
        start != nullptr && start->IsNumber() &&
        std::isfinite(start->AsNumber()) && start->AsNumber() > 0.0) {
      entry.start = Limit(start->AsNumber());
    }
    const JsonValue* seeded = car.Find("seeded");
    entry.seeded = seeded != nullptr && seeded->IsBool() && seeded->AsBool();
    entries.push_back(std::move(entry));
  }
  entries_ = std::move(entries);
  ++revision_;
  return true;
}

}  // namespace race_ai::core
