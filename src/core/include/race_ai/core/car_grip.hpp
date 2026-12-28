#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace race_ai::core {

// What one corner, taken by one driver on his own, says about his car.
enum class GripEvent : std::uint8_t {
  kNone,
  // Went round at the planned limit and stayed on the line.
  kHeld,
  // Ran wide although the car was not going much faster than planned.
  kSlid,
};

struct GripWatchInput {
  double dt_sec = 0.0;
  double speed_mps = 0.0;
  // Planned speed here, for this car, before mistakes and traffic.
  double planned_speed_mps = 0.0;
  // Racing line curvature here, positive to the left.
  double curvature = 0.0;
  // Distance to the left of the commanded lane.
  double lane_error_m = 0.0;
  // No other car beside or just ahead, no mistake, and up to racing speed.
  bool undisturbed = true;
};

// Follows one driver through each corner and judges it once it is over.
class GripWatch {
 public:
  void Reset() { *this = GripWatch{}; }
  [[nodiscard]] GripEvent Observe(const GripWatchInput& input);

 private:
  bool active_ = false;
  bool valid_ = false;
  bool slid_ = false;
  double side_ = 0.0;
  double load_ = 0.0;
  double planned_load_ = 0.0;
  double excess_mps_ = 0.0;
  double quiet_sec_ = 0.0;
};

// How much grip each car model turned out to have, as a multiple of the grip
// the corner speeds were planned with. A model starts from the game's own
// figure for it (the catalog) against the figure of the cars the course was
// learned with; without both it starts at 1, or on a new course from what it
// managed elsewhere. It gets faster while it holds the line at the limit and
// slower when it slides. Every course keeps its own value, because roads
// differ too.
class CarGripBook {
 public:
  // Low enough for an ordinary car on a course learned with supercars.
  static constexpr double kMinimum = 0.60;
  static constexpr double kMaximum = 1.80;
  static constexpr std::size_t kCapacity = 4096;

  struct Entry {
    std::uint32_t model = 0;
    std::string course;
    double grip = 1.0;
    std::uint32_t held = 0;
    std::uint32_t slid = 0;
    // Started from the model's value on other courses.
    bool seeded = false;
    // What the catalog gave it here when it started; zero if unknown.
    double start = 0.0;
  };

  // catalog_weight scales how far the catalog moves a model from 1: the start
  // is (catalog grip / course reference) ^ catalog_weight.
  [[nodiscard]] double Grip(std::uint32_t model, std::string_view course,
                            double catalog_weight = 1.0) const;
  // Most a car may climb above its catalog start, as a multiple; 0 for no limit.
  // Holding a corner proves little: cars that kept climbing spun a few laps
  // later. A model without a catalog start is not limited.
  void SetClimbLimit(double limit) { climb_limit_ = limit; }
  // Least a car is trusted with, as a multiple of its catalog start; 0 for no
  // limit. Cars run wide in a few awkward bends whatever they are trusted with
  // (6% of corners at 0.88 of the start, 12% at 1.05), so slides alone would
  // take a car down for as long as it races, in every bend of the course. A
  // model without a catalog start is not limited, and one never measured in a
  // race only at kFloorUnmeasured of this, since its start may be wrong. What
  // was learned earlier is kept until the car is next observed.
  static constexpr double kFloorUnmeasured = 0.85;
  void SetFloor(double floor) { floor_ = floor; }
  // Returns the new value, or zero if nothing changed.
  double Observe(std::uint32_t model, std::string_view course, GripEvent event,
                 double catalog_weight = 1.0);
  // Wet roads have a value of their own. What a car earned in the dry says
  // little there: in raced wet laps the cars trusted with 1.0 and more ran wide
  // in half of their corners, those trusted with 0.8 in one of ten. So the
  // start keeps only half of what is above kWetPlain, and the car then learns
  // in the wet as it does in the dry.
  static constexpr double kWetPlain = 0.85;
  static constexpr double kWetFloor = 0.80;
  static constexpr double kWetClimb = 1.10;
  [[nodiscard]] static double WetStart(double dry_grip);
  [[nodiscard]] double WetGrip(std::uint32_t model, std::string_view course,
                               double dry_grip) const;
  double ObserveWet(std::uint32_t model, std::string_view course,
                    GripEvent event, double dry_grip);
  // The start the catalog gives a model on a course, or zero when the model or
  // the course reference is unknown.
  [[nodiscard]] double Prior(std::uint32_t model, std::string_view course,
                             double catalog_weight = 1.0) const;

  // The game's lateral grip figure (g) for each model, from car_catalog.json:
  // {"cars": [{"model": "616D25F4", "grip": 1.409, "brake": 12.9}, ...]}, with
  // the braking figure (m/s2) optional, and "handling", the share of that grip
  // the model showed in recorded races (1 without it). "handlingAt" is the
  // reference grip of the courses that share was measured on, when they were
  // supercar courses. Replaces the catalog; false, and no change, if the text is
  // not one.
  bool CatalogFromJson(std::string_view text);
  [[nodiscard]] std::size_t catalog_size() const { return catalog_.size(); }
  // The game's braking figure (m/s2) for a model against an ordinary car's, to
  // the power `weight`; 1 for a model without one.
  static constexpr double kOrdinaryBrakingMps2 = 15.0;
  [[nodiscard]] double BrakeScale(std::uint32_t model, double weight) const;
  [[nodiscard]] double Handling(std::uint32_t model) const;
  // The share of its catalog start this model reached on other courses. A car
  // that runs wide on one course does so on the next.
  [[nodiscard]] double Carried(std::uint32_t model, std::string_view course,
                               bool wet = false) const;
  // Zero for a model the catalog does not know.
  [[nodiscard]] double CatalogGrip(std::uint32_t model) const;
  // The median catalog grip of these models, or zero when none is known.
  [[nodiscard]] double MedianCatalogGrip(
      const std::vector<std::uint32_t>& models) const;
  // The median catalog grip of the cars a course was learned with, which is
  // what its planned speeds stand for. Returns it, or zero (and forgets the
  // course) when none of them is known.
  double SetCourseReference(std::string_view course,
                            const std::vector<std::uint32_t>& models);
  [[nodiscard]] double CourseReference(std::string_view course) const;
  [[nodiscard]] const std::vector<Entry>& entries() const { return entries_; }
  // Goes up with every change.
  [[nodiscard]] std::uint64_t revision() const { return revision_; }

  [[nodiscard]] static std::string ToJson(const std::vector<Entry>& entries);
  // Replaces the contents. False, and no change, if the text is not a book.
  bool FromJson(std::string_view text);

 private:
  [[nodiscard]] double HeldToClimbLimit(double grip, std::uint32_t model,
                                        std::string_view course,
                                        double catalog_weight) const;
  // The same with the floor: what the drivers plan with.
  [[nodiscard]] double RaisedToFloor(double grip, std::uint32_t model,
                                     std::string_view course,
                                     double catalog_weight) const;
  [[nodiscard]] double HeldToLimits(double grip, std::uint32_t model,
                                    std::string_view course,
                                    double catalog_weight) const;
  [[nodiscard]] const Entry* Find(std::uint32_t model,
                                  std::string_view course) const;
  // The entry's value after this corner, before any limit; counts the corner.
  static double Learn(Entry* entry, GripEvent event);

  std::vector<Entry> entries_;
  std::uint64_t revision_ = 0;
  [[nodiscard]] bool Measured(std::uint32_t model) const;

  double climb_limit_ = 0.0;
  double floor_ = 0.0;
  // Sorted by model.
  std::vector<std::pair<std::uint32_t, double>> catalog_;
  std::vector<std::pair<std::uint32_t, double>> brakes_;
  std::vector<std::pair<std::uint32_t, double>> handling_;
  std::vector<std::pair<std::uint32_t, double>> handling_at_;
  std::vector<std::pair<std::string, double>> references_;
};

}  // namespace race_ai::core
