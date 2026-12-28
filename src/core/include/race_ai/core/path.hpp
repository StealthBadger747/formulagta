#pragma once

#include "race_ai/core/math.hpp"
#include "race_ai/core/speed_profile.hpp"
#include "race_ai/core/track.hpp"

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace race_ai::core {

// A stretch that takes less speed on a wet road than the plan for the whole
// course says: this share of it, from one place to the other.
struct WetPlace {
  double from_m = 0.0;
  double to_m = 0.0;
  double share = 1.0;
};

struct Ramp {
  double start_s = 0.0;
  double end_s = 0.0;
  double from_offset = 0.0;
  double to_offset = 0.0;
};

struct RampValue {
  double offset = 0.0;
  double derivative = 0.0;
};

struct PlannedPathPoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double s = 0.0;
  double n = 0.0;
};

struct PlannedPathSample {
  double s = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double n = 0.0;
  double n_x = 0.0;
  double n_y = 0.0;
};

struct PathProjection {
  double s = 0.0;
  double e = 0.0;
  double x = 0.0;
  double y = 0.0;
  double tangent_x = 0.0;
  double tangent_y = 0.0;
  double tangent_angle = 0.0;
  double distance_m = 0.0;
};

struct LaneBounds {
  double minimum_offset_m = 0.0;
  double maximum_offset_m = 0.0;
};

/**
 * A driver-owned path: baked base offsets plus runtime C1 cosine ramps.
 * Controller targets come from this object, never from another vehicle.
 */
class PlannedPath {
 public:
  PlannedPath(Centerline centerline, std::vector<double> base_offsets = {},
              std::vector<double> base_curvature = {},
              std::optional<SpeedProfile> speed_profile = std::nullopt,
              std::vector<Ramp> ramps = {});

  static RampValue CosineRamp(double s, double start_s, double end_s,
                              double from_offset, double to_offset);

  [[nodiscard]] PlannedPathSample SampleAt(double s) const;
  [[nodiscard]] double OffsetAt(double s) const;
  [[nodiscard]] double CurvatureAt(double s) const;
  [[nodiscard]] double VCapAt(double s) const;
  // Optional second speed plan. GripVCapAt falls back to VCapAt without one.
  void SetGripSpeedCap(std::vector<double> v_cap);
  [[nodiscard]] double GripVCapAt(double s) const;
  // Optional faster speed plan for skilled drivers, with the same fallback.
  void SetPaceSpeedCap(std::vector<double> v_cap);
  [[nodiscard]] double PaceVCapAt(double s) const;
  // The pace plan for a driver with the road to itself. The pace plan if unset.
  void SetClearSpeedCap(std::vector<double> v_cap);
  [[nodiscard]] double ClearVCapAt(double s) const;
  // Optional slower speed plan for timid drivers, with the same fallback.
  void SetCautiousSpeedCap(std::vector<double> v_cap);
  [[nodiscard]] double CautiousVCapAt(double s) const;
  // The road's height, climb per metre travelled, and how sharply that climb
  // changes (below zero over a crest), smoothed over a car's length or two.
  [[nodiscard]] double RoadHeightAt(double s) const;
  [[nodiscard]] double RoadGradeAt(double s) const;
  [[nodiscard]] double VerticalCurvatureAt(double s) const;
  // Learned from watching a race, so nobody has checked its edges.
  void SetLearned(bool learned) { learned_ = learned; }
  [[nodiscard]] bool learned() const { return learned_; }

  // The course has gaps between solid things, hardly wider than a car, that the
  // field takes in single file (LearnedTrack).
  void SetSingleFileGaps(bool gaps) { single_file_gaps_ = gaps; }

  // Least room to the road's edge for a car off its line here (LearnedTrack);
  // zero for the setting's.
  void SetEdgeMargin(double margin_m) { edge_margin_m_ = margin_m; }
  [[nodiscard]] double edge_margin_m() const { return edge_margin_m_; }

  // Extra speed on the last difficulty level, in percent (LearnedTrack).
  void SetSpeedHelp(double any,
                    std::vector<std::pair<std::uint32_t, double>> cars) {
    speed_help_any_ = any;
    speed_help_cars_ = std::move(cars);
  }
  // For this car model here, or below zero when this course has none of its own.
  [[nodiscard]] double SpeedHelpFor(std::uint32_t model) const noexcept {
    for (const auto& [car, percent] : speed_help_cars_) {
      if (car == model) return percent;
    }
    return speed_help_any_;
  }

  // Places known to catch cars out in the wet (LearnedTrack).
  void SetWetPlaces(std::vector<WetPlace> places) {
    wet_places_ = std::move(places);
  }
  // Share of the wet plan's speed to use here, 1 away from those places. It
  // comes in and goes out over 40 m.
  [[nodiscard]] double WetPlaceShareAt(double s) const;

  // How hard this course's cars are expected to brake against ordinary ones.
  void SetBrakeScale(double scale) { brake_scale_ = scale; }
  [[nodiscard]] double brake_scale() const { return brake_scale_; }
  [[nodiscard]] bool single_file_gaps() const { return single_file_gaps_; }
  [[nodiscard]] PlannedPathPoint PointAt(double s) const;
  // Additional lateral offset range, relative to this path's baked offset,
  // that remains inside the centerline corridor after reserving margin_m for
  // the vehicle and a safety edge margin.
  [[nodiscard]] LaneBounds LaneBoundsAt(double s,
                                        double margin_m = 1.5) const;
  // The same with the open junction beside the road (CenterlineSample).
  [[nodiscard]] LaneBounds OpenBoundsAt(double s, double margin_m) const;
  [[nodiscard]] Vec2 TangentAt(double s,
                               std::optional<double> span_m = std::nullopt) const;
  [[nodiscard]] PathProjection Project(const Vec2& position,
                                       std::optional<double> hint_s = std::nullopt,
                                       int window_samples = 24) const;
  // Anywhere on the course. Where it uses the same street both ways, the pass
  // that goes the way the car points. A heading of zero means it is not known.
  [[nodiscard]] PathProjection ProjectAnywhere(const Vec2& position,
                                               const Vec2& heading) const;

  [[nodiscard]] const Centerline& centerline() const { return centerline_; }

 private:
  struct IndexSample {
    int low = 0;
    int high = 0;
    double fraction = 0.0;
  };

  [[nodiscard]] IndexSample IndexAt(double s) const;

  Centerline centerline_;
  std::vector<double> base_offsets_;
  std::vector<double> base_curvature_;
  std::optional<SpeedProfile> speed_profile_;
  std::vector<double> grip_v_cap_;
  std::vector<double> pace_v_cap_;
  std::vector<double> clear_v_cap_;
  std::vector<double> cautious_v_cap_;
  std::vector<double> road_height_;
  std::vector<double> road_grade_;
  std::vector<double> vertical_curvature_;
  bool learned_ = false;
  bool single_file_gaps_ = false;
  double edge_margin_m_ = 0.0;
  double brake_scale_ = 1.0;
  double speed_help_any_ = -1.0;
  std::vector<std::pair<std::uint32_t, double>> speed_help_cars_;
  std::vector<WetPlace> wet_places_;
  std::vector<Ramp> ramps_;
};

}  // namespace race_ai::core
