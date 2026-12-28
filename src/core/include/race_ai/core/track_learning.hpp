#pragma once

#include "race_ai/core/json.hpp"
#include "race_ai/core/math.hpp"
#include "race_ai/core/path.hpp"
#include "race_ai/core/physics_level.hpp"
#include "race_ai/core/track.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace race_ai::core {

// Shape of the racing line and speed plans baked from a centerline. The
// defaults are the values tuned at Gellhorn.
struct PathBakeOptions {
  double vehicle_half_width_m = 1.0;
  double edge_margin_m = 0.5;
  double grip_mu = 2.2;
  double brake_decel_mps2 = 14.0;
  double drive_accel_mps2 = 6.0;
  double top_speed_mps = 58.0;
  // Second speed plan, from cornering and braking the same cars demonstrated in
  // recorded races with catch-up disabled. Grip rises with speed, and cars
  // brake nearly as hard while turning.
  double grip_lateral_base_mps2 = 14.6;
  double grip_lateral_v2_per_m = 0.0062;
  double grip_lateral_max_mps2 = 27.5;
  double grip_brake_decel_mps2 = 12.0;
  double grip_trail_brake_floor = 0.8;
  // Third speed plan: the original one with a higher ceiling, slightly faster
  // corners and harder planned braking.
  double pace_top_speed_mps = 75.0;
  double pace_corner_speed_scale = 1.03;
  double pace_brake_decel_mps2 = 17.5;
  // Least share of that braking the pace plan keeps while cornering. The game's
  // tyres brake as hard in a bend as on a straight (raced, up to 16 m/s2).
  double pace_trail_brake_floor = 0.0;
  // Learned courses: the pace plan's grip and braking follow the cars that race
  // there. They are multiplied by
  //   pace_field_gain * field_grip_g / kOrdinaryFieldGripG
  // where field_grip_g is the median catalog grip of the course's cars. A gain
  // or a grip of 0 leaves the plan alone.
  double pace_field_gain = 0.0;
  // Grip and braking of the clear-road plan, times the pace plan's. Alone every
  // car laps faster with a bolder plan than is safe in company. 0 leaves it out.
  // Learned courses hold it to kClearPlanCeiling times the ordinary cars' plan,
  // which supercars already have: beyond it they gain nothing and spin alone.
  double pace_clear_gain = 0.0;
  // Learned courses: how much of the weight lost over a crest the pace plan
  // counts, in bends only. 0 to 1.
  double crest_bend_share = 0.0;
  double field_grip_g = 0.0;
  // Cornering speed at each centerline sample as a multiple of the pace plan's,
  // or empty: what each corner proved to take when practised.
  // The clear-road plan uses it in place of its extra grip. The pace plan, used
  // in company, takes all of what lies below 1 and this share of the rest.
  std::vector<double> corner_pace;
  double corner_pace_company = 0.0;
  // Paces of the plan in company in place of those, one per sample, or empty.
  std::vector<double> company_pace;
  // Use the one stored in a course file, when it has one.
  bool use_corner_pace = false;
  // Average the line's bend over this far to each side before the pace and clear
  // plans read it, or 0. A kink of a few metres in the line is not a corner: a car
  // takes longer than that to turn in.
  double bend_average_m = 0.0;
  // Fourth speed plan: a timid driver's. The same straights, but corners taken
  // well below the grip there is, and gentle, early braking for them.
  double cautious_corner_speed_scale = 0.75;
  double cautious_brake_decel_mps2 = 8.0;
  // Above 0, that plan is the pace plan itself with every corner taken at this
  // share of its speed and braked for with this share of its braking. It then
  // loses about the same everywhere, however hard a corner was practised.
  double easy_corner_share = 0.0;
  double easy_brake_share = 0.6;
  // Optional ceiling on every speed plan, one value per centerline sample.
  std::vector<double> speed_limit_mps;
  // Least speed at each sample for the plans used at full skill, or empty. A
  // single bad turn in the line must not stop cars on a road others raced down.
  std::vector<double> speed_floor_mps;
  // The floor asks no more than an ordinary car can do on this line: this much
  // turning force, and braking in proportion. The cars it was read from may have
  // taken another line, or had the extra grip the game gives cars far from the
  // player. Learned courses scale it by the class of car. 0 leaves the floor be.
  double speed_floor_grip_mps2 = 0.0;
  // Use the fastest line stored in a course file, when it has one, instead of
  // the least-curvature line.
  bool use_fast_line = false;
  // That line: one offset per centerline sample, or empty.
  std::vector<double> line_offsets;
  // Smooths the line over this far to each side where the road runs straight, or
  // 0. Recorded lines swing a little from side to side there, and at 50 m/s a car
  // that follows them does too. Bends keep their line.
  double straight_smooth_m = 0.0;
};

// Median catalog grip of the ordinary cars the plans were tuned with.
inline constexpr double kOrdinaryFieldGripG = 1.537;
inline constexpr double kClearPlanCeiling = 1.30;

// What the pace plan's grip and braking are multiplied by for these cars.
[[nodiscard]] double PaceFieldFactor(const PathBakeOptions& options);

// The offsets of a line, smoothed over smooth_m to each side on the straights and
// unchanged in bends.
[[nodiscard]] std::vector<double> SmoothStraights(
    const Centerline& centerline, const std::vector<double>& offsets,
    double smooth_m, double margin_m);

// Bakes the bounded racing line and its speed plans for any course. The
// returned path owns its centerline.
[[nodiscard]] PlannedPath BakePath(Centerline centerline,
                                   const PathBakeOptions& options = {});

// One position of one race driver.
struct LearnSample {
  double t = 0.0;
  std::uint64_t driver = 0;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  PhysicsLevel physics = PhysicsLevel::kUnknown;
};

// Another way round the same course, tried by half of our drivers.
struct TrialLine {
  // Room beside the centre line for this line alone (width 1 and 2 of the course
  // file), when it needs more of the road than the course's own cars showed.
  std::vector<double> width_1;
  std::vector<double> width_2;
  std::string name;
  // As fast_line and corner_pace in LearnedTrack.
  std::vector<double> fast_line;
  std::vector<double> corner_pace;
};

// The course's own line at slightly other corner speeds. Practising in the game,
// each of our drivers takes the next plan every lap.
struct PracticePlan {
  std::string name;
  std::vector<double> corner_pace;
  // Its own line, or empty for the course's.
  std::vector<double> fast_line;
  // Its paces among other cars, or empty for what corner_pace gives there.
  std::vector<double> company_pace;
  // Planned braking against the course's.
  double brake_scale = 1.0;
  // Over how far its bends are judged, when it differs from the course's.
  std::optional<double> bend_average_m;
};

struct LearnedTrack {
  Centerline centerline;
  // Speed the fastest tenth of drivers carried at each sample. Our own plan is
  // kept within reach of it, in case the course holds something the line alone
  // does not show, such as a jump or a loose surface.
  std::vector<double> observed_speed_mps;
  // The game's own checkpoints, in the order they were first announced.
  std::vector<Vec3> checkpoints;
  // Grip relative to Gellhorn, judged by how fast the base AI took corners.
  double grip_scale = 1.0;
  // How long the field was held to a rolling start.
  double formation_sec = 9.5;
  // The speed it was held to.
  double formation_mps = 22.3;
  // Car models the base AI drove, when known. Pace is only worth comparing
  // between similar cars.
  std::vector<std::uint32_t> models;
  // The fastest line, worked out offline (tools/course_line): one offset from
  // the centerline per sample, or empty.
  std::vector<double> fast_line;
  // What each corner takes, practised offline on that line (corner_pace in
  // PathBakeOptions): one value per sample, or empty.
  std::vector<double> corner_pace;
  // The same among other cars, practised in full fields: side by side a corner
  // takes less than alone. Empty takes corner_pace, but never faster than plain.
  std::vector<double> company_pace;
  // How those paces were practised, and so must be driven: bend_average_m in
  // PathBakeOptions, and no speed floor in fast corners. There the floor stands
  // for kinks the averaging already takes out.
  double bend_average_m = 0.0;
  bool floor_slow_corners_only = false;
  // The floor's most turning force on this course, in place of the setting's
  // (speed_floor_grip_mps2 in PathBakeOptions). 0 has none of its own.
  double floor_grip_mps2 = 0.0;
  // Its narrowest places are toll booths and the like, so cars line up for them
  // well before (narrow_ahead in TrackGuideConfig). Elsewhere narrow road is
  // merely narrow, and lining up only costs time.
  bool single_file_gaps = false;
  // Least room to the road's edge for a car that leaves the racing line to pass
  // or avoid somebody, if more than the setting's (lane_edge_margin_m in
  // TrackGuideConfig). Beside a street stand walls, not grass. 0 has none of
  // its own.
  double edge_margin_m = 0.0;
  std::optional<TrialLine> trial;
  std::vector<PracticePlan> plans;
  // Planned braking on this course against the setting's.
  double brake_scale = 1.0;
  // The Verstappen level's extra speed here in percent, by car model: as much as
  // brings that car's best laps to 99% of the best lap it could do. For models
  // that are not listed `speed_help_any` counts; below 0 it is not known and the
  // setting's counts.
  double speed_help_any = -1.0;
  std::vector<std::pair<std::uint32_t, double>> speed_help_cars;
  // Places where real wet races showed the plan to be too fast (WetPlace).
  std::vector<WetPlace> wet_places;
  int drivers = 0;
  double laps = 0.0;
  // Ordinary traffic seen driving on the course during the race. The controller
  // cannot see it, so such a course is left to the game.
  int ambient_vehicles = 0;
  // Typical speed of the base AI field over the recorded race.
  double base_pace_mps = 0.0;
  // Whether our controller may drive it, and the reason when it may not.
  bool drive = true;
  std::string note;
  // Made beforehand from the game's own racetrack data, not learned from a race.
  // It has no base AI speeds to keep the plan near, and its checkpoints are only
  // roughly where the game announces them.
  bool seeded = false;
  // Races in a row in which our drivers were clearly slower than the game's.
  int slow_races = 0;
};

struct LearnOptions {
  double spacing_m = 2.0;
  double smoothing_sigma_m = 10.0;
  int iterations = 8;
  // Road is only known to exist where cars drove: as far as their centres went
  // plus half a car. Walls can stand right beside that. The minimum keeps room
  // for a line down the middle where every car drove the same one.
  double car_half_width_m = 1.0;
  double minimum_half_width_m = 2.0;
  double maximum_half_width_m = 6.5;
  int minimum_drivers = 4;
  double minimum_length_m = 400.0;
  double maximum_length_m = 40000.0;
  double maximum_checkpoint_distance_m = 20.0;
};

struct LearnResult {
  bool ok = false;
  std::string reason;
  LearnedTrack track;
  // How much of the course has its speed from cars on full physics, or -1 when
  // the recording does not say what they were on.
  double full_physics_share = -1.0;
};

// Fits a course to the paths one field of drivers took through it. Samples must
// be in time order and belong to one race. `checkpoints` are the game's markers
// in the order they appeared, repeats included. A point-to-point course is only
// accepted with a finish, because a lap circuit abandoned before the first lap
// ends looks the same.
[[nodiscard]] LearnResult LearnTrack(const std::vector<LearnSample>& samples,
                                     const std::vector<Vec3>& checkpoints,
                                     const std::optional<Vec3>& finish,
                                     const LearnOptions& options = {});

[[nodiscard]] std::string LearnedTrackToJson(const LearnedTrack& track);
[[nodiscard]] LearnedTrack LearnedTrackFromJson(const JsonValue& value);

// The course with its trial line, paces and room in place of its own. A course
// without a trial comes back as it is.
[[nodiscard]] LearnedTrack TrialTrack(LearnedTrack track);
// The course driven by one of its practice plans.
[[nodiscard]] LearnedTrack PlanTrack(LearnedTrack track, std::size_t plan);

// Bakes a learned course: Gellhorn's tuning, scaled to the grip seen there and
// held within reach of the speeds the base AI showed are possible.
[[nodiscard]] PlannedPath BakeLearnedPath(const LearnedTrack& track,
                                          PathBakeOptions options = {});

}  // namespace race_ai::core
