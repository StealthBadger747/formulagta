#include "race_ai/core/fast_line.hpp"

#include "race_ai/core/curvature.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace race_ai::core {
namespace {

// A change is judged over this much road before and after it. Its effect on
// speed is gone by then on any course with a corner every few hundred metres.
constexpr double kBeforeM = 300.0;
constexpr double kAfterM = 400.0;
constexpr double kCentreSpacingM = 8.0;
constexpr std::array<double, 3> kBumpSigmaM = {40.0, 20.0, 10.0};
constexpr double kSweepGainSec = 0.004;
constexpr double kGravity = 9.81;
// Heights are smoothed over this much road before their curvature is taken. Raced
// cars went light by 0.45 g on crests where this says 0.40 and 8 m says 0.32.
constexpr double kHeightSigmaM = 5.0;
// A car cannot change its cornering within a crest that passes in a third of a
// second, so each place counts the sharpest crest this near.
constexpr double kCrestReachM = 12.0;
constexpr double kLeastWeight = 0.15;
// Extra weight in a dip is not counted on: it lasts too short a time.
constexpr double kMostWeight = 1.0;

double Pull(double speed, const FastLineOptions& options) {
  constexpr std::array<double, 7> at = {0, 15, 25, 35, 45, 55, 62};
  constexpr std::array<double, 7> pull = {7.0, 6.0, 5.2, 3.2, 1.9, 1.2, 0.0};
  const double same = speed / std::max(0.2, options.top_speed_stretch);
  if (same >= at.back()) return 0.0;
  std::size_t next = 1;
  while (same > at[next]) ++next;
  const double share = (same - at[next - 1]) / (at[next] - at[next - 1]);
  return options.drive_scale *
         (pull[next - 1] + share * (pull[next] - pull[next - 1]));
}

class Solver {
 public:
  Solver(const Centerline& centerline, const RacingLine& line,
         const FastLineOptions& options)
      : samples_(centerline.samples),
        closed_(centerline.closed),
        ds_(centerline.ds),
        count_(static_cast<int>(centerline.samples.size())),
        options_(options),
        lower_(line.lower),
        upper_(line.upper),
        offsets_(line.offsets),
        cap_(samples_.size(), 0.0),
        lap_(samples_.size(), 0.0),
        rise_(samples_.size(), 0.0) {
    if (options_.crests) rise_ = RoadRise(centerline);
  }

  double Refresh() {
    // Twice round, so a closed course has no start.
    const int length = closed_ ? 2 * count_ : count_;
    Load(0, length, 0, 0.0, 0.0);
    const double seconds = Drive(length, options_.top_speed_mps,
                                 closed_ ? options_.top_speed_mps : 0.0,
                                 closed_ ? count_ : 0);
    const int from = closed_ ? count_ / 2 : 0;
    for (int index = from; index < from + count_; ++index) {
      cap_[Wrap(index)] = window_cap_[index];
      lap_[Wrap(index)] = window_lap_[index];
    }
    return seconds;
  }

  // Tries moving the line by `step` around `centre`. Returns the time gained.
  double Try(int centre, double sigma_m, double step) {
    const int reach = static_cast<int>(3.0 * sigma_m / ds_);
    int first = centre - reach - static_cast<int>(kBeforeM / ds_);
    int last = centre + reach + static_cast<int>(kAfterM / ds_);
    if (closed_) {
      if (last - first >= count_) last = first + count_ - 1;
    } else {
      first = std::max(0, first);
      last = std::min(count_ - 1, last);
    }
    const int length = last - first + 1;
    if (length < 8) return 0.0;
    const double start = lap_[Wrap(first)];
    const double end = cap_[Wrap(last)];
    Load(first, length, centre, 0.0, sigma_m);
    const double before = Drive(length, end, start, 0);
    Load(first, length, centre, step, sigma_m);
    const double after = Drive(length, end, start, 0);
    return before - after;
  }

  void Move(int centre, double sigma_m, double step) {
    const int reach = static_cast<int>(3.0 * sigma_m / ds_);
    for (int offset = -reach; offset <= reach; ++offset) {
      const int index = centre + offset;
      if (!closed_ && (index < 0 || index >= count_)) continue;
      offsets_[Wrap(index)] = Moved(index, offset, sigma_m, step);
    }
  }

  [[nodiscard]] const std::vector<double>& offsets() const { return offsets_; }

 private:
  [[nodiscard]] std::size_t Wrap(int index) const {
    return static_cast<std::size_t>(((index % count_) + count_) % count_);
  }

  [[nodiscard]] double Moved(int index, int offset, double sigma_m,
                             double step) const {
    const std::size_t at = Wrap(index);
    const double away = offset * ds_ / sigma_m;
    const double low = std::min(lower_[at], upper_[at]);
    const double high = std::max(lower_[at], upper_[at]);
    return std::clamp(offsets_[at] + step * std::exp(-0.5 * away * away), low,
                      high);
  }

  void Load(int first, int length, int centre, double step, double sigma_m) {
    points_.resize(static_cast<std::size_t>(length));
    lift_.resize(static_cast<std::size_t>(length));
    const int reach =
        step != 0.0 ? static_cast<int>(3.0 * sigma_m / ds_) : -1;
    for (int index = 0; index < length; ++index) {
      const int at = first + index;
      const std::size_t wrapped = Wrap(at);
      const int offset = at - centre;
      const double lateral = std::abs(offset) <= reach
                                 ? Moved(at, offset, sigma_m, step)
                                 : offsets_[wrapped];
      const CenterlineSample& sample = samples_[wrapped];
      points_[static_cast<std::size_t>(index)] =
          Vec2{sample.x + lateral * sample.n_x, sample.y + lateral * sample.n_y};
      lift_[static_cast<std::size_t>(index)] = rise_[wrapped];
    }
  }

  // Seconds from point `count_from` on, driving the loaded points at the limit.
  double Drive(int length, double end_cap, double start_speed, int count_from) {
    const std::size_t size = static_cast<std::size_t>(length);
    bend_.assign(size, 0.0);
    gap_.assign(size, 0.0);
    window_cap_.resize(size);
    window_lap_.resize(size);
    for (std::size_t i = 0; i + 1 < size; ++i) {
      gap_[i] = std::max(0.01, std::hypot(points_[i + 1].x - points_[i].x,
                                          points_[i + 1].y - points_[i].y));
    }
    for (std::size_t i = 1; i + 1 < size; ++i) {
      bend_[i] = SignedCurvaturePoints(points_[i - 1], points_[i], points_[i + 1]);
    }
    bend_[0] = bend_[1];
    bend_[size - 1] = bend_[size - 2];
    const double grip = options_.lateral_mps2;
    const auto weight = [&](std::size_t i, double speed) {
      return std::clamp(1.0 + speed * speed * lift_[i] / kGravity, kLeastWeight,
                        kMostWeight);
    };
    for (std::size_t i = size; i-- > 0;) {
      // Turning force needed equals grip times weight, both growing with speed.
      const double bend = std::max(1e-5, std::abs(bend_[i]));
      double cap = std::min(options_.top_speed_mps,
                            std::sqrt(grip / std::max(1e-5, bend - grip * lift_[i] /
                                                                       kGravity)));
      cap = std::min(cap, std::sqrt(grip * weight(i, cap) / bend));
      if (i + 1 == size) {
        cap = std::min(cap, end_cap);
      } else {
        const double after = window_cap_[i + 1];
        const double on_tyres = weight(i + 1, after);
        const double used = std::min(
            1.0, after * after * std::abs(bend_[i + 1]) / (grip * on_tyres));
        const double brake =
            options_.brake_mps2 * std::min(1.0, on_tyres) *
            std::max(options_.trail_brake_floor,
                     std::sqrt(std::max(0.0, 1.0 - used * used)));
        cap = std::min(cap, std::sqrt(after * after + 2.0 * brake * gap_[i]));
      }
      window_cap_[i] = cap;
    }
    window_lap_[0] = std::min(window_cap_[0], start_speed);
    double seconds = 0.0;
    double steering = 0.0;
    for (std::size_t i = 0; i + 1 < size; ++i) {
      const double speed = window_lap_[i];
      const double used = std::min(
          1.0, speed * speed * std::abs(bend_[i]) / (grip * weight(i, speed)));
      const double turning = speed * speed * std::abs(bend_[i]);
      const double pull =
          Pull(speed, options_) * std::sqrt(1.0 - 0.6 * used * used) -
          options_.turning_drag * turning * turning;
      window_lap_[i + 1] = std::min(
          window_cap_[i + 1], std::sqrt(std::max(1.0, speed * speed + 2.0 * pull * gap_[i])));
      if (static_cast<int>(i) < count_from) continue;
      seconds += 2.0 * gap_[i] / std::max(1.0, speed + window_lap_[i + 1]);
      const double turn = (bend_[i + 1] - bend_[i]) / gap_[i];
      steering += turn * turn * gap_[i];
    }
    return seconds + options_.steering_cost * steering;
  }

  const std::vector<CenterlineSample>& samples_;
  bool closed_;
  double ds_;
  int count_;
  FastLineOptions options_;
  std::vector<double> lower_;
  std::vector<double> upper_;
  std::vector<double> offsets_;
  std::vector<double> cap_;
  std::vector<double> lap_;
  std::vector<double> rise_;
  std::vector<Vec2> points_;
  std::vector<double> lift_;
  std::vector<double> bend_;
  std::vector<double> gap_;
  std::vector<double> window_cap_;
  std::vector<double> window_lap_;
};

}  // namespace

std::vector<double> RoadRise(const Centerline& centerline) {
  const int count = static_cast<int>(centerline.samples.size());
  std::vector<double> rise(centerline.samples.size(), 0.0);
  if (!(centerline.ds > 0.0)) return rise;
  const int reach =
      std::max(2, static_cast<int>(3.0 * kHeightSigmaM / centerline.ds));
  if (count < 4 * reach) return rise;
  const auto at = [&](int index) {
    return static_cast<std::size_t>(
        centerline.closed ? ((index % count) + count) % count
                          : std::clamp(index, 0, count - 1));
  };
  std::vector<double> height(centerline.samples.size(), 0.0);
  for (int index = 0; index < count; ++index) {
    double sum = 0.0;
    double weight = 0.0;
    for (int offset = -reach; offset <= reach; ++offset) {
      const double away = offset * centerline.ds / kHeightSigmaM;
      const double share = std::exp(-0.5 * away * away);
      sum += share * centerline.samples[at(index + offset)].z;
      weight += share;
    }
    height[at(index)] = sum / weight;
  }
  const int span = std::max(1, static_cast<int>(6.0 / centerline.ds));
  const double run = span * centerline.ds;
  for (int index = 0; index < count; ++index) {
    rise[at(index)] = (height[at(index + span)] - 2.0 * height[at(index)] +
                       height[at(index - span)]) /
                      (run * run);
  }
  const int near = static_cast<int>(kCrestReachM / centerline.ds);
  std::vector<double> sharpest(rise);
  for (int index = 0; index < count; ++index) {
    for (int offset = -near; offset <= near; ++offset) {
      sharpest[at(index)] =
          std::min(sharpest[at(index)], rise[at(index + offset)]);
    }
  }
  return sharpest;
}

RacingLine BakeFastLine(const Centerline& centerline, RacingLine line,
                        const FastLineOptions& options, FastLineReport* report) {
  const int count = static_cast<int>(centerline.samples.size());
  if (count < 16 || !(centerline.ds > 0.0) || !(options.lateral_mps2 > 0.0) ||
      line.offsets.size() != centerline.samples.size()) {
    return line;
  }
  Solver solver(centerline, line, options);
  double seconds = solver.Refresh();
  FastLineReport result;
  result.seconds_before = seconds;
  const int spacing =
      std::max(1, static_cast<int>(kCentreSpacingM / centerline.ds));
  double step = options.first_step_m;
  while (result.sweeps < options.maximum_sweeps && step >= options.last_step_m) {
    ++result.sweeps;
    // Shifted every sweep so no spot is favoured.
    for (int centre = result.sweeps % spacing; centre < count; centre += spacing) {
      for (const double sigma : kBumpSigmaM) {
        for (const double move : {step, -step}) {
          if (solver.Try(centre, sigma, move) > 1e-5) {
            solver.Move(centre, sigma, move);
            break;
          }
        }
      }
    }
    const double now = solver.Refresh();
    if (seconds - now < kSweepGainSec) step *= 0.5;
    seconds = std::min(seconds, now);
  }
  result.seconds_after = solver.Refresh();
  if (result.seconds_after < result.seconds_before) {
    line.offsets = solver.offsets();
    for (int index = 0; index < count; ++index) {
      const std::size_t at = static_cast<std::size_t>(index);
      const CenterlineSample& sample = centerline.samples[at];
      line.points[at] = Vec2{sample.x + line.offsets[at] * sample.n_x,
                             sample.y + line.offsets[at] * sample.n_y};
    }
    line.kappa = ComputeCurvature(line.points, centerline.closed);
  }
  if (report != nullptr) *report = result;
  return line;
}

}  // namespace race_ai::core
