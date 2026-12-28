#pragma once

#include <cstdint>
#include <optional>

namespace race_ai::core {

std::uint32_t HashSeed(double race_seed, double driver_index);

class SeededRng {
 public:
  explicit SeededRng(std::uint32_t seed = 0);

  static SeededRng ForDriver(double race_seed, double driver_index);

  [[nodiscard]] SeededRng Clone() const;
  std::uint32_t NextUint32();
  double Next();
  double Uniform(double minimum, double maximum);
  std::int64_t Integer(std::int64_t minimum_inclusive,
                       std::int64_t maximum_inclusive);
  bool Bool(double probability = 0.5);
  double Gaussian();

  [[nodiscard]] std::uint32_t state() const { return state_; }

 private:
  std::uint32_t state_ = 0;
  std::optional<double> spare_gaussian_;
};

}  // namespace race_ai::core
