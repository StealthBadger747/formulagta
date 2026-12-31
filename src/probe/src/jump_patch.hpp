#pragma once

#include "code_patch.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

namespace race_ai::probe {

// A piece of code of ours near the game's and the jump in the game that leads
// to it. What both kinds of hook have in common.
class JumpPatch final {
 public:
  JumpPatch() = default;
  JumpPatch(const JumpPatch&) = delete;
  JumpPatch& operator=(const JumpPatch&) = delete;

  // Replaces bytes of the game, which must be the original ones, by a jump to
  // the gateway. On failure the game is as it was.
  bool Install(std::uint64_t site, const std::uint8_t* original,
               std::size_t bytes, const std::vector<std::uint8_t>& gateway,
               std::string* error);
  // Puts the original bytes back, if our jump still is there. Then waits for
  // the threads inside the gateway; if some stay, the gateway stays too.
  bool Remove(const std::atomic<std::uint32_t>& in_flight, std::string* error);

  [[nodiscard]] bool installed() const noexcept {
    return installed_.load(std::memory_order_acquire);
  }

 private:
  std::uint64_t site_ = 0;
  void* gateway_ = nullptr;
  std::size_t bytes_ = 0;
  std::uint8_t original_[code_patch::kLongestPatch] = {};
  std::uint8_t jump_[code_patch::kLongestPatch] = {};
  std::atomic<bool> installed_{false};
};

// For writing a gateway.
inline void Append(std::vector<std::uint8_t>* code,
                   std::initializer_list<std::uint8_t> bytes) {
  code->insert(code->end(), bytes.begin(), bytes.end());
}

inline void AppendU64(std::vector<std::uint8_t>* code, std::uint64_t value) {
  for (unsigned shift = 0; shift < 64; shift += 8) {
    code->push_back(static_cast<std::uint8_t>(value >> shift));
  }
}

}  // namespace race_ai::probe
