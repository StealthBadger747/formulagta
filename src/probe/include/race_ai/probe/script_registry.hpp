#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace race_ai::probe {

struct ScriptObservation {
  std::uint32_t script_hash = 0;
  std::uint32_t thread_id = 0;
  std::uint64_t calls = 0;
};

// Fixed storage only: Observe is called from the game's script threads and
// performs no allocation, locking, I/O, or blocking.
class ScriptRegistry {
 public:
  static constexpr std::size_t kCapacity = 1024;

  void Observe(std::uint32_t script_hash, std::uint32_t thread_id,
               std::uint8_t thread_state) noexcept;
  std::uint64_t total_ticks() const noexcept {
    return total_ticks_.load(std::memory_order_relaxed);
  }

  // Removes pending call counts from every slot. The returned vector is only
  // used by the mod worker; Observe continues to run concurrently.
  std::size_t Drain(std::array<ScriptObservation, kCapacity>* out) noexcept;

 private:
  struct alignas(64) Slot {
    std::atomic<std::uint32_t> script_hash{0};
    std::atomic<std::uint32_t> thread_id{0};
    std::atomic<std::uint64_t> calls{0};
  };

  std::array<Slot, kCapacity> slots_{};
  std::atomic<std::uint64_t> total_ticks_{0};
};

}  // namespace race_ai::probe
