#include "race_ai/probe/script_registry.hpp"

namespace race_ai::probe {

void ScriptRegistry::Observe(std::uint32_t script_hash, std::uint32_t thread_id,
                             std::uint8_t thread_state) noexcept {
  if (script_hash == 0 || thread_id == 0 || thread_state >= 7) {
    return;
  }
  total_ticks_.fetch_add(1, std::memory_order_relaxed);
  for (;;) {
    Slot* empty = nullptr;
    for (Slot& slot : slots_) {
      const std::uint32_t known = slot.script_hash.load(std::memory_order_relaxed);
      if (known == script_hash) {
        slot.thread_id.store(thread_id, std::memory_order_relaxed);
        slot.calls.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      if (known == 0 && empty == nullptr) {
        empty = &slot;
      }
    }
    if (empty == nullptr) {
      return;
    }
    std::uint32_t expected = 0;
    if (empty->script_hash.compare_exchange_strong(
            expected, script_hash, std::memory_order_relaxed)) {
      empty->thread_id.store(thread_id, std::memory_order_relaxed);
      empty->calls.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    // Another script thread claimed that empty slot. Re-scan so no call is lost.
  }
}

std::size_t ScriptRegistry::Drain(
    std::array<ScriptObservation, kCapacity>* out) noexcept {
  if (out == nullptr) {
    return 0;
  }
  std::size_t count = 0;
  for (Slot& slot : slots_) {
    const std::uint64_t calls = slot.calls.exchange(0, std::memory_order_relaxed);
    const std::uint32_t hash = slot.script_hash.load(std::memory_order_relaxed);
    if (calls != 0 && hash != 0) {
      (*out)[count++] = {hash, slot.thread_id.load(std::memory_order_relaxed), calls};
    }
  }
  return count;
}

}  // namespace race_ai::probe
