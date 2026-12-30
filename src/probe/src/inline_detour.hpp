#pragma once

#include "prepared_hook.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace race_ai::probe {

// Snapshot of the hooked function's caller at the instant it entered the
// replaced prologue. Return_address is the instruction after the game's call;
// the integer registers are the caller's values before volatile registers were
// consumed by the target function.
struct OriginalEntryState {
  std::uint64_t rax = 0;
  std::uint64_t rbx = 0;
  std::uint64_t rcx = 0;
  std::uint64_t rdx = 0;
  std::uint64_t rsi = 0;
  std::uint64_t rdi = 0;
  std::uint64_t rbp = 0;
  std::uint64_t rsp = 0;
  std::uint64_t r8 = 0;
  std::uint64_t r9 = 0;
  std::uint64_t r10 = 0;
  std::uint64_t r11 = 0;
  std::uint64_t r12 = 0;
  std::uint64_t r13 = 0;
  std::uint64_t r14 = 0;
  std::uint64_t r15 = 0;
  std::uint64_t return_address = 0;
};

// The detour preserves the complete Windows x64 volatile and nonvolatile
// register state, runs an integer-only callback on the hooked thread, replays
// the replaced prologue, and jumps back. The callback must be allocation-free.
class InlineDetour final : public PreparedHook {
 public:
  using Callback = void (*)(void* site, void* original_arg0,
                            void* original_arg1);
  using FloatingCallback = void (*)(void* site, void* original_arg0,
                                    void* original_arg1,
                                    const float* original_xmm,
                                    const OriginalEntryState* original_state) noexcept;

  InlineDetour() = default;
  InlineDetour(const InlineDetour&) = delete;
  InlineDetour& operator=(const InlineDetour&) = delete;
  ~InlineDetour();

  bool Install(void* site, const std::uint8_t* expected,
               std::size_t expected_size, std::size_t patch_size,
               Callback callback, std::string* error);
  bool Install(void* site, const std::uint8_t* expected,
               std::size_t expected_size, std::size_t patch_size,
               Callback callback, FloatingCallback floating_callback,
               std::string* error);
  // Install in three steps, so that the threads stand still for the middle one
  // only. Prepare does everything beforehand, and nothing reaches the gateway yet.
  bool Prepare(void* site, const std::uint8_t* expected,
               std::size_t expected_size, std::size_t patch_size,
               Callback callback, FloatingCallback floating_callback,
               std::string* error);
  // Only while every other thread stands still. Asks for no memory.
  bool Write(const char** problem) noexcept override;
  // Once they run again, whether Write went well or not or was never reached.
  bool Finish(bool written, const char* problem, std::string* error) override;
  CodeRange Replaced() const noexcept override;
  bool Restore(std::string* error);

  bool installed() const noexcept {
    return installed_.load(std::memory_order_acquire);
  }
  std::uint32_t in_flight() const noexcept {
    return in_flight_.load(std::memory_order_acquire);
  }
  void SetBypassOriginal(bool bypass) noexcept {
    bypass_original_.store(bypass, std::memory_order_release);
  }
  bool bypass_original() const noexcept {
    return bypass_original_.load(std::memory_order_acquire);
  }

 private:
  static bool __cdecl Gateway(void* self, void* original_arg0,
                             void* original_arg1,
                             const void* capture_base) noexcept;

  void* site_ = nullptr;
  void* gateway_ = nullptr;
  Callback callback_ = nullptr;
  FloatingCallback floating_callback_ = nullptr;
  std::uint8_t expected_[32] = {};
  std::size_t expected_size_ = 0;
  std::size_t patch_size_ = 0;
  std::atomic<bool> active_{false};
  std::atomic<bool> installed_{false};
  std::atomic<std::uint32_t> in_flight_{0};
  std::atomic<bool> bypass_original_{false};
};

}  // namespace race_ai::probe
