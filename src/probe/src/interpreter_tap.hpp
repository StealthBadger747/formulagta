#pragma once

#include "prepared_hook.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace race_ai::probe {

// Hooks the verified 1.0.2.1 scrVm interpreter call-to-handler sequence.
// The original handler finishes before the observer, so results are visible.
class InterpreterTap final : public PreparedHook {
 public:
  using Callback = void (*)(void* call_context, void* handler) noexcept;

  InterpreterTap() = default;
  InterpreterTap(const InterpreterTap&) = delete;
  InterpreterTap& operator=(const InterpreterTap&) = delete;
  ~InterpreterTap();

  bool Install(std::uint64_t interpreter_site,
               const std::uint8_t* expected_site_bytes,
               std::size_t expected_size, Callback callback,
               std::string* error);
  // The three steps of Install, as in InlineDetour.
  bool Prepare(std::uint64_t interpreter_site,
               const std::uint8_t* expected_site_bytes,
               std::size_t expected_size, Callback callback,
               std::string* error);
  bool Write(const char** problem) noexcept override;
  bool Finish(bool written, const char* problem, std::string* error) override;
  // The interpreter's inside is no place that other mods hook, so no second look.
  bool PrepareAgain(std::string*) override { return false; }
  CodeRange Replaced() const noexcept override;
  bool Restore(std::string* error);

  bool installed() const noexcept {
    return installed_.load(std::memory_order_acquire);
  }
  std::uint32_t in_flight() const noexcept {
    return in_flight_.load(std::memory_order_acquire);
  }

 private:
  static void __cdecl Dispatch(void* call_context, void* handler) noexcept;

  inline static std::atomic<InterpreterTap*> current_{nullptr};
  std::uint8_t* site_ = nullptr;
  void* gateway_ = nullptr;
  Callback callback_ = nullptr;
  std::uint8_t expected_[32] = {};
  std::size_t expected_size_ = 0;
  std::atomic<bool> active_{false};
  std::atomic<bool> installed_{false};
  std::atomic<std::uint32_t> in_flight_{0};
};

}  // namespace race_ai::probe
