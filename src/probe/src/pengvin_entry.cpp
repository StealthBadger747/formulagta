#include "pengvin_mod.h"

#include "race_ai/probe/platform.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace race_ai::probe {
bool StartProbeWorker();
void StopProbeWorker();
bool ValidateProbeBuild(std::string* error);
void ProbeMenuTick();
void ProbeMenuOverlay(const pengvin_overlay_t* surface);
bool ProbeMenuKey(std::uint8_t vk, bool down, std::uint16_t repeats,
                  std::uint8_t modifiers);
bool ProbeMenuMouse(std::uint8_t buttons, std::int32_t dx, std::int32_t dy,
                    std::int32_t wheel);
void ProbeMenuShutdown();
}  // namespace race_ai::probe

namespace {

void LogLine(const char* line, pengvin_log_level_t level) noexcept {
  const pengvin_host_api_t* host = race_ai::probe::platform::Host();
  if (host != nullptr && host->log != nullptr) {
    host->log(host->ctx, level, PENGVIN_UTF8_LIT(line));
  }
}

void OnHostTick(uintptr_t, std::uint32_t, double, bool) noexcept {
  try {
    race_ai::probe::ProbeMenuTick();
  } catch (...) {
  }
}

void OnHostOverlay(uintptr_t, const pengvin_overlay_t* surface) noexcept {
  try {
    race_ai::probe::ProbeMenuOverlay(surface);
  } catch (...) {
  }
}

bool OnHostKey(uintptr_t, std::uint8_t vk, bool down, std::uint16_t repeats,
               std::uint8_t modifiers) noexcept {
  try {
    return race_ai::probe::ProbeMenuKey(vk, down, repeats, modifiers);
  } catch (...) {
    return false;
  }
}

bool OnHostMouse(uintptr_t, std::uint8_t buttons, std::int32_t dx,
                 std::int32_t dy, std::int32_t wheel) noexcept {
  try {
    return race_ai::probe::ProbeMenuMouse(buttons, dx, dy, wheel);
  } catch (...) {
    return false;
  }
}

void OnHostShutdown(uintptr_t) noexcept {
  try {
    race_ai::probe::ProbeMenuShutdown();
  } catch (...) {
  }
  try {
    race_ai::probe::StopProbeWorker();
  } catch (...) {
  }
  try {
    race_ai::probe::ProbeMenuShutdown();
  } catch (...) {
  }
  LogLine("pengvin_mod_stopped", PENGVIN_LOG_INFO);
}

}  // namespace

extern "C" __attribute__((visibility("default"))) bool pengvin_mod_entry(
    const pengvin_host_api_t* host, pengvin_mod_callbacks_t* callbacks) {
  if (host == nullptr || callbacks == nullptr ||
      host->abi_version != PENGVIN_MOD_ABI_VERSION) {
    return false;
  }
  constexpr std::size_t kNeededHostSize =
      offsetof(pengvin_host_api_t, code) + sizeof(pengvin_code_api_t);
  constexpr std::size_t kNeededCallbacksSize =
      offsetof(pengvin_mod_callbacks_t, shutdown) +
      sizeof(callbacks->shutdown);
  if (host->size < kNeededHostSize ||
      callbacks->size < kNeededCallbacksSize) {
    return false;
  }
  if (host->memory.read == nullptr || host->memory.write == nullptr ||
      host->code.near_alloc == nullptr || host->code.near_protect == nullptr ||
      host->code.near_free == nullptr || host->code.patch_paused == nullptr ||
      host->input.focus == nullptr || host->input.block_title == nullptr ||
      host->input.set_cursor_visible == nullptr) {
    LogLine("pengvin_mod_entry_failed reason=missing_host_api",
            PENGVIN_LOG_ERROR);
    return false;
  }
  race_ai::probe::platform::SetHost(host);
  std::string error;
  if (!race_ai::probe::ValidateProbeBuild(&error)) {
    const std::string line =
        "build_rejected reason=" + (error.empty() ? "not_build_1.0.2.1" : error);
    if (host->log != nullptr) {
      host->log(host->ctx, PENGVIN_LOG_ERROR,
                pengvin_utf8_t{
                    reinterpret_cast<const std::uint8_t*>(line.data()),
                    line.size()});
    }
    race_ai::probe::platform::SetHost(nullptr);
    return false;
  }
  callbacks->user = 0;
  callbacks->tick = &OnHostTick;
  callbacks->overlay = &OnHostOverlay;
  callbacks->on_key = &OnHostKey;
  callbacks->on_mouse = &OnHostMouse;
  callbacks->shutdown = &OnHostShutdown;
  LogLine("pengvin_mod_entry_build=1.0.2.1 key=F12", PENGVIN_LOG_INFO);
  if (!race_ai::probe::StartProbeWorker()) {
    LogLine("pengvin_mod_entry_failed reason=worker_thread",
            PENGVIN_LOG_ERROR);
    race_ai::probe::platform::SetHost(nullptr);
    return false;
  }
  return true;
}
