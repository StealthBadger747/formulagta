#include "ingame_menu_pengvin.hpp"
#include "pengvin_host.hpp"
#include "plugin.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <thread>

namespace {

using race_ai::probe::Menu;
using race_ai::probe::pengvin::Host;

struct Worker {
  std::thread thread;
  // If the process ends without a shutdown, a thread still joinable here would
  // abort it.
  ~Worker() {
    if (thread.joinable()) thread.detach();
  }
} g_worker;

void Log(pengvin_log_level_t level, std::string_view line) noexcept {
  Host()->log(Host()->ctx, level, race_ai::probe::pengvin::Utf8(line));
}

// Nothing may be thrown into the host.
template <typename Function>
bool Contained(Function function) noexcept {
  try {
    return function();
  } catch (...) {
    return false;
  }
}

void OnTick(std::uintptr_t, std::uint32_t, double, bool) noexcept {
  Contained([] { return Menu().ui().OnTick(), true; });
}

void OnOverlay(std::uintptr_t, const pengvin_overlay_t* surface) noexcept {
  Contained([=] { return Menu().ui().OnOverlay(surface), true; });
}

bool OnKey(std::uintptr_t, std::uint8_t vk, bool down, std::uint16_t repeats,
           std::uint8_t modifiers) noexcept {
  return Contained(
      [=] { return Menu().ui().OnKey(vk, down, repeats, modifiers); });
}

bool OnMouse(std::uintptr_t, std::uint8_t buttons, std::int32_t, std::int32_t,
             std::int32_t) noexcept {
  return Contained([=] { return Menu().ui().OnMouse(buttons); });
}

void OnShutdown(std::uintptr_t) noexcept {
  // The worker takes the hooks out and closes the settings screen.
  race_ai::probe::RequestStop();
  Contained([] { return g_worker.thread.join(), true; });
  Log(PENGVIN_LOG_INFO, "stopped");
}

}  // namespace

extern "C" __attribute__((visibility("default"))) bool pengvin_mod_entry(
    const pengvin_host_api_t* host, pengvin_mod_callbacks_t* callbacks) {
  // Up to native_watch of ABI 1.6, the last part that is used. Whatever the
  // size covers is there, so nothing is asked about single functions later.
  constexpr std::size_t kHostBytes =
      offsetof(pengvin_host_api_t, native_watch) +
      sizeof(pengvin_native_watch_api_t);
  constexpr std::size_t kCallbacksBytes =
      offsetof(pengvin_mod_callbacks_t, shutdown) +
      sizeof(pengvin_mod_callbacks_t::shutdown);
  if (host == nullptr || callbacks == nullptr ||
      host->abi_version != PENGVIN_MOD_ABI_VERSION || host->size < kHostBytes ||
      callbacks->size < kCallbacksBytes) {
    return false;
  }
  race_ai::probe::pengvin::SetHost(host);
  if (!Contained([] { return race_ai::probe::IsGameSupported(); })) {
    Log(PENGVIN_LOG_ERROR, "not started: the game is not build 1.0.2.1");
    return false;
  }
  if (!Contained([] {
        g_worker.thread =
            std::thread([] { race_ai::probe::RunMod(nullptr); });
        return true;
      })) {
    Log(PENGVIN_LOG_ERROR, "not started: no thread");
    return false;
  }
  callbacks->tick = &OnTick;
  callbacks->overlay = &OnOverlay;
  callbacks->on_key = &OnKey;
  callbacks->on_mouse = &OnMouse;
  callbacks->shutdown = &OnShutdown;
  Log(PENGVIN_LOG_INFO, "started; F12 opens the settings");
  return true;
}
