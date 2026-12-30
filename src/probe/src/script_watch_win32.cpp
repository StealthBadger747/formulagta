#include "script_watch.hpp"

#include "inline_detour.hpp"
#include "interpreter_tap.hpp"
#include "race_ai/probe/platform.hpp"

#include <atomic>
#include <cstdio>
#include <cstring>

namespace race_ai::probe::script_watch {
namespace {

constexpr std::uint64_t kScriptTickRva = 0x03DE2550u;
constexpr std::uint8_t kScriptTickPrologue[19] = {
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57,
    0x55, 0x53, 0x48, 0x81, 0xec, 0xd8, 0x04, 0x00, 0x00};
constexpr std::uint64_t kNativeCallRva = 0x03DE7503u;
constexpr std::uint8_t kNativeCallSequence[14] = {
    0x48, 0x8d, 0x8c, 0x24, 0xa8, 0x00, 0x00, 0x00,
    0xc5, 0xf8, 0x77, 0x41, 0xff, 0xd7};

InlineDetour g_tick_detour;
InterpreterTap g_native_tap;
std::atomic<TickObserver> g_tick_observer{nullptr};
std::atomic<NativeObserver> g_native_observer{nullptr};

void OnTick(void*, void* thread, void*) {
  g_tick_observer.load(std::memory_order_acquire)(thread);
}

void OnNative(void* call_context, void* handler) noexcept {
  g_native_observer.load(std::memory_order_acquire)(nullptr, call_context,
                                                    handler);
}

template <std::size_t Size>
bool HasBytes(std::uint64_t address, const std::uint8_t (&expected)[Size]) {
  std::uint8_t live[Size] = {};
  return platform::CopyProcess(address, live, Size) &&
         std::memcmp(live, expected, Size) == 0;
}

}  // namespace

bool MatchesBuild(std::uint64_t game_base) noexcept {
  return HasBytes(game_base + kScriptTickRva, kScriptTickPrologue) &&
         HasBytes(game_base + kNativeCallRva, kNativeCallSequence);
}

bool WatchTicks(std::uint64_t game_base, TickObserver observer,
                std::string* text) {
  g_tick_observer.store(observer, std::memory_order_release);
  if (!g_tick_detour.Install(
          reinterpret_cast<void*>(game_base + kScriptTickRva),
          kScriptTickPrologue, sizeof(kScriptTickPrologue),
          sizeof(kScriptTickPrologue), &OnTick, text)) {
    return false;
  }
  char line[96];
  std::snprintf(line, sizeof(line),
                "rva=0x%llX bytes=19 expected_prologue=matched",
                static_cast<unsigned long long>(kScriptTickRva));
  *text = line;
  return true;
}

bool WatchNatives(std::uint64_t game_base, bool, NativeObserver observer,
                  std::string* text) {
  g_native_observer.store(observer, std::memory_order_release);
  if (!g_native_tap.Install(game_base + kNativeCallRva, kNativeCallSequence,
                            sizeof(kNativeCallSequence), &OnNative, text)) {
    return false;
  }
  char line[96];
  std::snprintf(line, sizeof(line),
                "rva=0x%llX bytes=14 patch_offset=8 expected=matched",
                static_cast<unsigned long long>(kNativeCallRva));
  *text = line;
  return true;
}

bool Stop(std::string* error) {
  std::string native_error;
  std::string tick_error;
  const bool natives =
      !g_native_tap.installed() || g_native_tap.Restore(&native_error);
  const bool ticks =
      !g_tick_detour.installed() || g_tick_detour.Restore(&tick_error);
  if (!natives) *error = native_error;
  if (!ticks) *error += (natives ? "" : "; ") + tick_error;
  return natives && ticks;
}

std::uint32_t TicksInFlight() noexcept { return g_tick_detour.in_flight(); }
std::uint32_t NativesInFlight() noexcept { return g_native_tap.in_flight(); }

}  // namespace race_ai::probe::script_watch
