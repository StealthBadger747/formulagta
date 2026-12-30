#pragma once

#include <cstdint>
#include <string>

// What the game's scripts do: which one runs, and which of the game's functions
// for scripts ("natives") it calls. script_watch_win32.cpp hooks the script
// interpreter for this. script_watch_pengvin.cpp must not, because PengVIn and
// its other mods use the same places; it asks PengVIn instead.
//
// Observers run on the game's threads. The texts are for probe.log: what was
// done, or on failure why not.
namespace race_ai::probe::script_watch {

// Gets the script's thread object each time a script goes on.
using TickObserver = void (*)(const void* thread) noexcept;
// Runs after the native, so its result can be read. The context is a
// NativeCallContext, the handler the native's address. The thread is null when
// it is the one the tick observer saw last on this thread.
using NativeObserver = void (*)(const void* thread, void* call_context,
                                void* handler) noexcept;

// Whether the code this system hooks here is that of the known build.
bool MatchesBuild(std::uint64_t game_base) noexcept;

// Only feeds the logs. Always refused on PengVIn.
bool WatchTicks(std::uint64_t game_base, TickObserver observer,
                std::string* text);
// Every native on Windows. On PengVIn the ones the mod has a use for, and
// `for_logs` adds those that are only written down. If some cannot be watched
// it fails, but the others stay watched.
bool WatchNatives(std::uint64_t game_base, bool for_logs,
                  NativeObserver observer, std::string* text);

// False if something of ours had to stay in the game.
bool Stop(std::string* error);

std::uint32_t TicksInFlight() noexcept;
std::uint32_t NativesInFlight() noexcept;

}  // namespace race_ai::probe::script_watch
