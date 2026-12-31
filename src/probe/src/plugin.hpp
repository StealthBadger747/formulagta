#pragma once

#include "race_ai/probe/platform.hpp"

class IngameMenuRuntime;

// The mod as its entry points see it: dll_entry.cpp on Windows and
// pengvin_entry.cpp on Linux.
namespace race_ai::probe {

enum class RunResult { kClean = 0, kNoLog = 1, kNotRestored = 2 };

// Runs the mod until it is asked to stop, on a thread of its own. The game's
// code is as it was afterwards, unless it says kNotRestored.
RunResult RunMod(platform::ModuleHandle module);
// From any thread; returns at once.
void RequestStop() noexcept;

// Whether the game is there and is the build that the mod knows.
bool IsGameSupported();

IngameMenuRuntime& Menu() noexcept;

}  // namespace race_ai::probe
