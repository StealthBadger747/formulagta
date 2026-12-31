#include "max_sound.hpp"

#include "race_ai/probe/platform.hpp"

std::filesystem::path MaxSound::Find(const std::filesystem::path& folder) {
  for (const char* name :
       {"verstappen.mp3", "verstappen.m4a", "verstappen.wav"}) {
    const std::filesystem::path path = folder / name;
    if (race_ai::probe::platform::FileExists(path)) return path;
  }
  return {};
}

void MaxSound::Play(const std::filesystem::path& folder) {
  Stop();
  try {
    thread_ = std::thread([this, folder] {
      try {
        const std::filesystem::path file = Find(folder);
        took_ = !file.empty() && Begin(file);
      } catch (...) {
        // No sound, then.
      }
    });
  } catch (...) {
    // No sound, then.
  }
}

void MaxSound::Stop() {
  if (Took()) End();
  took_ = false;
  wav_.clear();
}
