#pragma once

#include <cstdint>
#include <filesystem>
#include <thread>
#include <vector>

// The sound for switching Max Verstappen mode on. The mod comes without one: a
// player can put their own next to the settings, as verstappen.mp3, .m4a or
// .wav. Without a file, or on a system without the decoder, nothing plays.
// Windows decodes with Media Foundation; PengVIn plays through the host audio
// API (libsndfile).
class MaxSound final {
 public:
  MaxSound() = default;
  ~MaxSound() { Stop(); }
  MaxSound(const MaxSound&) = delete;
  MaxSound& operator=(const MaxSound&) = delete;

  // The player's file in this folder, or an empty path.
  static std::filesystem::path Find(const std::filesystem::path& folder);

  // Returns at once; the file is read on a thread of its own.
  void Play(const std::filesystem::path& folder);
  void Stop();
  // Waits for the file to be read. Whether the system then took the sound.
  bool Took() {
    if (thread_.joinable()) thread_.join();
    return took_;
  }

 private:
  // Native: max_sound_win32.cpp and max_sound_pengvin.cpp.
  bool Begin(const std::filesystem::path& file);
  void End();

  std::thread thread_;
  bool took_ = false;
  // Windows plays from here, so it stays until the sound has been stopped.
  std::vector<std::uint8_t> wav_;
};
