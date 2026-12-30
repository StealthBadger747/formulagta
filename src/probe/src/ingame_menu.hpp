#pragma once

#include "race_ai/core/live_menu.hpp"
#include "race_ai/probe/platform.hpp"

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

// The F12 settings screen. On Windows it is a small layered window of our own
// above the game's; on Linux/PengVIn it uses the host overlay and input
// callbacks. It owns only the screen, its keys and saving; applying the
// settings remains in WorkerMain so there is one configuration authority.
class IngameMenuRuntime final {
 public:
  IngameMenuRuntime();
  ~IngameMenuRuntime();
  IngameMenuRuntime(const IngameMenuRuntime&) = delete;
  IngameMenuRuntime& operator=(const IngameMenuRuntime&) = delete;

  void SetStoragePath(const std::filesystem::path& path);
  void SetSnapshot(const race_ai::core::LiveMenuConfig& snapshot);
  void SetDefaults(const race_ai::core::LiveMenuConfig& defaults);
  // Which course is being raced and who is driving it.
  void SetCourseStatus(const std::string& status);

  // The player wants races recorded for a problem report. Off at every start.
  [[nodiscard]] bool report_wanted() const noexcept {
    return report_wanted_.load(std::memory_order_acquire);
  }
  // Recording ends by itself when the file is as big as a report may be.
  void EndReport() { report_wanted_.store(false, std::memory_order_release); }
  // How it stands with that, for the line at the bottom.
  void SetReportStatus(const std::string& status, bool failed);

  // Starts and stops the screen's UI. Not from DllMain.
  bool Start(race_ai::probe::platform::ModuleHandle module, std::string* error);
  void Stop();

  // Its thread/UI is up and listens for the key.
  [[nodiscard]] bool ready() const noexcept {
    return ready_.load(std::memory_order_acquire);
  }
  [[nodiscard]] bool started() const noexcept {
    return started_.load(std::memory_order_acquire);
  }
  [[nodiscard]] bool open() const noexcept {
    return open_.load(std::memory_order_acquire);
  }
  [[nodiscard]] std::uint64_t saves() const noexcept {
    return saves_.load(std::memory_order_acquire);
  }

#if RACE_AI_LINUX
  // PengVIn host callbacks (HUD, script, input and shutdown threads).
  void OnHostTick();
  void OnHostOverlay(const pengvin_overlay_t* surface);
  bool OnHostKey(std::uint8_t vk, bool down, std::uint16_t repeats,
                 std::uint8_t modifiers);
  bool OnHostMouse(std::uint8_t buttons, std::int32_t dx, std::int32_t dy,
                   std::int32_t wheel);
  void OnHostShutdown();
#endif

 private:
#if RACE_AI_WINDOWS
  struct Window;
  void ThreadMain();
#endif
  bool SaveState(const race_ai::core::LiveMenuConfig& state);
  race_ai::core::LiveMenuConfig Snapshot() const;
  race_ai::core::LiveMenuConfig Defaults() const;
  std::string CourseStatus() const;
  std::filesystem::path StoragePath() const;
  std::string ReportStatus() const;
  bool ReportFailed() const;

  mutable std::mutex state_lock_;
  race_ai::core::LiveMenuConfig snapshot_{};
  race_ai::core::LiveMenuConfig defaults_{};
  std::string course_status_;
  std::filesystem::path storage_path_;
  std::string report_status_;
  bool report_failed_ = false;

  race_ai::probe::platform::ModuleHandle module_ = nullptr;
  std::thread thread_;
#if RACE_AI_WINDOWS
  HANDLE stop_event_ = nullptr;
#endif
  std::atomic<bool> ready_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> open_{false};
  std::atomic<std::uint64_t> saves_{0};
  std::atomic<bool> report_wanted_{false};
  std::atomic<std::uint64_t> report_news_{0};

#if RACE_AI_LINUX
  struct LinuxState;
  void LinuxOpen();
  void LinuxClose();
  void LinuxChangeLocked(const race_ai::core::LiveMenuConfig& next);
  void LinuxTellReportLocked();
  std::unique_ptr<LinuxState> linux_;
#endif
};
