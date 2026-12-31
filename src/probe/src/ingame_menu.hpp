#pragma once

#include "race_ai/core/live_menu.hpp"
#include "race_ai/probe/platform.hpp"

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>

// The F12 settings screen. It owns only the screen, its keys and saving;
// applying the settings remains in the worker so there is one configuration
// authority. What the screen does is in ingame_menu.cpp, the same everywhere.
// How it gets onto the display is the Ui: a small window of our own above the
// game's on Windows, the host's overlay with PengVIn.
class IngameMenuRuntime final {
 public:
  struct Ui;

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

  // Starts and stops the Ui. Not from DllMain.
  bool Start(race_ai::probe::platform::ModuleHandle module, std::string* error);
  void Stop();

  // The Ui is up and listens for the key.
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
  // For the host's callbacks, which know what it is.
  [[nodiscard]] Ui& ui() noexcept { return *ui_; }

 private:
  class Controller;  // menu_controller.hpp

  struct ReportStatus {
    std::string text;
    bool failed = false;
  };

  bool SaveState(const race_ai::core::LiveMenuConfig& state);
  race_ai::core::LiveMenuConfig Snapshot() const;
  race_ai::core::LiveMenuConfig Defaults() const;
  std::string CourseStatus() const;
  std::filesystem::path StoragePath() const;
  ReportStatus Report() const;

  mutable std::mutex state_lock_;
  race_ai::core::LiveMenuConfig snapshot_{};
  race_ai::core::LiveMenuConfig defaults_{};
  std::string course_status_;
  std::filesystem::path storage_path_;
  ReportStatus report_;

  std::atomic<bool> ready_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> open_{false};
  std::atomic<std::uint64_t> saves_{0};
  std::atomic<bool> report_wanted_{false};
  std::atomic<std::uint64_t> report_news_{0};

  std::unique_ptr<Ui> ui_;
};
