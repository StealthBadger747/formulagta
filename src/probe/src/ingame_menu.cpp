#include "ingame_menu.hpp"

#include "menu_controller.hpp"

using race_ai::core::LiveMenuConfig;
using race_ai::menu::Screen;

void IngameMenuRuntime::SetStoragePath(const std::filesystem::path& path) {
  std::lock_guard<std::mutex> lock(state_lock_);
  storage_path_ = path;
}

void IngameMenuRuntime::SetSnapshot(const LiveMenuConfig& snapshot) {
  std::lock_guard<std::mutex> lock(state_lock_);
  snapshot_ = snapshot;
}

void IngameMenuRuntime::SetDefaults(const LiveMenuConfig& defaults) {
  std::lock_guard<std::mutex> lock(state_lock_);
  defaults_ = defaults;
}

void IngameMenuRuntime::SetReportStatus(const std::string& status,
                                        bool failed) {
  {
    std::lock_guard<std::mutex> lock(state_lock_);
    report_ = {status.substr(0, 90), failed};
  }
  report_news_.fetch_add(1, std::memory_order_acq_rel);
}

void IngameMenuRuntime::SetCourseStatus(const std::string& status) {
  std::lock_guard<std::mutex> lock(state_lock_);
  course_status_ = status.substr(0, 90);
}

LiveMenuConfig IngameMenuRuntime::Snapshot() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return snapshot_;
}

LiveMenuConfig IngameMenuRuntime::Defaults() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return defaults_;
}

std::string IngameMenuRuntime::CourseStatus() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return course_status_;
}

std::filesystem::path IngameMenuRuntime::StoragePath() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return storage_path_;
}

IngameMenuRuntime::ReportStatus IngameMenuRuntime::Report() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return report_;
}

bool IngameMenuRuntime::SaveState(const LiveMenuConfig& state) {
  const std::filesystem::path path = StoragePath();
  if (path.empty()) return false;
  const std::string json = race_ai::core::SerializeLiveMenuStorage(state);
  if (!race_ai::probe::platform::WriteFileAtomic(path, json.data(),
                                                 json.size())) {
    return false;
  }
  SetSnapshot(state);
  saves_.fetch_add(1, std::memory_order_acq_rel);
  return true;
}

void IngameMenuRuntime::Controller::Reset() {
  const bool tweaks_open = screen_.tweaks_open;
  screen_ = Screen{};
  screen_.tweaks_open = tweaks_open;
  screen_.state = owner_->Snapshot();
  screen_.course = owner_->CourseStatus();
  screen_.status = "Changes are saved and work at once, even in a race.";
  screen_.recording = owner_->report_wanted();
  dragging_ = false;
  if (screen_.recording) TellReport();
}

void IngameMenuRuntime::Controller::Act(race_ai::menu::Action action) {
  Change(race_ai::menu::Apply(&screen_, action, owner_->Defaults()));
}

void IngameMenuRuntime::Controller::Press(float x, float y) {
  dragging_ = race_ai::menu::RowAt(screen_, x, y) >= 0;
  Change(race_ai::menu::Click(&screen_, x, y, false, owner_->Defaults()));
}

void IngameMenuRuntime::Controller::Drag(float x, float y) {
  if (!dragging_) return;
  Change(race_ai::menu::Click(&screen_, x, y, true, owner_->Defaults()));
}

bool IngameMenuRuntime::Controller::NoticeReport() {
  if (owner_->report_news_.load(std::memory_order_acquire) == report_seen_) {
    return false;
  }
  TellReport();
  return true;
}

void IngameMenuRuntime::Controller::TellReport() {
  report_seen_ = owner_->report_news_.load(std::memory_order_acquire);
  const ReportStatus report = owner_->Report();
  screen_.recording = owner_->report_wanted();
  screen_.status = report.text;
  screen_.status_is_error = report.failed;
}

void IngameMenuRuntime::Controller::Change(const LiveMenuConfig& next) {
  const LiveMenuConfig now = screen_.state;
  if (screen_.recording != owner_->report_wanted()) {
    owner_->report_wanted_.store(screen_.recording, std::memory_order_release);
    screen_.status_is_error = false;
    screen_.status = screen_.recording ? "Starting to record..."
                                       : "Packing the report...";
    return;
  }
  if (next.enabled == now.enabled && next.skill == now.skill &&
      next.extra_speed == now.extra_speed &&
      next.aggression == now.aggression &&
      next.native_catchup_disabled == now.native_catchup_disabled) {
    return;
  }
  screen_.status_is_error = !owner_->SaveState(next);
  if (screen_.status_is_error) {
    screen_.status = "Could not save. The old settings still apply.";
    return;
  }
  screen_.state = next;
  screen_.status = "Saved.";
  const bool was = now.enabled && now.extra_speed;
  const bool is = next.enabled && next.extra_speed;
  if (is && !was) sound_.Play(owner_->StoragePath().parent_path());
  if (was && !is) sound_.Stop();
}
