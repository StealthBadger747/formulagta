#pragma once

#include "ingame_menu.hpp"
#include "max_sound.hpp"
#include "menu_view.hpp"

#include <algorithm>
#include <cstdint>

// What a key or the mouse does to the open screen, and what comes of it. Not
// locked: a Ui that is called on several threads has to do that.
class IngameMenuRuntime::Controller final {
 public:
  explicit Controller(IngameMenuRuntime* owner) : owner_(owner) {}

  // The screen as it is when it opens.
  void Reset();
  void Act(race_ai::menu::Action action);
  // Places are on the panel, in the pixels of menu_view.hpp.
  void Press(float x, float y);
  void Drag(float x, float y);
  void Release() { dragging_ = false; }
  // Shows news about the recording for a report. False if there are none.
  bool NoticeReport();
  void StopSound() { sound_.Stop(); }

  [[nodiscard]] const race_ai::menu::Screen& screen() const { return screen_; }

  // The scale at which the screen fits. It is that of the tallest it gets, so
  // that nothing jumps when the sliders fold out.
  static float ScaleFor(float width, float height) {
    return std::min({height / 1080.0f,
                     height * 0.96f / race_ai::menu::kPanelMaxH,
                     width * 0.96f / race_ai::menu::kPanelW});
  }

 private:
  void TellReport();
  void Change(const race_ai::core::LiveMenuConfig& next);

  IngameMenuRuntime* owner_;
  race_ai::menu::Screen screen_;
  bool dragging_ = false;
  std::uint64_t report_seen_ = 0;
  MaxSound sound_;
};
