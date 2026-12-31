#pragma once

#include "menu_controller.hpp"
#include "pengvin_mod.h"

#include <cstdint>
#include <mutex>

// The settings screen on PengVIn's overlay. The host calls the On functions,
// each on a thread of its own choosing.
struct IngameMenuRuntime::Ui {
  explicit Ui(IngameMenuRuntime* menu) : owner(menu), controller(menu) {}

  void OnTick();
  void OnOverlay(const pengvin_overlay_t* surface);
  // True if the key or the mouse was for the screen.
  bool OnKey(std::uint8_t vk, bool down, std::uint16_t repeats,
             std::uint8_t modifiers);
  bool OnMouse(std::uint8_t buttons);

  void Open();
  void Close();

  IngameMenuRuntime* owner;
  std::mutex mutex;  // For all that follows.
  Controller controller;
  bool left_down = false;
};
