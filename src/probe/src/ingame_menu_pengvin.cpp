#include "ingame_menu_pengvin.hpp"

#include "pengvin_host.hpp"

#include <algorithm>
#include <cmath>

namespace {

using race_ai::menu::Action;
using race_ai::menu::Screen;
using race_ai::probe::pengvin::Host;

// Lapses after a frame, so it is asked for again as long as the screen is open.
void KeepInputFromGame() {
  Host()->input.block_title(
      Host()->input.ctx,
      PENGVIN_BLOCK_KEYBOARD | PENGVIN_BLOCK_ALL_PAD | PENGVIN_BLOCK_MOUSE);
}

// Where the panel is on the overlay.
struct Layout {
  float scale = 0.0f;
  float x = 0.0f;
  float y = 0.0f;

  Layout(float scale_for_size, float width, float height)
      : scale(scale_for_size),
        x((width - race_ai::menu::kPanelW * scale) * 0.5f),
        y((height - race_ai::menu::kPanelMaxH * scale) * 0.5f) {}
};

struct Colour {
  float r, g, b, a;

  explicit Colour(std::uint32_t rgba)
      : r(static_cast<float>(rgba >> 24) / 255.0f),
        g(static_cast<float>((rgba >> 16) & 0xffu) / 255.0f),
        b(static_cast<float>((rgba >> 8) & 0xffu) / 255.0f),
        a(static_cast<float>(rgba & 0xffu) / 255.0f) {}
};

class OverlayCanvas final : public race_ai::menu::Canvas {
 public:
  OverlayCanvas(const pengvin_overlay_t* surface, const Layout& layout)
      : surface_(surface), layout_(layout) {}

  void Rect(float x, float y, float w, float h, std::uint32_t rgba) override {
    const float left = std::round(layout_.x + x * layout_.scale);
    const float top = std::round(layout_.y + y * layout_.scale);
    const float right = std::round(layout_.x + (x + w) * layout_.scale);
    const float bottom = std::round(layout_.y + (y + h) * layout_.scale);
    const Colour c(rgba);
    surface_->rect(surface_->ctx, left, top, std::max(1.0f, right - left),
                   std::max(1.0f, bottom - top), c.r, c.g, c.b, c.a, 0.0f);
  }

  void Text(const char* text, float x, float y, float size, std::uint32_t rgba,
            int align, bool /*bold*/) override {
    // The host's scale is for a 1080-line screen.
    const float scale = std::clamp(
        size * layout_.scale * 1080.0f / surface_->height, 0.25f, 16.0f);
    const Colour c(rgba);
    surface_->text(surface_->ctx, layout_.x + x * layout_.scale,
                   layout_.y + y * layout_.scale,
                   race_ai::probe::pengvin::Utf8(text), scale, c.r, c.g, c.b,
                   c.a, align);
  }

 private:
  const pengvin_overlay_t* surface_;
  Layout layout_;
};

}  // namespace

IngameMenuRuntime::IngameMenuRuntime() : ui_(std::make_unique<Ui>(this)) {}

IngameMenuRuntime::~IngameMenuRuntime() = default;

bool IngameMenuRuntime::Start(race_ai::probe::platform::ModuleHandle,
                              std::string*) {
  started_.store(true, std::memory_order_release);
  ready_.store(true, std::memory_order_release);
  return true;
}

void IngameMenuRuntime::Stop() {
  ready_.store(false, std::memory_order_release);
  started_.store(false, std::memory_order_release);
  ui_->Close();
  std::lock_guard<std::mutex> lock(ui_->mutex);
  ui_->controller.StopSound();
}

void IngameMenuRuntime::Ui::Open() {
  const pengvin_input_api_t& input = Host()->input;
  // Refused while the screen of another mod has the input.
  if (!input.focus(input.ctx, true)) return;
  {
    std::lock_guard<std::mutex> lock(mutex);
    controller.Reset();
    left_down = false;
  }
  owner->open_.store(true, std::memory_order_release);
  input.set_cursor_visible(input.ctx, true);
  KeepInputFromGame();
}

void IngameMenuRuntime::Ui::Close() {
  if (!owner->open_.exchange(false, std::memory_order_acq_rel)) return;
  const pengvin_input_api_t& input = Host()->input;
  input.set_cursor_visible(input.ctx, false);
  input.focus(input.ctx, false);
}

void IngameMenuRuntime::Ui::OnTick() {
  if (!owner->open()) return;
  KeepInputFromGame();
  std::lock_guard<std::mutex> lock(mutex);
  controller.NoticeReport();
}

void IngameMenuRuntime::Ui::OnOverlay(const pengvin_overlay_t* surface) {
  if (!owner->open() || !(surface->width > 1.0f) || !(surface->height > 1.0f)) {
    return;
  }
  KeepInputFromGame();
  Screen screen;
  {
    std::lock_guard<std::mutex> lock(mutex);
    screen = controller.screen();
  }
  OverlayCanvas canvas(
      surface, Layout(Controller::ScaleFor(surface->width, surface->height),
                      surface->width, surface->height));
  race_ai::menu::Draw(screen, RACE_AI_PROBE_VERSION, &canvas);
}

bool IngameMenuRuntime::Ui::OnKey(std::uint8_t vk, bool down,
                                  std::uint16_t repeats,
                                  std::uint8_t modifiers) {
  const bool pressed = down && repeats == 0;
  const bool toggled =
      pressed && vk == PENGVIN_VK_F12 &&
      (modifiers & (PENGVIN_MOD_CTRL | PENGVIN_MOD_ALT)) == 0;
  if (!owner->open()) {
    if (!toggled || !owner->started()) return false;
    Open();
    return true;
  }
  if (toggled ||
      (pressed && (vk == PENGVIN_VK_ESCAPE || vk == PENGVIN_VK_BACK))) {
    Close();
    return true;
  }
  const auto act = [this](Action action) {
    std::lock_guard<std::mutex> lock(mutex);
    controller.Act(action);
  };
  // The arrows repeat while they are held.
  if (down && vk == PENGVIN_VK_UP) act(Action::kUp);
  if (down && vk == PENGVIN_VK_DOWN) act(Action::kDown);
  if (down && vk == PENGVIN_VK_LEFT) act(Action::kLeft);
  if (down && vk == PENGVIN_VK_RIGHT) act(Action::kRight);
  if (pressed && vk == PENGVIN_VK_RETURN) act(Action::kEnter);
  if (pressed && vk == PENGVIN_VK_R) act(Action::kReset);
  return true;
}

bool IngameMenuRuntime::Ui::OnMouse(std::uint8_t buttons) {
  if (!owner->open()) return false;
  float x = 0.0f;
  float y = 0.0f;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  // The pointer is in pixels of the game's picture, not of the overlay.
  Host()->memory_ext.output_size(Host()->memory_ext.ctx, &width, &height);
  const bool on_screen =
      Host()->input.pointer_pos(&x, &y) && width != 0 && height != 0;
  const bool left = (buttons & PENGVIN_MOUSE_LEFT) != 0;
  std::lock_guard<std::mutex> lock(mutex);
  const bool pressed = left && !left_down;
  left_down = left;
  if (!left) controller.Release();
  if (!left || !on_screen) return true;
  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  const Layout layout(Controller::ScaleFor(w, h), w, h);
  x = (x - layout.x) / layout.scale;
  y = (y - layout.y) / layout.scale;
  if (pressed) {
    controller.Press(x, y);
  } else {
    controller.Drag(x, y);
  }
  return true;
}
