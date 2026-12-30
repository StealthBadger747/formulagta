#include "ingame_menu.hpp"

#include "max_sound.hpp"
#include "menu_view.hpp"

#if RACE_AI_WINDOWS
#include "menu_canvas.hpp"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

namespace {

namespace platform = race_ai::probe::platform;
using race_ai::menu::Action;
using race_ai::menu::Screen;

constexpr char kReadyText[] =
    "Changes are saved and work at once, even in a race.";

#if RACE_AI_WINDOWS

constexpr wchar_t kClassName[] = L"RaceAiSettingsScreen";

bool Ours(HWND window) {
  DWORD process = 0;
  if (window != nullptr) GetWindowThreadProcessId(window, &process);
  return process == GetCurrentProcessId();
}

// The game hears the keyboard even while this screen is in front, so Esc would
// open its menu too. While the screen is open, and only then, the few keys it
// uses are kept for it. All others, the driving keys among them, go on to the
// game. Nothing is stored but whether each of these keys is down.
class KeptKeys {
 public:
  static constexpr std::array<int, 9> kCodes{
      VK_UP, VK_DOWN, VK_LEFT, VK_RIGHT, VK_RETURN, 'R', VK_ESCAPE, VK_BACK,
      VK_F12};

  // Called on the thread that also runs the screen's messages.
  bool Hold(HMODULE module) {
    letting_go_ = false;
    for (std::size_t i = 0; i < kCodes.size(); ++i) {
      down_[i] = taps_[i] = false;
      if (!taken_[i]) {
        early_[i] = (GetAsyncKeyState(kCodes[i]) & 0x8000) != 0;
      }
    }
    if (hook_ != nullptr) return true;
    hook_ = SetWindowsHookExW(WH_KEYBOARD_LL, &KeptKeys::Proc, module, 0);
    return hook_ != nullptr;
  }
  // Takes no more keys. The one that closed the screen is still kept until it
  // is let go, or the game would hear the end of it; see Finish.
  void LetGo() { letting_go_ = true; }
  void Finish(bool now) {
    if (hook_ == nullptr || !letting_go_) return;
    const bool busy = std::any_of(taken_.begin(), taken_.end(),
                                  [](bool taken) { return taken; });
    if (busy && !now) return;
    UnhookWindowsHookEx(hook_);
    hook_ = nullptr;
    taken_.fill(false);
  }
  [[nodiscard]] static bool holding() {
    return hook_ != nullptr && !letting_go_;
  }

  // As GetAsyncKeyState, for a key that is being kept.
  static SHORT State(int code) {
    for (std::size_t i = 0; i < kCodes.size(); ++i) {
      if (kCodes[i] != code) continue;
      const bool tapped = taps_[i];
      taps_[i] = false;
      return static_cast<SHORT>((down_[i] ? 0x8000 : 0) | (tapped ? 1 : 0));
    }
    return 0;
  }

 private:
  static LRESULT CALLBACK Proc(int code, WPARAM what, LPARAM param) {
    if (code == HC_ACTION) {
      const auto* key = reinterpret_cast<const KBDLLHOOKSTRUCT*>(param);
      for (std::size_t i = 0; i < kCodes.size(); ++i) {
        if (static_cast<DWORD>(kCodes[i]) != key->vkCode) continue;
        const bool press = what == WM_KEYDOWN || what == WM_SYSKEYDOWN;
        if (press) {
          // With Alt, Ctrl or the Windows key it is a shortcut, not for here.
          if (!taken_[i] && (early_[i] || letting_go_ || Shortcut() ||
                             !Ours(GetForegroundWindow()))) {
            break;
          }
          if (!down_[i]) taps_[i] = true;
          down_[i] = taken_[i] = true;
          return 1;
        }
        // A key pressed before the screen opened is let go in the game.
        early_[i] = false;
        if (!taken_[i]) break;
        down_[i] = taken_[i] = false;
        return 1;
      }
    }
    return CallNextHookEx(nullptr, code, what, param);
  }
  static bool Shortcut() {
    for (const int code : {VK_MENU, VK_CONTROL, VK_LWIN, VK_RWIN}) {
      if ((GetAsyncKeyState(code) & 0x8000) != 0) return true;
    }
    return false;
  }

  static inline HHOOK hook_ = nullptr;
  static inline bool letting_go_ = false;
  static inline std::array<bool, 9> early_{};
  static inline std::array<bool, 9> down_{};
  static inline std::array<bool, 9> taps_{};
  static inline std::array<bool, 9> taken_{};
};

// One key of the screen: pressed now, or held long enough to repeat.
class Key {
 public:
  Key(int code, bool repeats) : code_(code), repeats_(repeats) {}
  // Forgets the key until it has been let go.
  void Ignore() { ignore_ = true; }
  bool Hit(std::uint64_t now) {
    const SHORT state =
        KeptKeys::holding() ? KeptKeys::State(code_) : GetAsyncKeyState(code_);
    // The low bit also catches a tap between two looks.
    const bool down = (state & 0x8000) != 0;
    const bool tapped = (state & 0x0001) != 0;
    if (ignore_) {
      ignore_ = down;
      was_down_ = down;
      return false;
    }
    const bool pressed = (down && !was_down_) || (tapped && !down && !was_down_);
    was_down_ = down;
    if (pressed) {
      next_repeat_ = now + 350;
      return true;
    }
    if (down && repeats_ && now >= next_repeat_) {
      next_repeat_ = now + 85;
      return true;
    }
    return false;
  }

 private:
  int code_;
  bool repeats_;
  bool was_down_ = false;
  bool ignore_ = false;
  std::uint64_t next_repeat_ = 0;
};

#endif  // RACE_AI_WINDOWS

}  // namespace

// The Windows window and what is on it. Lives on the screen's own thread.
#if RACE_AI_WINDOWS
struct IngameMenuRuntime::Window {
  IngameMenuRuntime* owner = nullptr;
  HWND handle = nullptr;
  HWND game = nullptr;
  RECT game_area{};
  float scale = 1.0f;
  Screen screen;
  bool dirty = false;
  bool dragging = false;
  std::uint64_t report_seen = 0;
  KeptKeys keys;
  MaxSound sound;

  static LRESULT CALLBACK Proc(HWND window, UINT message, WPARAM wide,
                               LPARAM param) {
    auto* self = reinterpret_cast<Window*>(
        GetWindowLongPtrW(window, GWLP_USERDATA));
    if (message == WM_NCCREATE) {
      SetWindowLongPtrW(
          window, GWLP_USERDATA,
          reinterpret_cast<LONG_PTR>(
              reinterpret_cast<CREATESTRUCTW*>(param)->lpCreateParams));
    }
    if (self != nullptr) {
      const float x = static_cast<float>(static_cast<short>(LOWORD(param))) /
                      self->scale;
      const float y = static_cast<float>(static_cast<short>(HIWORD(param))) /
                      self->scale;
      switch (message) {
        case WM_CLOSE:
          self->Close();
          return 0;
        case WM_LBUTTONDOWN:
          SetCapture(window);
          self->dragging = race_ai::menu::RowAt(self->screen, x, y) >= 0;
          self->Change(race_ai::menu::Click(&self->screen, x, y, false,
                                            self->owner->Defaults()));
          return 0;
        case WM_MOUSEMOVE:
          if (self->dragging && (wide & MK_LBUTTON) != 0) {
            self->Change(race_ai::menu::Click(&self->screen, x, y, true,
                                              self->owner->Defaults()));
          }
          return 0;
        case WM_LBUTTONUP:
          self->dragging = false;
          ReleaseCapture();
          return 0;
        default:
          break;
      }
    }
    return DefWindowProcW(window, message, wide, param);
  }

  bool Create(HMODULE module) {
    WNDCLASSEXW type{};
    type.cbSize = sizeof(type);
    type.lpfnWndProc = &Window::Proc;
    type.hInstance = module;
    type.hCursor =
        LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));  // the arrow
    type.lpszClassName = kClassName;
    if (RegisterClassExW(&type) == 0 &&
        GetLastError() != ERROR_CLASS_ALREADY_EXISTS) {
      return false;
    }
    handle = CreateWindowExW(WS_EX_LAYERED | WS_EX_TOPMOST | WS_EX_TOOLWINDOW,
                             kClassName, L"Formula GTA settings", WS_POPUP, 0, 0, 1,
                             1, nullptr, nullptr, module, this);
    return handle != nullptr;
  }

  // Where the game's picture is now; false when it is not on the screen.
  bool ReadArea(RECT* area) const {
    if (!IsWindow(game) || IsIconic(game)) return false;
    RECT client{};
    POINT corner{0, 0};
    if (GetClientRect(game, &client) == FALSE ||
        ClientToScreen(game, &corner) == FALSE) {
      return false;
    }
    *area = {corner.x, corner.y, corner.x + client.right,
             corner.y + client.bottom};
    return client.right > 200 && client.bottom > 150;
  }

  bool Open(HWND front) {
    game = front;
    if (!ReadArea(&game_area)) return false;
    const bool tweaks_open = screen.tweaks_open;
    screen = Screen{};
    screen.tweaks_open = tweaks_open;
    screen.state = owner->Snapshot();
    screen.course = owner->CourseStatus();
    screen.status = kReadyText;
    screen.recording = owner->report_wanted();
    if (screen.recording) TellReport();
    if (!Show()) return false;
    owner->open_.store(true, std::memory_order_release);
    keys.Hold(owner->module_);
    // For the mouse, which the game holds while it is in front.
    SetForegroundWindow(handle);
    return true;
  }

  void Close() {
    if (!owner->open()) return;
    owner->open_.store(false, std::memory_order_release);
    keys.LetGo();
    dragging = false;
    const bool give_back = GetForegroundWindow() == handle;
    ShowWindow(handle, SW_HIDE);
    if (give_back && IsWindow(game)) SetForegroundWindow(game);
  }

  // Says how it stands with the recording for a report.
  void TellReport() {
    report_seen = owner->report_news_.load(std::memory_order_acquire);
    screen.recording = owner->report_wanted();
    screen.status = owner->ReportStatus();
    screen.status_is_error = owner->ReportFailed();
    dirty = true;
  }

  void Change(const race_ai::core::LiveMenuConfig& next) {
    const auto& now = screen.state;
    dirty = true;
    if (screen.recording != owner->report_wanted()) {
      owner->report_wanted_.store(screen.recording, std::memory_order_release);
      screen.status_is_error = false;
      screen.status = screen.recording ? "Starting to record..."
                                       : "Packing the report...";
      return;
    }
    if (next.enabled == now.enabled && next.skill == now.skill &&
        next.extra_speed == now.extra_speed &&
        next.aggression == now.aggression &&
        next.native_catchup_disabled == now.native_catchup_disabled) {
      return;
    }
    screen.status_is_error = !owner->SaveState(next);
    if (screen.status_is_error) {
      screen.status = "Could not save. The old settings still apply.";
    } else {
      const bool was = now.enabled && now.extra_speed;
      const bool is = next.enabled && next.extra_speed;
      screen.state = next;
      screen.status = "Saved.";
      if (is && !was) {
        sound.Play(owner->StoragePath().parent_path());
      }
      if (was && !is) sound.Stop();
    }
  }

  // Draws the screen and puts it in the middle of the game's picture.
  bool Show() {
    const float width = static_cast<float>(game_area.right - game_area.left);
    const float height = static_cast<float>(game_area.bottom - game_area.top);
    // The scale and the top edge are those of the tallest it gets, so that
    // nothing jumps when the sliders fold out.
    scale = std::min({height / 1080.0f,
                      height * 0.96f / race_ai::menu::kPanelMaxH,
                      width * 0.96f / race_ai::menu::kPanelW});
    const int w = static_cast<int>(std::lround(race_ai::menu::kPanelW * scale));
    const int h = static_cast<int>(std::lround(race_ai::menu::PanelHeight(screen) * scale));
    HDC desk = GetDC(nullptr);
    HDC memory = CreateCompatibleDC(desk);
    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(info.bmiHeader);
    info.bmiHeader.biWidth = w;
    info.bmiHeader.biHeight = -h;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;
    void* pixels = nullptr;
    HBITMAP bitmap =
        CreateDIBSection(desk, &info, DIB_RGB_COLORS, &pixels, nullptr, 0);
    bool shown = false;
    if (bitmap != nullptr && memory != nullptr) {
      {
        Gdiplus::Bitmap picture(w, h, w * 4, PixelFormat32bppPARGB,
                                static_cast<BYTE*>(pixels));
        race_ai::menu::GdiCanvas canvas(&picture, scale);
        race_ai::menu::Draw(screen, RACE_AI_PROBE_VERSION, &canvas);
      }
      HGDIOBJ old = SelectObject(memory, bitmap);
      POINT to{game_area.left + (static_cast<int>(width) - w) / 2,
               game_area.top +
                   static_cast<int>((height - race_ai::menu::kPanelMaxH * scale) *
                                    0.5f)};
      SIZE size{w, h};
      POINT from{0, 0};
      BLENDFUNCTION blend{AC_SRC_OVER, 0, 255, AC_SRC_ALPHA};
      shown = UpdateLayeredWindow(handle, desk, &to, &size, memory, &from, 0,
                                  &blend, ULW_ALPHA) != FALSE;
      SelectObject(memory, old);
      if (shown) {
        SetWindowPos(handle, HWND_TOPMOST, 0, 0, 0, 0,
                     SWP_NOMOVE | SWP_NOSIZE | SWP_SHOWWINDOW | SWP_NOACTIVATE);
      }
    }
    if (bitmap != nullptr) DeleteObject(bitmap);
    if (memory != nullptr) DeleteDC(memory);
    ReleaseDC(nullptr, desk);
    dirty = false;
    return shown;
  }
};
#else  // RACE_AI_LINUX

namespace {

constexpr std::uint32_t kBlockAllTitleInput =
    PENGVIN_BLOCK_KEYBOARD | PENGVIN_BLOCK_ALL_PAD | PENGVIN_BLOCK_MOUSE;

struct MenuLayout {
  float scale = 1.0f;
  float x = 0.0f;
  float y = 0.0f;
};

MenuLayout LayoutFor(float width, float height) {
  MenuLayout layout;
  if (!(width > 1.0f) || !(height > 1.0f) || !std::isfinite(width) ||
      !std::isfinite(height)) {
    return layout;
  }
  layout.scale = std::min({height / 1080.0f,
                           height * 0.96f / race_ai::menu::kPanelMaxH,
                           width * 0.96f / race_ai::menu::kPanelW});
  if (!(layout.scale > 0.001f)) layout.scale = 1.0f;
  layout.x = (width - race_ai::menu::kPanelW * layout.scale) * 0.5f;
  layout.y = (height - race_ai::menu::kPanelMaxH * layout.scale) * 0.5f;
  return layout;
}

class OverlayCanvas final : public race_ai::menu::Canvas {
 public:
  OverlayCanvas(const pengvin_overlay_t* surface, const MenuLayout& layout)
      : surface_(surface), layout_(layout) {}

  void Rect(float x, float y, float w, float h,
            std::uint32_t rgba) override {
    const float left = std::round((layout_.x + x * layout_.scale));
    const float top = std::round((layout_.y + y * layout_.scale));
    const float width = std::max(
        1.0f, std::round((layout_.x + (x + w) * layout_.scale)) - left);
    const float height = std::max(
        1.0f, std::round((layout_.y + (y + h) * layout_.scale)) - top);
    const float r = static_cast<float>((rgba >> 24) & 0xffu) / 255.0f;
    const float g = static_cast<float>((rgba >> 16) & 0xffu) / 255.0f;
    const float b = static_cast<float>((rgba >> 8) & 0xffu) / 255.0f;
    const float a = static_cast<float>(rgba & 0xffu) / 255.0f;
    if (surface_->rect != nullptr) {
      surface_->rect(surface_->ctx, left, top, width, height, r, g, b, a,
                     0.0f);
    }
  }

  void Text(const char* text, float x, float y, float size,
            std::uint32_t rgba, int align, bool /*bold*/) override {
    if (text == nullptr || surface_->text == nullptr) return;
    const float pixels = size * layout_.scale;
    float scale = surface_->height > 0.0f
                      ? pixels * 1080.0f / surface_->height
                      : layout_.scale;
    scale = std::clamp(scale, 0.25f, 16.0f);
    const float r = static_cast<float>((rgba >> 24) & 0xffu) / 255.0f;
    const float g = static_cast<float>((rgba >> 16) & 0xffu) / 255.0f;
    const float b = static_cast<float>((rgba >> 8) & 0xffu) / 255.0f;
    const float a = static_cast<float>(rgba & 0xffu) / 255.0f;
    const pengvin_utf8_t value{
        reinterpret_cast<const std::uint8_t*>(text), std::strlen(text)};
    surface_->text(surface_->ctx, layout_.x + x * layout_.scale,
                   layout_.y + y * layout_.scale, value, scale, r, g, b, a,
                   align);
  }

 private:
  const pengvin_overlay_t* surface_;
  MenuLayout layout_;
};

}  // namespace

struct IngameMenuRuntime::LinuxState {
  std::mutex mutex;
  Screen screen;
  bool dragging = false;
  bool left_down = false;
  std::uint64_t report_seen = 0;
  std::uint32_t output_width = 0;
  std::uint32_t output_height = 0;
  MaxSound sound;
};

#endif  // RACE_AI_WINDOWS

IngameMenuRuntime::IngameMenuRuntime() {
#if RACE_AI_LINUX
  linux_ = std::make_unique<LinuxState>();
#endif
}

IngameMenuRuntime::~IngameMenuRuntime() {
#if RACE_AI_WINDOWS
  // At process end the thread is gone already; joining it here could hang.
  if (thread_.joinable()) thread_.detach();
#else
  Stop();
#endif
}

void IngameMenuRuntime::SetStoragePath(const std::filesystem::path& path) {
  std::lock_guard<std::mutex> lock(state_lock_);
  storage_path_ = path;
}

void IngameMenuRuntime::SetSnapshot(
    const race_ai::core::LiveMenuConfig& snapshot) {
  std::lock_guard<std::mutex> lock(state_lock_);
  snapshot_ = snapshot;
}

void IngameMenuRuntime::SetDefaults(
    const race_ai::core::LiveMenuConfig& defaults) {
  std::lock_guard<std::mutex> lock(state_lock_);
  defaults_ = defaults;
}

void IngameMenuRuntime::SetReportStatus(const std::string& status,
                                        bool failed) {
  std::lock_guard<std::mutex> lock(state_lock_);
  report_status_ = status.substr(0, 90);
  report_failed_ = failed;
  report_news_.fetch_add(1, std::memory_order_acq_rel);
}

void IngameMenuRuntime::SetCourseStatus(const std::string& status) {
  std::lock_guard<std::mutex> lock(state_lock_);
  course_status_ = status.substr(0, 90);
}

race_ai::core::LiveMenuConfig IngameMenuRuntime::Snapshot() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return snapshot_;
}

race_ai::core::LiveMenuConfig IngameMenuRuntime::Defaults() const {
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

std::string IngameMenuRuntime::ReportStatus() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return report_status_;
}

bool IngameMenuRuntime::ReportFailed() const {
  std::lock_guard<std::mutex> lock(state_lock_);
  return report_failed_;
}

bool IngameMenuRuntime::Start(platform::ModuleHandle module,
                              std::string* error) {
#if RACE_AI_WINDOWS
  if (thread_.joinable()) return true;
  module_ = module;
  stop_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
  if (stop_event_ == nullptr) {
    if (error) *error = "no event";
    return false;
  }
  try {
    thread_ = std::thread([this] { ThreadMain(); });
  } catch (...) {
    CloseHandle(stop_event_);
    stop_event_ = nullptr;
    if (error) *error = "no thread";
    return false;
  }
  started_.store(true, std::memory_order_release);
  return true;
#else
  (void)error;
  if (started()) return true;
  module_ = module;
  started_.store(true, std::memory_order_release);
  ready_.store(true, std::memory_order_release);
  return true;
#endif
}

void IngameMenuRuntime::Stop() {
#if RACE_AI_WINDOWS
  if (!thread_.joinable()) {
    started_.store(false, std::memory_order_release);
    return;
  }
  SetEvent(stop_event_);
  thread_.join();
  CloseHandle(stop_event_);
  stop_event_ = nullptr;
  started_.store(false, std::memory_order_release);
  ready_.store(false, std::memory_order_release);
#else
  LinuxClose();
  ready_.store(false, std::memory_order_release);
  started_.store(false, std::memory_order_release);
  if (linux_) {
    std::lock_guard<std::mutex> lock(linux_->mutex);
    linux_->sound.Stop();
  }
#endif
}

bool IngameMenuRuntime::SaveState(const race_ai::core::LiveMenuConfig& state) {
  const std::filesystem::path path = StoragePath();
  if (path.empty()) return false;

  const std::string json = race_ai::core::SerializeLiveMenuStorage(state);
  if (!platform::WriteFileAtomic(path, json.data(), json.size())) {
    return false;
  }
  SetSnapshot(state);
  saves_.fetch_add(1, std::memory_order_acq_rel);
  return true;
}

#if RACE_AI_WINDOWS
void IngameMenuRuntime::ThreadMain() {
  ULONG_PTR gdi = 0;
  const Gdiplus::GdiplusStartupInput input;
  if (Gdiplus::GdiplusStartup(&gdi, &input, nullptr) != Gdiplus::Ok) {
    started_.store(false, std::memory_order_release);
    return;
  }
  {
    Window window;
    window.owner = this;
    if (window.Create(module_)) {
      ready_.store(true, std::memory_order_release);
      Key toggle(VK_F12, false);
      struct Bound {
        Key key;
        Action action;
      };
      Bound bound[] = {{Key(VK_UP, true), Action::kUp},
                       {Key(VK_DOWN, true), Action::kDown},
                       {Key(VK_LEFT, true), Action::kLeft},
                       {Key(VK_RIGHT, true), Action::kRight},
                       {Key(VK_RETURN, false), Action::kEnter},
                       {Key('R', false), Action::kReset}};
      Key close[] = {Key(VK_ESCAPE, false), Key(VK_BACK, false)};
      std::uint64_t away_since = 0;
      for (;;) {
        const DWORD woke = MsgWaitForMultipleObjects(
            1, &stop_event_, FALSE, open() ? 15 : 30, QS_ALLINPUT);
        if (woke == WAIT_OBJECT_0) break;
        MSG message;
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE) != FALSE) {
          DispatchMessageW(&message);
        }
        const std::uint64_t now = platform::NowMs();
        const HWND front = GetForegroundWindow();
        const bool here = Ours(front);
        window.keys.Finish(false);
        const bool toggled = toggle.Hit(now) && here;
        if (!open()) {
          if (toggled && front != window.handle && window.Open(front)) {
            // Keys already held belong to the game.
            for (Bound& b : bound) b.key.Ignore();
            for (Key& k : close) k.Ignore();
            away_since = 0;
          }
          continue;
        }
        // Another program in front for a moment: the screen goes away with the
        // game.
        if (here) {
          away_since = 0;
        } else if (away_since == 0) {
          away_since = now;
        }
        RECT area{};
        if (toggled || !window.ReadArea(&area) ||
            (away_since != 0 && now - away_since > 400)) {
          window.Close();
          continue;
        }
        if (here) {
          bool closing = false;
          for (Key& k : close) closing = k.Hit(now) || closing;
          if (closing) {
            window.Close();
            continue;
          }
          for (Bound& b : bound) {
            if (b.key.Hit(now)) {
              window.Change(race_ai::menu::Apply(&window.screen, b.action,
                                                 Defaults()));
            }
          }
        }
        if (report_news_.load(std::memory_order_acquire) !=
            window.report_seen) {
          window.TellReport();
        }
        if (EqualRect(&area, &window.game_area) == FALSE) {
          window.game_area = area;
          window.dirty = true;
        }
        if (window.dirty) window.Show();
      }
      ready_.store(false, std::memory_order_release);
      window.Close();
      window.sound.Stop();
      window.keys.Finish(true);
      DestroyWindow(window.handle);
    }
    UnregisterClassW(kClassName, module_);
  }
  Gdiplus::GdiplusShutdown(gdi);
}

#else

void IngameMenuRuntime::LinuxOpen() {
  if (!started() || open()) return;
  const race_ai::core::LiveMenuConfig snapshot = Snapshot();
  const std::string course = CourseStatus();
  const bool recording = report_wanted();
  {
    std::lock_guard<std::mutex> lock(linux_->mutex);
    const bool tweaks_open = linux_->screen.tweaks_open;
    linux_->screen = Screen{};
    linux_->screen.tweaks_open = tweaks_open;
    linux_->screen.state = snapshot;
    linux_->screen.course = course;
    linux_->screen.status = kReadyText;
    linux_->screen.recording = recording;
    linux_->dragging = false;
    linux_->left_down = false;
    linux_->report_seen = report_news_.load(std::memory_order_acquire);
    if (recording) LinuxTellReportLocked();
  }
  const pengvin_host_api_t* host = platform::Host();
  if (host == nullptr) return;
  if (host->input.focus != nullptr &&
      !host->input.focus(host->input.ctx, true)) {
    // Another mod's UI owns input; leave this screen closed.
    return;
  }
  open_.store(true, std::memory_order_release);
  if (host->input.set_cursor_visible != nullptr) {
    host->input.set_cursor_visible(host->input.ctx, true);
  }
  if (host->input.block_title != nullptr) {
    host->input.block_title(host->input.ctx, kBlockAllTitleInput);
  }
}

void IngameMenuRuntime::LinuxClose() {
  if (!open()) return;
  open_.store(false, std::memory_order_release);
  if (linux_) {
    std::lock_guard<std::mutex> lock(linux_->mutex);
    linux_->dragging = false;
    linux_->left_down = false;
  }
  const pengvin_host_api_t* host = platform::Host();
  if (host != nullptr) {
    if (host->input.set_cursor_visible != nullptr) {
      host->input.set_cursor_visible(host->input.ctx, false);
    }
    if (host->input.focus != nullptr) {
      host->input.focus(host->input.ctx, false);
    }
  }
}

void IngameMenuRuntime::LinuxTellReportLocked() {
  Screen& screen = linux_->screen;
  linux_->report_seen = report_news_.load(std::memory_order_acquire);
  screen.recording = report_wanted();
  screen.status = ReportStatus();
  screen.status_is_error = ReportFailed();
}

void IngameMenuRuntime::LinuxChangeLocked(
    const race_ai::core::LiveMenuConfig& next) {
  Screen& screen = linux_->screen;
  const auto& now = screen.state;
  if (screen.recording != report_wanted()) {
    report_wanted_.store(screen.recording, std::memory_order_release);
    screen.status_is_error = false;
    screen.status = screen.recording ? "Starting to record..."
                                     : "Packing the report...";
    return;
  }
  if (next.enabled == now.enabled && next.skill == now.skill &&
      next.extra_speed == now.extra_speed &&
      next.aggression == now.aggression &&
      next.native_catchup_disabled == now.native_catchup_disabled) {
    return;
  }
  screen.status_is_error = !SaveState(next);
  if (screen.status_is_error) {
    screen.status = "Could not save. The old settings still apply.";
  } else {
    const bool was = now.enabled && now.extra_speed;
    const bool is = next.enabled && next.extra_speed;
    screen.state = next;
    screen.status = "Saved.";
    if (is && !was) {
      linux_->sound.Play(StoragePath().parent_path());
    }
    if (was && !is) linux_->sound.Stop();
  }
}

void IngameMenuRuntime::OnHostTick() {
  if (!started() || !open() || !linux_) return;
  const pengvin_host_api_t* host = platform::Host();
  if (host != nullptr && host->input.block_title != nullptr) {
    host->input.block_title(host->input.ctx, kBlockAllTitleInput);
  }
  std::lock_guard<std::mutex> lock(linux_->mutex);
  if (linux_->report_seen != report_news_.load(std::memory_order_acquire)) {
    LinuxTellReportLocked();
  }
}

void IngameMenuRuntime::OnHostOverlay(const pengvin_overlay_t* surface) {
  if (surface == nullptr || !started() || !open() || !linux_) return;
  const pengvin_host_api_t* host = platform::Host();
  if (host != nullptr && host->input.block_title != nullptr) {
    host->input.block_title(host->input.ctx, kBlockAllTitleInput);
  }
  Screen screen;
  MenuLayout layout;
  {
    std::lock_guard<std::mutex> lock(linux_->mutex);
    screen = linux_->screen;
    layout = LayoutFor(surface->width, surface->height);
    linux_->output_width = static_cast<std::uint32_t>(surface->width);
    linux_->output_height = static_cast<std::uint32_t>(surface->height);
  }
  OverlayCanvas canvas(surface, layout);
  race_ai::menu::Draw(screen, RACE_AI_PROBE_VERSION, &canvas);
}

bool IngameMenuRuntime::OnHostKey(std::uint8_t vk, bool down,
                                  std::uint16_t repeats,
                                  std::uint8_t modifiers) {
  if (!started() || !linux_) return false;
  if (!open()) {
    if (down && repeats == 0 && vk == PENGVIN_VK_F12 &&
        (modifiers & (PENGVIN_MOD_CTRL | PENGVIN_MOD_ALT)) == 0) {
      LinuxOpen();
      return true;
    }
    return false;
  }
  if (!down) return true;
  if ((vk == PENGVIN_VK_F12) && repeats == 0 &&
      (modifiers & (PENGVIN_MOD_CTRL | PENGVIN_MOD_ALT)) == 0) {
    LinuxClose();
    return true;
  }
  if ((vk == PENGVIN_VK_ESCAPE || vk == PENGVIN_VK_BACK) && repeats == 0) {
    LinuxClose();
    return true;
  }
  Action action;
  bool valid = true;
  switch (vk) {
    case PENGVIN_VK_UP:
      action = Action::kUp;
      break;
    case PENGVIN_VK_DOWN:
      action = Action::kDown;
      break;
    case PENGVIN_VK_LEFT:
      action = Action::kLeft;
      break;
    case PENGVIN_VK_RIGHT:
      action = Action::kRight;
      break;
    case PENGVIN_VK_RETURN:
      if (repeats != 0) return true;
      action = Action::kEnter;
      break;
    case 'R':
      if (repeats != 0) return true;
      action = Action::kReset;
      break;
    default:
      valid = false;
      break;
  }
  if (!valid) return true;
  std::lock_guard<std::mutex> lock(linux_->mutex);
  const race_ai::core::LiveMenuConfig next = race_ai::menu::Apply(
      &linux_->screen, action, Defaults());
  LinuxChangeLocked(next);
  return true;
}

bool IngameMenuRuntime::OnHostMouse(std::uint8_t buttons, std::int32_t /*dx*/,
                                    std::int32_t /*dy*/,
                                    std::int32_t /*wheel*/) {
  if (!started() || !open() || !linux_) return false;
  const pengvin_host_api_t* host = platform::Host();
  if (host == nullptr) return true;
  float pointer_x = 0.0f;
  float pointer_y = 0.0f;
  const bool has_pointer =
      host->input.pointer_pos != nullptr &&
      host->input.pointer_pos(&pointer_x, &pointer_y);
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  if (host->memory_ext.output_size != nullptr) {
    host->memory_ext.output_size(host->memory_ext.ctx, &width, &height);
  }
  const bool left = (buttons & PENGVIN_MOUSE_LEFT) != 0;
  std::lock_guard<std::mutex> lock(linux_->mutex);
  if (width == 0 || height == 0) {
    width = linux_->output_width;
    height = linux_->output_height;
  }
  const MenuLayout layout =
      LayoutFor(static_cast<float>(width), static_cast<float>(height));
  const float design_x =
      has_pointer ? (pointer_x - layout.x) / layout.scale : 0.0f;
  const float design_y =
      has_pointer ? (pointer_y - layout.y) / layout.scale : 0.0f;
  Screen& screen = linux_->screen;
  const bool pressed = left && !linux_->left_down;
  linux_->left_down = left;
  if (pressed && has_pointer) {
    const int row = race_ai::menu::RowAt(screen, design_x, design_y);
    linux_->dragging = row >= 0;
    const race_ai::core::LiveMenuConfig next = race_ai::menu::Click(
        &screen, design_x, design_y, false, Defaults());
    LinuxChangeLocked(next);
  } else if (left && linux_->dragging && has_pointer) {
    const race_ai::core::LiveMenuConfig next = race_ai::menu::Click(
        &screen, design_x, design_y, true, Defaults());
    LinuxChangeLocked(next);
  }
  if (!left) linux_->dragging = false;
  return true;
}

void IngameMenuRuntime::OnHostShutdown() { Stop(); }

#endif  // RACE_AI_WINDOWS
