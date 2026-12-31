#include "menu_controller.hpp"

#include "menu_canvas.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <thread>

// The settings screen as a small window of our own above the game's, so it
// needs no other mod and touches neither the game nor its graphics.
struct IngameMenuRuntime::Ui {
  explicit Ui(IngameMenuRuntime* menu) : owner(menu) {}

  struct Window;
  void ThreadMain();

  IngameMenuRuntime* owner;
  HMODULE module = nullptr;
  HANDLE stop_event = nullptr;
  std::thread thread;
};

namespace {

using race_ai::menu::Action;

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

}  // namespace

// The window and what is on it. Lives on the screen's own thread.
struct IngameMenuRuntime::Ui::Window {
  explicit Window(IngameMenuRuntime* menu) : owner(menu), controller(menu) {}

  IngameMenuRuntime* owner;
  HMODULE module = nullptr;
  HWND handle = nullptr;
  HWND game = nullptr;
  RECT game_area{};
  float scale = 1.0f;
  Controller controller;
  bool dirty = false;
  KeptKeys keys;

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
          self->controller.Press(x, y);
          self->dirty = true;
          return 0;
        case WM_MOUSEMOVE:
          if ((wide & MK_LBUTTON) != 0) {
            self->controller.Drag(x, y);
            self->dirty = true;
          }
          return 0;
        case WM_LBUTTONUP:
          self->controller.Release();
          ReleaseCapture();
          return 0;
        default:
          break;
      }
    }
    return DefWindowProcW(window, message, wide, param);
  }

  bool Create() {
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
    controller.Reset();
    if (!Show()) return false;
    owner->open_.store(true, std::memory_order_release);
    keys.Hold(module);
    // For the mouse, which the game holds while it is in front.
    SetForegroundWindow(handle);
    return true;
  }

  void Close() {
    if (!owner->open()) return;
    owner->open_.store(false, std::memory_order_release);
    keys.LetGo();
    controller.Release();
    const bool give_back = GetForegroundWindow() == handle;
    ShowWindow(handle, SW_HIDE);
    if (give_back && IsWindow(game)) SetForegroundWindow(game);
  }

  // Draws the screen and puts it in the middle of the game's picture.
  bool Show() {
    const float width = static_cast<float>(game_area.right - game_area.left);
    const float height = static_cast<float>(game_area.bottom - game_area.top);
    // The top edge is that of the tallest it gets, like the scale.
    scale = Controller::ScaleFor(width, height);
    const int w = static_cast<int>(std::lround(race_ai::menu::kPanelW * scale));
    const int h = static_cast<int>(std::lround(
        race_ai::menu::PanelHeight(controller.screen()) * scale));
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
        race_ai::menu::Draw(controller.screen(), RACE_AI_PROBE_VERSION,
                            &canvas);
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

IngameMenuRuntime::IngameMenuRuntime() : ui_(std::make_unique<Ui>(this)) {}

IngameMenuRuntime::~IngameMenuRuntime() {
  // At process end the thread is gone already; joining it here could hang.
  if (ui_->thread.joinable()) ui_->thread.detach();
}

bool IngameMenuRuntime::Start(race_ai::probe::platform::ModuleHandle module,
                              std::string* error) {
  if (started()) return true;
  ui_->module = static_cast<HMODULE>(module);
  ui_->stop_event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
  if (ui_->stop_event == nullptr) {
    if (error) *error = "no event";
    return false;
  }
  try {
    ui_->thread = std::thread([this] { ui_->ThreadMain(); });
  } catch (...) {
    CloseHandle(ui_->stop_event);
    ui_->stop_event = nullptr;
    if (error) *error = "no thread";
    return false;
  }
  started_.store(true, std::memory_order_release);
  return true;
}

void IngameMenuRuntime::Stop() {
  if (!started()) return;
  SetEvent(ui_->stop_event);
  ui_->thread.join();
  CloseHandle(ui_->stop_event);
  ui_->stop_event = nullptr;
  started_.store(false, std::memory_order_release);
}

void IngameMenuRuntime::Ui::ThreadMain() {
  ULONG_PTR gdi = 0;
  const Gdiplus::GdiplusStartupInput input;
  if (Gdiplus::GdiplusStartup(&gdi, &input, nullptr) != Gdiplus::Ok) return;
  {
    Window window(owner);
    window.module = module;
    if (window.Create()) {
      owner->ready_.store(true, std::memory_order_release);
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
            1, &stop_event, FALSE, owner->open() ? 15 : 30, QS_ALLINPUT);
        if (woke == WAIT_OBJECT_0) break;
        MSG message;
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE) != FALSE) {
          DispatchMessageW(&message);
        }
        const std::uint64_t now = race_ai::probe::platform::NowMs();
        const HWND front = GetForegroundWindow();
        const bool here = Ours(front);
        window.keys.Finish(false);
        const bool toggled = toggle.Hit(now) && here;
        if (!owner->open()) {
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
              window.controller.Act(b.action);
              window.dirty = true;
            }
          }
        }
        if (window.controller.NoticeReport()) window.dirty = true;
        if (EqualRect(&area, &window.game_area) == FALSE) {
          window.game_area = area;
          window.dirty = true;
        }
        if (window.dirty) window.Show();
      }
      owner->ready_.store(false, std::memory_order_release);
      window.Close();
      window.controller.StopSound();
      window.keys.Finish(true);
      DestroyWindow(window.handle);
    }
    UnregisterClassW(kClassName, module);
  }
  Gdiplus::GdiplusShutdown(gdi);
}
