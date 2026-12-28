#pragma once

#include "menu_view.hpp"

#include <windows.h>
#include <objidl.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

namespace Gdiplus {
using std::max;
using std::min;
}  // namespace Gdiplus
#include <gdiplus.h>

namespace race_ai::menu {

// Draws the settings screen into a picture with GDI+. Scale 1 is a 1080-line
// screen.
class GdiCanvas final : public Canvas {
 public:
  GdiCanvas(Gdiplus::Bitmap* target, float scale)
      : graphics_(target), scale_(scale) {
    graphics_.SetTextRenderingHint(Gdiplus::TextRenderingHintAntiAliasGridFit);
    graphics_.SetSmoothingMode(Gdiplus::SmoothingModeNone);
    graphics_.SetPixelOffsetMode(Gdiplus::PixelOffsetModeHalf);
    graphics_.Clear(Gdiplus::Color(0, 0, 0, 0));
  }

  void Rect(float x, float y, float w, float h, std::uint32_t rgba) override {
    const Gdiplus::SolidBrush brush(ToColor(rgba));
    // Whole pixels, and at least one, so that thin lines stay visible.
    const float left = std::round(x * scale_);
    const float top = std::round(y * scale_);
    const float width = std::max(1.0f, std::round((x + w) * scale_) - left);
    const float height = std::max(1.0f, std::round((y + h) * scale_) - top);
    graphics_.FillRectangle(&brush, left, top, width, height);
  }

  void Text(const char* text, float x, float y, float size, std::uint32_t rgba,
            int align, bool bold) override {
    wchar_t wide[160] = {};
    if (MultiByteToWideChar(CP_UTF8, 0, text, -1, wide, 159) <= 0) return;
    const Gdiplus::Font font(L"Segoe UI", size * scale_,
                             bold ? Gdiplus::FontStyleBold
                                  : Gdiplus::FontStyleRegular,
                             Gdiplus::UnitPixel);
    Gdiplus::StringFormat format(Gdiplus::StringFormat::GenericTypographic());
    format.SetFormatFlags(format.GetFormatFlags() |
                          Gdiplus::StringFormatFlagsNoWrap |
                          Gdiplus::StringFormatFlagsNoClip);
    format.SetAlignment(align == 2   ? Gdiplus::StringAlignmentFar
                        : align == 1 ? Gdiplus::StringAlignmentCenter
                                     : Gdiplus::StringAlignmentNear);
    const Gdiplus::SolidBrush brush(ToColor(rgba));
    graphics_.DrawString(wide, -1, &font,
                         Gdiplus::PointF(x * scale_, y * scale_), &format,
                         &brush);
  }

 private:
  static Gdiplus::Color ToColor(std::uint32_t rgba) {
    return Gdiplus::Color(static_cast<BYTE>(rgba), static_cast<BYTE>(rgba >> 24),
                          static_cast<BYTE>(rgba >> 16),
                          static_cast<BYTE>(rgba >> 8));
  }

  Gdiplus::Graphics graphics_;
  float scale_;
};

}  // namespace race_ai::menu
