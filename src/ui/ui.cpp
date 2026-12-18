#include "ui.h"
#include "../hw/blehid.h"
#include "../sys/power.h"

namespace ui {
namespace {
M5Canvas s_canvas(&M5.Display);
}

bool begin() {
  s_canvas.setColorDepth(16);
  s_canvas.setPsram(false);  // internal RAM: faster push, 64.8 KB
  if (!s_canvas.createSprite(W, H)) {
    s_canvas.setPsram(true);
    if (!s_canvas.createSprite(W, H)) return false;
  }
  s_canvas.setTextWrap(false);
  return true;
}

M5Canvas& c() { return s_canvas; }

void present() {
  M5.Display.startWrite();
  s_canvas.pushSprite(0, 0);
  M5.Display.endWrite();
}

void applyRotation(bool flip) { M5.Display.setRotation(flip ? 3 : 1); }

void fontSmall() { s_canvas.setFont(&fonts::lgfxJapanGothic_12); s_canvas.setTextSize(1); }
void fontBody() { s_canvas.setFont(&fonts::lgfxJapanGothic_16); s_canvas.setTextSize(1); }

void clear() { s_canvas.fillScreen(color::BG); }

void battery(int x, int y, int pct, uint32_t col) {
  // 22x11 body + 2x5 terminal
  s_canvas.drawRoundRect(x, y, 22, 11, 2, col);
  s_canvas.fillRect(x + 22, y + 3, 2, 5, col);
  int w = (pct * 18 + 50) / 100;
  if (w > 0) s_canvas.fillRect(x + 2, y + 2, w, 7, col);
}

void statusBar(const char* title) {
  s_canvas.fillRect(0, 0, W, BAR_H, color::PANEL);
  s_canvas.drawFastHLine(0, BAR_H - 1, W, color::LINE);
  fontSmall();
  s_canvas.setTextDatum(textdatum_t::middle_left);
  s_canvas.setTextColor(color::TEXT);
  s_canvas.drawString(title, 8, BAR_H / 2);

  int pct = power::batteryPercent();
  uint32_t col = power::lowBattery() ? color::BAD : color::SUB;
  char buf[8];
  snprintf(buf, sizeof(buf), "%d%%", pct);
  s_canvas.setTextDatum(textdatum_t::middle_right);
  s_canvas.setTextColor(col);
  s_canvas.drawString(buf, W - 34, BAR_H / 2);
  battery(W - 30, (BAR_H - 11) / 2, pct, col);
  int leftEdge = W - 34 - s_canvas.textWidth(buf);
  if (power::externalPowerGuess()) {
    // small plug mark left of the percentage
    int px = W - 34 - s_canvas.textWidth(buf) - 10;
    leftEdge = px;
    int py = BAR_H / 2;
    s_canvas.fillRect(px, py - 3, 5, 6, color::OK);
    s_canvas.drawFastHLine(px + 5, py, 3, color::OK);
    s_canvas.drawFastVLine(px + 1, py - 6, 3, color::OK);
    s_canvas.drawFastVLine(px + 3, py - 6, 3, color::OK);
  }
  // Bluetooth: bright when a host is ready, dim while waiting, hidden when off.
  blehid::State bs = blehid::state();
  if (bs != blehid::State::Off) {
    icon(Icon::Bluetooth, leftEdge - 16, (BAR_H - 14) / 2,
         bs == blehid::State::Ready ? color::OK : color::SUB);
  }
}

void hints(const char* k1, const char* l1, const char* k2, const char* l2, const char* k3,
           const char* l3) {
  const int y0 = H - FOOT_H;
  s_canvas.fillRect(0, y0, W, FOOT_H, color::BG);
  s_canvas.drawFastHLine(0, y0, W, color::LINE);
  fontSmall();
  const char* ks[3] = {k1, k2, k3};
  const char* ls[3] = {l1, l2, l3};
  int total = 0, n = 0;
  for (; n < 3 && ks[n]; ++n) total += 14 + 3 + s_canvas.textWidth(ls[n]) + (n ? 12 : 0);
  int x = (W - total) / 2;
  int cy = y0 + FOOT_H / 2 + 1;
  for (int i = 0; i < n; ++i) {
    if (i) x += 12;
    s_canvas.fillRoundRect(x, cy - 6, 14, 13, 3, color::LINE);
    s_canvas.setTextDatum(textdatum_t::middle_center);
    s_canvas.setTextColor(color::TEXT);
    s_canvas.drawString(ks[i], x + 7, cy + 1);
    x += 17;
    s_canvas.setTextDatum(textdatum_t::middle_left);
    s_canvas.setTextColor(color::SUB);
    s_canvas.drawString(ls[i], x, cy + 1);
    x += s_canvas.textWidth(ls[i]);
  }
}

void icon(Icon ic, int x, int y, uint32_t col) {
  auto& g = s_canvas;
  switch (ic) {
    case Icon::Sensor:  // level: circle with center dot and cross
      g.drawCircle(x + 7, y + 7, 6, col);
      g.drawFastHLine(x + 2, y + 7, 11, col);
      g.drawFastVLine(x + 7, y + 2, 11, col);
      g.fillCircle(x + 9, y + 5, 2, col);
      break;
    case Icon::Battery:
      g.drawRoundRect(x, y + 3, 12, 8, 1, col);
      g.fillRect(x + 12, y + 5, 2, 4, col);
      g.fillRect(x + 2, y + 5, 6, 4, col);
      break;
    case Icon::Hat:  // joystick: base + stick + knob
      g.drawRoundRect(x, y + 9, 14, 5, 2, col);
      g.drawFastVLine(x + 7, y + 4, 5, col);
      g.fillCircle(x + 7, y + 3, 3, col);
      break;
    case Icon::System:  // chip
      g.drawRect(x + 3, y + 3, 8, 8, col);
      for (int i = 0; i < 3; ++i) {
        g.drawFastVLine(x + 4 + i * 3, y, 3, col);
        g.drawFastVLine(x + 4 + i * 3, y + 11, 3, col);
        g.drawFastHLine(x, y + 4 + i * 3, 3, col);
        g.drawFastHLine(x + 11, y + 4 + i * 3, 3, col);
      }
      break;
    case Icon::Settings:  // sliders
      for (int i = 0; i < 3; ++i) {
        g.drawFastHLine(x, y + 2 + i * 5, 14, col);
        int kx = x + (i == 0 ? 3 : i == 1 ? 9 : 5);
        g.fillRect(kx, y + i * 5, 3, 5, col);
      }
      break;
    case Icon::Power:
      g.drawArc(x + 7, y + 8, 6, 5, 300, 240, col);
      g.fillRect(x + 6, y, 2, 7, col);
      break;
    case Icon::Mouse:  // body with split buttons
      g.drawRoundRect(x + 3, y, 9, 14, 4, col);
      g.drawFastHLine(x + 3, y + 5, 9, col);
      g.drawFastVLine(x + 7, y, 6, col);
      break;
    case Icon::Bluetooth:  // rune: spine + two arrow heads
      g.drawFastVLine(x + 6, y, 14, col);
      g.drawLine(x + 6, y, x + 10, y + 3, col);
      g.drawLine(x + 10, y + 3, x + 2, y + 10, col);
      g.drawLine(x + 6, y + 13, x + 10, y + 10, col);
      g.drawLine(x + 10, y + 10, x + 2, y + 3, col);
      break;
    case Icon::Mic:  // capsule, cradle, stand
      g.fillRoundRect(x + 5, y, 5, 8, 2, col);
      g.drawArc(x + 7, y + 6, 5, 4, 0, 180, col);
      g.drawFastVLine(x + 7, y + 11, 2, col);
      g.drawFastHLine(x + 4, y + 13, 7, col);
      break;
    case Icon::Cube:  // isometric box: top rhombus + two side faces
      g.drawLine(x + 7, y, x + 13, y + 3, col);
      g.drawLine(x + 13, y + 3, x + 7, y + 6, col);
      g.drawLine(x + 7, y + 6, x + 1, y + 3, col);
      g.drawLine(x + 1, y + 3, x + 7, y, col);
      g.drawFastVLine(x + 1, y + 3, 8, col);
      g.drawFastVLine(x + 13, y + 3, 8, col);
      g.drawFastVLine(x + 7, y + 6, 8, col);
      g.drawLine(x + 1, y + 10, x + 7, y + 13, col);
      g.drawLine(x + 13, y + 10, x + 7, y + 13, col);
      break;
  }
}

void listRow(int y, int h, bool sel, const char* label, const char* value, const Icon* ic) {
  const int x = 4, w = W - 12;
  if (sel) s_canvas.fillRoundRect(x, y + 1, w, h - 2, 5, color::ACCENT);
  uint32_t fg = sel ? color::ON_ACC : color::TEXT;
  int tx = x + 8;
  if (ic) {
    icon(*ic, tx, y + (h - 14) / 2, sel ? color::ON_ACC : color::ACCENT);
    tx += 22;
  }
  fontBody();
  s_canvas.setTextDatum(textdatum_t::middle_left);
  s_canvas.setTextColor(fg);
  s_canvas.drawString(label, tx, y + h / 2 + 1);
  if (value) {
    s_canvas.setTextDatum(textdatum_t::middle_right);
    s_canvas.setTextColor(sel ? color::ON_ACC : color::SUB);
    s_canvas.drawString(value, x + w - 8, y + h / 2 + 1);
  }
}

void scrollBar(int first, int visible, int total) {
  if (total <= visible) return;
  const int x = W - 4, y = BODY_Y + 3, h = BODY_H - 6;
  s_canvas.fillRect(x, y, 2, h, color::LINE);
  int th = h * visible / total;
  if (th < 6) th = 6;
  int ty = y + (h - th) * first / (total - visible);
  s_canvas.fillRect(x, ty, 2, th, color::SUB);
}

void kv(int x, int y, int w, const char* key, const char* value, uint32_t vc) {
  fontSmall();
  s_canvas.setTextDatum(textdatum_t::middle_left);
  s_canvas.setTextColor(color::SUB);
  s_canvas.drawString(key, x, y);
  s_canvas.setTextDatum(textdatum_t::middle_right);
  s_canvas.setTextColor(vc);
  s_canvas.drawString(value, x + w, y);
}

void toast(const char* msg) {
  fontSmall();
  int tw = s_canvas.textWidth(msg) + 20;
  int x = (W - tw) / 2, y = H - FOOT_H - 26;
  s_canvas.fillRoundRect(x, y, tw, 22, 6, color::TEXT);
  s_canvas.setTextDatum(textdatum_t::middle_center);
  s_canvas.setTextColor(color::BG);
  s_canvas.drawString(msg, W / 2, y + 12);
}

}  // namespace ui
