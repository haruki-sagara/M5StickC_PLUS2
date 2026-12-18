#pragma once
#include <M5Unified.h>

// Drawing layer: one off-screen canvas, a small theme, and vector icons.
namespace ui {

constexpr int W = 240;
constexpr int H = 135;
constexpr int BAR_H = 20;     // status bar
constexpr int FOOT_H = 17;    // key hint bar
constexpr int BODY_Y = BAR_H;
constexpr int BODY_H = H - BAR_H - FOOT_H;

namespace color {
constexpr uint32_t BG      = 0x0E1116;
constexpr uint32_t PANEL   = 0x1A1F27;
constexpr uint32_t LINE    = 0x2A313C;
constexpr uint32_t TEXT    = 0xE8ECF1;
constexpr uint32_t SUB     = 0x8A94A3;
constexpr uint32_t ACCENT  = 0xFF8A1F;
constexpr uint32_t ON_ACC  = 0x1A1206;
constexpr uint32_t OK      = 0x3DDC97;
constexpr uint32_t WARN    = 0xFFC14D;
constexpr uint32_t BAD     = 0xFF5A5A;
}  // namespace color

enum class Icon : uint8_t { Sensor, Battery, Hat, System, Settings, Power, Mouse, Bluetooth, Cube, Mic };

bool begin();             // allocates the canvas
M5Canvas& c();            // the canvas everything draws into
void present();           // push canvas to the display
void applyRotation(bool flip);

// Fonts
void fontSmall();         // 12 px Japanese
void fontBody();          // 16 px Japanese

// Building blocks
void clear();
void statusBar(const char* title);
// Key hints, e.g. hints("B", "次", "A", "決定", "C", "戻る"); pass nullptr to end early
void hints(const char* k1, const char* l1, const char* k2 = nullptr, const char* l2 = nullptr,
           const char* k3 = nullptr, const char* l3 = nullptr);
void icon(Icon ic, int x, int y, uint32_t col);  // 14x14 box at x,y
void battery(int x, int y, int percent, uint32_t col);
void listRow(int y, int h, bool selected, const char* label, const char* value = nullptr,
             const Icon* ic = nullptr);
void scrollBar(int first, int visible, int total);
void kv(int x, int y, int w, const char* key, const char* value, uint32_t valueColor = color::TEXT);
void toast(const char* msg);   // drawn by the app on top of the frame

}  // namespace ui
