#include "app.h"
#include <M5Unified.h>
#include "config.h"
#include "hw/blehid.h"
#include "hw/extbus.h"
#include "hw/joystick.h"
#include "motion.h"
#include "mouse.h"
#include "nav.h"
#include "sys/diag.h"
#include "sys/power.h"
#include "sys/settings.h"
#include "ui/ui.h"
#include "voice.h"

using namespace ui;

namespace {

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------
void beep() {
  if (settings::get().beep && M5.Speaker.isEnabled()) M5.Speaker.tone(3200, 18);
}

const char* kWeek[] = {"日", "月", "火", "水", "木", "金", "土"};

// Applies the Bluetooth setting at runtime. Safe mode never starts the stack.
void applyBle(bool toastResult) {
  if (diag::safeMode()) {
    if (toastResult) app::toast("セーフモード中は使えません");
    return;
  }
  if (settings::get().ble) blehid::begin(BT_NAME);
  else blehid::setEnabled(false);
}

struct BleLabel {
  const char* text;
  uint32_t col;
};

BleLabel bleLabel() {
  if (diag::safeMode()) return {"無効(セーフ)", color::SUB};
  switch (blehid::state()) {
    case blehid::State::Ready: return {"接続中", color::OK};
    case blehid::State::Connected: return {"接続中…", color::WARN};
    case blehid::State::Advertising: return {"接続待ち", color::ACCENT};
    default: return {"オフ", color::SUB};
  }
}

void fmtUptime(char* buf, size_t n, uint32_t ms) {
  uint32_t s = ms / 1000;
  snprintf(buf, n, "%lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60),
           (unsigned long)(s % 60));
}

// ---------------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------------
Screen* menuScreen();  // defined after the menu table
Screen* mouseScreen();

class HomeScreen : public Screen {
 public:
  const char* name() const override { return "home"; }
  uint8_t navMode() const override { return nav::PRESS; }  // stick press opens the menu
  uint32_t refreshMs() const override { return 500; }
  void onKey(Key k) override {
    if (k == Key::A) app::push(menuScreen());
    if (k == Key::B) app::push(mouseScreen());
  }
  void draw() override {
    clear();
    statusBar(FW_NAME);
    auto& g = c();
    bool rtcOk = false;
    m5::rtc_datetime_t dt;
    if (M5.Rtc.isEnabled() && M5.Rtc.getDateTime(&dt) && dt.date.year >= 2024) rtcOk = true;

    char t[12];
    if (rtcOk) snprintf(t, sizeof(t), "%02d:%02d", dt.time.hours, dt.time.minutes);
    else snprintf(t, sizeof(t), "--:--");
    g.setFont(&fonts::Font7);
    g.setTextSize(1);
    g.setTextDatum(textdatum_t::middle_center);
    g.setTextColor(color::TEXT);
    g.drawString(t, W / 2, BODY_Y + 34);

    fontSmall();
    g.setTextDatum(textdatum_t::middle_center);
    char d[40];
    if (rtcOk) {
      int wd = dt.date.weekDay;
      snprintf(d, sizeof(d), "%04d/%02d/%02d (%s)", dt.date.year, dt.date.month, dt.date.date,
               (wd >= 0 && wd < 7) ? kWeek[wd] : "-");
      g.setTextColor(color::SUB);
    } else {
      snprintf(d, sizeof(d), "時刻が未設定です");
      g.setTextColor(color::WARN);
    }
    g.drawString(d, W / 2, BODY_Y + 70);

    // status chips: HAT on the left, Bluetooth on the right (or one warning)
    int y = BODY_Y + 88;
    if (diag::safeMode() || power::lowBattery()) {
      g.setTextColor(color::BAD);
      g.drawString(diag::safeMode() ? "セーフモード" : "電池残量わずか", W / 2, y);
    } else {
      bool hatOn = joystick::type() != joystick::Type::None;
      g.setTextColor(hatOn ? color::OK : color::SUB);
      g.drawString(hatOn ? "HAT 接続" : "HAT なし", W / 2 - 56, y);
      BleLabel bl = bleLabel();
      int tw = g.textWidth(bl.text);
      int x0 = W / 2 + 56 - (tw + 16) / 2;
      icon(Icon::Bluetooth, x0, y - 7, bl.col);
      g.setTextColor(bl.col);
      g.setTextDatum(textdatum_t::middle_left);
      g.drawString(bl.text, x0 + 16, y);
    }

    hints("A", "メニュー", "B", "マウス");
  }
};

bool g_mouseExitReq = false;  // set by a mouse app's settings ("アプリを終了"), acted on in resume()

// Three mouse apps share this screen and the pointer engine; each uses only its
// own input: body turning (Gyro, air mouse) or the joystick HAT (Stick).
class MouseScreen : public Screen {
 public:
  MouseScreen(mouse::Mode m, const char* id, const char* title, Screen* settings)
      : mode_(m), id_(id), title_(title), settings_(settings) {}
  const char* name() const override { return id_; }
  uint32_t refreshMs() const override { return 1000; }  // status bar / battery
  bool ownsLongC() const override { return true; }      // C held 2 s = exit
  void enter() override {
    activate();
    app::toast("C:設定  C長押し:終了", 2000);
  }
  void resume() override {
    if (g_mouseExitReq) {  // "アプリを終了" in the settings
      g_mouseExitReq = false;
      app::pop();
      return;
    }
    activate();
  }
  bool changed() override {
    if (holdC_) {
      if (!M5.BtnPWR.isPressed()) {
        holdC_ = false;  // let go before 2 s: nothing
      } else if (M5.BtnPWR.pressedFor(EXIT_HOLD_MS)) {
        holdC_ = false;
        app::pop();
        return true;
      }
    }
    if (mouse::chordCount() != chords_) {
      chords_ = mouse::chordCount();
      app::toast("中心を合わせました");
      return true;
    }
    if (const char* n = voice::takeNotice()) {
      app::toast(n);
      return true;
    }
    // Redraw only when something visible changes (the dot moves by a pixel,
    // a button, the source or the link state). A full frame costs ~20 ms.
    constexpr int R = 40 - 8;
    uint32_t sig = (uint32_t)(int8_t)(mouse::vx() * R) & 0xFF;
    sig |= ((uint32_t)(int8_t)(mouse::vy() * R) & 0xFF) << 8;
    sig |= (uint32_t)mouse::buttons() << 16;
    sig |= (uint32_t)mouse::scrolling() << 19;
    sig |= (uint32_t)mouse::source() << 20;
    sig |= (uint32_t)blehid::state() << 24;
    sig |= (uint32_t)voice::state() << 28;
    sig |= (uint32_t)mouse::hanging() << 30;
    if (sig == sig_) return false;
    sig_ = sig;
    return true;
  }
  void leave() override {
    holdC_ = false;
    mouse::setActive(false);
  }
  void onKey(Key k) override {
    // A / B are read directly by the pointer engine (press and hold matter).
    // Recenter is the A+B chord, handled by the engine (B-long is ignored:
    // it fired during long scrolls).
    if ((k == Key::C || k == Key::CLong) && voice::busy()) {  // any button ends the dictation, and only that
      voice::stop();
      return;
    }
    // C: this app's settings (the pointer stops while they are open).
    // C-long arrives after 0.6 s; the app exits once C has been held 2 s.
    if (k == Key::C) {
      mouse::setActive(false);
      app::push(settings_);
    }
    if (k == Key::CLong) {
      holdC_ = true;
      app::toast("押し続けると終了します", 1400);
    }
  }
  void draw() override {
    clear();
    statusBar(title_);
    auto& g = c();
    // input pad
    const int cx = 56, cy = BODY_Y + BODY_H / 2, r = 40;
    bool scroll = mouse::scrolling();
    g.drawRoundRect(cx - r, cy - r, 2 * r, 2 * r, 8, scroll ? color::WARN : color::LINE);
    g.drawFastHLine(cx - r + 4, cy, 2 * r - 8, color::LINE);
    g.drawFastVLine(cx, cy - r + 4, 2 * r - 8, color::LINE);
    uint8_t b = mouse::buttons();
    const bool speak = voice::busy();
    if (speak) {
      icon(Icon::Mic, cx - 7, cy - 7, voice::state() == voice::State::Listening ? color::OK : color::WARN);
    } else if (mouse::source() != mouse::Source::None) {
      g.fillCircle(cx + (int)(mouse::vx() * (r - 8)), cy + (int)(mouse::vy() * (r - 8)), 7,
                   b ? color::OK : scroll ? color::WARN : color::ACCENT);
    } else {
      icon(mode_ == mouse::Mode::Stick ? Icon::Hat : Icon::Mouse, cx - 7, cy - 7, color::SUB);
    }

    const int x = 108, w = 124;
    int y = BODY_Y + 10;
    BleLabel bl = bleLabel();
    kv(x, y, w, "接続", bl.text, bl.col);
    y += 16;
    const bool none = mouse::source() == mouse::Source::None;
    kv(x, y, w, "入力", none ? (mode_ == mouse::Mode::Stick ? "HATなし" : "準備中") : mouse::sourceName(mouse::source()),
       none ? color::WARN : color::TEXT);
    y += 16;
    char v[16];
    if (mode_ == mouse::Mode::Mix) snprintf(v, sizeof(v), "G%u / S%u", settings::get().mouseSpeed + 1, settings::get().stickSpeed + 1);  // G = gyro, S = stick
    else snprintf(v, sizeof(v), "%u / 5", (mode_ == mouse::Mode::Stick ? settings::get().stickSpeed : settings::get().mouseSpeed) + 1);
    kv(x, y, w, "感度", v);
    y += 16;
    const char* st = speak ? "音声入力" : mouse::selecting() ? "選択" : scroll ? "スクロール" : (b & 1) ? "左" : (b & 2) ? "右" : mouse::hanging() ? "吊り下げ中" : "-";
    kv(x, y, w, "操作", st, (b || scroll || speak) ? color::OK : color::SUB);
    y += 18;
    fontSmall();
    g.setTextDatum(textdatum_t::middle_left);
    g.setTextColor(color::SUB);
    if (speak) {
      const voice::State vs = voice::state();
      g.drawString(vs == voice::State::Opening ? "準備しています" : vs == voice::State::Closing ? "終わっています" : "話してください", x, y);
    } else if (none && mode_ == mouse::Mode::Stick) g.drawString("Mini JoyCを付けてください", x, y);
    else if (mode_ == mouse::Mode::Mix && joystick::type() != joystick::Type::None && blehid::ready())
      g.drawString("左右に倒すと選択", x, y);
    else if (mode_ == mouse::Mode::Stick && joystick::type() != joystick::Type::None && blehid::ready())
      g.drawString(mouse::scrollLatched() ? "押し込みで移動に戻る" : "押し込みでスクロール", x, y);
    else if (!blehid::ready() && blehid::state() != blehid::State::Off) g.drawString("PCからペアリング", x, y);
    else g.drawString("A+Bで中心合わせ", x, y);
    if (speak) hints("A", "終了", "B", "終了", "C", "終了");
    else hints("A", mode_ == mouse::Mode::Mix ? "音声" : "左", "B", "右", "C", "設定");
  }

 private:
  static constexpr uint32_t EXIT_HOLD_MS = 2000;
  void activate() {
    mouse::setActive(true, mode_);
    chords_ = mouse::chordCount();
    sig_ = 0xFFFFFFFF;
  }
  uint32_t sig_ = 0xFFFFFFFF;
  uint32_t chords_ = 0;
  bool holdC_ = false;
  mouse::Mode mode_;
  const char* id_;
  const char* title_;
  Screen* settings_;
};

// 3D attitude: a model of the body in the same attitude as the body, seen by a
// viewer standing in front of it (tilt follows gravity; the heading is taken
// on entry and with A), with rotation-gizmo rings for its three axes. The same
// pose goes to the PC viewer (tools/gizmo3d.html) over BLE, or USB serial
// while "orient on" is active.
const uint32_t kAxisCol[3] = {0xFF5A5A, 0x3DDC97, 0x4DA3FF};  // X red, Y green, Z blue

class OrientScreen : public Screen {
 public:
  const char* name() const override { return "orient"; }
  uint32_t refreshMs() const override { return 40; }
  void enter() override { motion::need(motion::NEED_SCREEN, true); }
  void leave() override { motion::need(motion::NEED_SCREEN, false); }
  bool changed() override {
    // Watching while turning the body counts as use: do not dim mid-view.
    if (motion::gyroMag() > 8.0f) input::noteActivity();
    return false;
  }
  void onKey(Key k) override {
    switch (k) {
      case Key::A: motion::zero(); app::toast("向きを合わせました"); break;
      case Key::B: rings_ = !rings_; break;
      case Key::C: app::pop(); break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar("3D 姿勢");
    auto& g = c();
    if (!motion::available()) {
      fontBody();
      g.setTextDatum(textdatum_t::middle_center);
      g.setTextColor(color::BAD);
      g.drawString("IMUが見つかりません", W / 2, BODY_Y + BODY_H / 2);
      hints("C", "戻る");
      return;
    }
    setPose(motion::pose());

    // Gizmo rings behind the body first, then the body, then the front halves.
    if (rings_) drawRings(false);
    drawBody();
    if (rings_) drawRings(true);

    // readout
    float ang[3];
    motion::euler(ang[0], ang[1], ang[2]);
    char v[16];
    const int x = 150, w = 84;
    int y = BODY_Y + 10;
    const char* keys[3] = {"向き", "傾き", "ひねり"};
    for (int i = 0; i < 3; ++i, y += 16) {
      snprintf(v, sizeof(v), "%+d°", (int)lroundf(ang[i]));
      kv(x, y, w, keys[i], v);
    }
    kv(x, y, w, "補正", motion::biasLearned() ? "済" : "静止待ち",
       motion::biasLearned() ? color::OK : color::WARN);
    y += 16;
    // BLE sends all the time while this screen is open (like the mouse).
    const bool ble = motion::sendingBle();
    const bool pc = ble || motion::streaming();
    kv(x, y, w, "PC", pc ? (ble ? "送信中" : "USB") : "未接続", pc ? color::OK : color::SUB);
    hints("A", "向き合わせ", "B", rings_ ? "軸を隠す" : "軸を表示", "C", "戻る");
  }

 private:
  struct V3 { float x, y, z; };
  // Body size in mm (48 x 24 x 13.5); IMU axes: X short, Y long, Z thickness.
  static constexpr float HX = 12.0f, HY = 24.0f, HZ = 6.75f;
  static constexpr float RING = 30.0f;   // gizmo ring radius (mm)
  static constexpr float K = 1.35f;      // px per mm
  static constexpr float CAM = 200.0f;   // camera distance (mm), mild perspective
  static constexpr int CX = 76, CY = BODY_Y + BODY_H / 2;
  float m_[9];
  bool rings_ = true;

  void setPose(const motion::Quat& q) {
    m_[0] = 1 - 2 * (q.y * q.y + q.z * q.z); m_[1] = 2 * (q.x * q.y - q.w * q.z); m_[2] = 2 * (q.x * q.z + q.w * q.y);
    m_[3] = 2 * (q.x * q.y + q.w * q.z); m_[4] = 1 - 2 * (q.x * q.x + q.z * q.z); m_[5] = 2 * (q.y * q.z - q.w * q.x);
    m_[6] = 2 * (q.x * q.z - q.w * q.y); m_[7] = 2 * (q.y * q.z + q.w * q.x); m_[8] = 1 - 2 * (q.x * q.x + q.y * q.y);
  }
  V3 rot(const V3& p) const {
    return {m_[0] * p.x + m_[1] * p.y + m_[2] * p.z, m_[3] * p.x + m_[4] * p.y + m_[5] * p.z,
            m_[6] * p.x + m_[7] * p.y + m_[8] * p.z};
  }
  // View frame (x right, y up, z toward the viewer) -> screen (right, down,
  // out), seen from slightly above so a body lying flat still shows its face.
  static constexpr float TILT_C = 0.8660f, TILT_S = 0.5000f;  // 30 degrees
  static V3 toScreen(const V3& d) {
    float yy = d.y * TILT_C - d.z * TILT_S, zz = d.y * TILT_S + d.z * TILT_C;
    return {d.x, -yy, zz};
  }
  void project(const V3& local, int& sx, int& sy, float* depth = nullptr) const {
    V3 s = toScreen(rot(local));
    float f = CAM / (CAM - s.z);
    sx = CX + (int)lroundf(K * f * s.x);
    sy = CY + (int)lroundf(K * f * s.y);
    if (depth) *depth = s.z;
  }
  static uint32_t shade(uint32_t col, float k) {
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    uint32_t r = (uint32_t)(((col >> 16) & 0xFF) * k), gg = (uint32_t)(((col >> 8) & 0xFF) * k),
             b = (uint32_t)((col & 0xFF) * k);
    return (r << 16) | (gg << 8) | b;
  }
  void quad(const V3* p, uint32_t col) const {
    int x[4], y[4];
    for (int i = 0; i < 4; ++i) project(p[i], x[i], y[i]);
    auto& g = c();
    g.fillTriangle(x[0], y[0], x[1], y[1], x[2], y[2], col);
    g.fillTriangle(x[0], y[0], x[2], y[2], x[3], y[3], col);
  }
  void drawBody() const {
    struct Face { V3 n; int8_t c[4][3]; };
    static const Face faces[6] = {
        {{1, 0, 0}, {{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}}},
        {{-1, 0, 0}, {{-1, -1, -1}, {-1, -1, 1}, {-1, 1, 1}, {-1, 1, -1}}},
        {{0, 1, 0}, {{-1, 1, -1}, {-1, 1, 1}, {1, 1, 1}, {1, 1, -1}}},
        {{0, -1, 0}, {{-1, -1, -1}, {1, -1, -1}, {1, -1, 1}, {-1, -1, 1}}},
        {{0, 0, 1}, {{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}}},
        {{0, 0, -1}, {{-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {1, -1, -1}}},
    };
    const V3 light{-0.40f, -0.50f, 0.77f};  // screen space: from upper left, front
    for (const Face& f : faces) {
      V3 n = toScreen(rot(f.n));
      V3 ctr = toScreen(rot({f.n.x * HX, f.n.y * HY, f.n.z * HZ}));
      // Visible when the face points toward the camera at (0, 0, CAM).
      if (n.x * -ctr.x + n.y * -ctr.y + n.z * (CAM - ctr.z) <= 0) continue;
      float lit = 0.35f + 0.65f * fmaxf(0, n.x * light.x + n.y * light.y + n.z * light.z);
      V3 p[4];
      for (int i = 0; i < 4; ++i) p[i] = {f.c[i][0] * HX, f.c[i][1] * HY, f.c[i][2] * HZ};
      quad(p, shade(color::ACCENT, lit));
      if (f.n.z > 0) {
        // Front face: the display toward the +Y end (status-bar stripe on its
        // top edge, +X) and button A toward the -Y (USB) end.
        const float z = HZ;
        V3 scr[4] = {{-7, -5, z}, {7, -5, z}, {7, 21, z}, {-7, 21, z}};
        quad(scr, shade(0x18202A, lit + 0.2f));
        V3 bar[4] = {{5, -5, z}, {7, -5, z}, {7, 21, z}, {5, 21, z}};
        quad(bar, shade(color::ACCENT, lit));
        V3 btn[4] = {{-5, -19, z}, {5, -19, z}, {5, -11, z}, {-5, -11, z}};
        quad(btn, shade(0xC9CED6, lit));
      }
    }
  }
  void drawRings(bool front) const {
    auto& g = c();
    constexpr int SEG = 40;
    for (int a = 0; a < 3; ++a) {
      uint32_t col = front ? kAxisCol[a] : shade(kAxisCol[a], 0.35f);
      int px = 0, py = 0;
      float pz = 0;
      for (int i = 0; i <= SEG; ++i) {
        float t = i * (2 * PI / SEG), u = RING * cosf(t), w = RING * sinf(t);
        V3 p = a == 0 ? V3{0, u, w} : a == 1 ? V3{u, 0, w} : V3{u, w, 0};
        int sx, sy;
        float z;
        project(p, sx, sy, &z);
        if (i > 0 && ((z + pz) >= 0) == front) g.drawLine(px, py, sx, sy, col);
        px = sx; py = sy; pz = z;
      }
      if (front) {
        // axis label at the tip of the axis the ring turns around
        V3 tip = a == 0 ? V3{RING + 6, 0, 0} : a == 1 ? V3{0, RING + 6, 0} : V3{0, 0, RING + 6};
        int sx, sy;
        project(tip, sx, sy);
        fontSmall();
        g.setTextDatum(textdatum_t::middle_center);
        g.setTextColor(kAxisCol[a]);
        g.drawString(a == 0 ? "X" : a == 1 ? "Y" : "Z", sx, sy);
      }
    }
  }
};

struct MenuItem {
  const char* label;
  Icon icon;
  Screen* target;
};

class ListScreen : public Screen {
 public:
  uint8_t navMode() const override { return nav::LIST; }

 protected:
  int sel_ = 0;
  int first_ = 0;
  static constexpr int ROW_H = 24;
  static constexpr int ROWS = BODY_H / ROW_H;
  virtual int count() const = 0;
  void move(int d) {
    int n = count();
    sel_ = (sel_ + d + n) % n;
    if (sel_ < first_) first_ = sel_;
    if (sel_ >= first_ + ROWS) first_ = sel_ - ROWS + 1;
    app::invalidate();
  }
};

class MenuScreen : public ListScreen {
 public:
  MenuScreen(const MenuItem* items, int n) : items_(items), n_(n) {}
  const char* name() const override { return "menu"; }
  int count() const override { return n_; }
  void onKey(Key k) override {
    switch (k) {
      case Key::B: move(1); break;
      case Key::BLong: move(-1); break;
      case Key::A: app::push(items_[sel_].target); break;
      case Key::C: app::pop(); break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar("メニュー");
    for (int i = 0; i < ROWS && first_ + i < n_; ++i) {
      const MenuItem& it = items_[first_ + i];
      listRow(BODY_Y + 1 + i * ROW_H, ROW_H, first_ + i == sel_, it.label, nullptr, &it.icon);
    }
    scrollBar(first_, ROWS, n_);
    hints("B", "次へ", "A", "決定", "C", "戻る");
  }

 private:
  const MenuItem* items_;
  int n_;
};

class SensorScreen : public Screen {
 public:
  const char* name() const override { return "sensor"; }
  uint32_t refreshMs() const override { return 50; }
  void onKey(Key k) override {
    if (k == Key::C) app::pop();
  }
  void draw() override {
    clear();
    statusBar("センサー");
    auto& g = c();
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    bool ok = motion::available();
    if (ok) {
      motion::accel(ax, ay, az);
      motion::gyro(gx, gy, gz);  // bias-corrected
    }
    // bubble level
    const int cx = 52, cy = BODY_Y + BODY_H / 2, r = 40;
    g.drawCircle(cx, cy, r, color::LINE);
    g.drawCircle(cx, cy, r / 2, color::LINE);
    g.drawFastHLine(cx - r, cy, 2 * r, color::LINE);
    g.drawFastVLine(cx, cy - r, 2 * r, color::LINE);
    float bx = constrain(-ay, -1.0f, 1.0f), by = constrain(-ax, -1.0f, 1.0f);
    float m = sqrtf(bx * bx + by * by);
    if (m > 1) { bx /= m; by /= m; }
    bool level = fabsf(ax) < 0.05f && fabsf(ay) < 0.05f;
    g.fillCircle(cx + (int)(bx * (r - 7)), cy + (int)(by * (r - 7)), 6,
                 level ? color::OK : color::ACCENT);

    char v[16];
    const int x = 104, w = 128;
    int y = BODY_Y + 9;
    if (!ok) {
      kv(x, y, w, "IMU", "未検出", color::BAD);
    } else {
      const char* ak[] = {"加速度 X", "加速度 Y", "加速度 Z"};
      const char* gk[] = {"角速度 X", "角速度 Y", "角速度 Z"};
      float av[] = {ax, ay, az}, gv[] = {gx, gy, gz};
      for (int i = 0; i < 3; ++i, y += 15) {
        snprintf(v, sizeof(v), "%+.2f g", av[i]);
        kv(x, y, w, ak[i], v);
      }
      y += 2;
      for (int i = 0; i < 3; ++i, y += 15) {
        int dps = (int)lroundf(gv[i]);
        snprintf(v, sizeof(v), "%+d dps", dps);
        kv(x, y, w, gk[i], v);
      }
    }
    hints("C", "戻る");
  }
};

class BatteryScreen : public Screen {
 public:
  const char* name() const override { return "battery"; }
  uint32_t refreshMs() const override { return 1000; }
  void onKey(Key k) override {
    if (k == Key::C) app::pop();
  }
  void draw() override {
    clear();
    statusBar("バッテリー");
    auto& g = c();
    int pct = power::batteryPercent(), mv = power::batteryMv();
    char b[24];
    snprintf(b, sizeof(b), "%d%%", pct);
    g.setFont(&fonts::Font4);
    g.setTextSize(1);
    g.setTextDatum(textdatum_t::top_left);
    g.setTextColor(power::lowBattery() ? color::BAD : color::TEXT);
    g.drawString(b, 10, BODY_Y + 8);
    snprintf(b, sizeof(b), "%d.%02d V", mv / 1000, (mv % 1000) / 10);
    kv(10, BODY_Y + 46, 90, "電圧", b);
    kv(10, BODY_Y + 62, 90, "給電", power::externalPowerGuess() ? "外部(推定)" : "電池(推定)",
       power::externalPowerGuess() ? color::OK : color::TEXT);
    kv(10, BODY_Y + 78, 90, "状態", power::lowBattery() ? "残量わずか" : "正常",
       power::lowBattery() ? color::BAD : color::OK);

    // history graph: 3.3 V .. 4.3 V over the last 30 min
    const int gx = 112, gy = BODY_Y + 6, gw = 120, gh = BODY_H - 14;
    g.drawRect(gx, gy, gw, gh, color::LINE);
    for (int i = 1; i < 4; ++i) g.drawFastHLine(gx + 1, gy + gh * i / 4, gw - 2, 0x1E242D);
    size_t n = power::historyCount();
    auto yOf = [&](int v) {
      int yy = gy + gh - 2 - (v - 3300) * (gh - 4) / 1000;
      return constrain(yy, gy + 1, gy + gh - 2);
    };
    for (size_t i = 1; i < n; ++i) {
      int x0 = gx + gw - 1 - (int)(n - i) * (gw - 2) / 180;
      int x1 = gx + gw - 1 - (int)(n - 1 - i) * (gw - 2) / 180;
      g.drawLine(x0, yOf(power::historyAt(i - 1)), x1, yOf(power::historyAt(i)), color::ACCENT);
    }
    fontSmall();
    g.setTextColor(color::SUB);
    g.setTextDatum(textdatum_t::top_left);
    g.drawString("4.3V", gx + 3, gy + 2);
    g.setTextDatum(textdatum_t::bottom_left);
    g.drawString("3.3V  直近30分", gx + 3, gy + gh - 1);
    hints("C", "戻る");
  }
};

class HatScreen : public Screen {
 public:
  const char* name() const override { return "hat"; }
  uint32_t refreshMs() const override {
    return joystick::type() == joystick::Type::None ? 0 : 33;
  }
  void enter() override { rescan(); }
  void onKey(Key k) override {
    switch (k) {
      case Key::A:
        rescan();
        app::toast("再スキャンしました");
        break;
      case Key::B:
        if (joystick::type() != joystick::Type::None) {
          joystick::captureCenter();
          app::toast("中心を記録しました");
        }
        break;
      case Key::C: app::pop(); break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar("HAT / I2C");
    auto& g = c();
    joystick::Type t = joystick::type();
    if (t == joystick::Type::None) {
      fontSmall();
      const Bus buses[] = {Bus::Hat, Bus::Grove, Bus::Internal};
      const char* labels[] = {"HAT (G0/G26)", "Grove (G32/33)", "内部 (G21/22)"};
      for (int i = 0; i < 3; ++i) {
        int y = BODY_Y + 12 + i * 22;
        char v[40];
        fmtList(v, sizeof(v), i);
        kv(10, y, W - 22, labels[i], v, n_[i] > 0 ? color::TEXT : color::SUB);
        (void)buses;
      }
      g.setTextDatum(textdatum_t::middle_center);
      g.setTextColor(color::SUB);
      g.drawString("ジョイスティックHATは未検出", W / 2, BODY_Y + 80);
      hints("A", "再スキャン", "C", "戻る");
      return;
    }
    joystick::State s;
    bool ok = joystick::read(s);
    // crosshair pad
    const int cx = 56, cy = BODY_Y + BODY_H / 2, r = 40;
    g.drawRoundRect(cx - r, cy - r, 2 * r, 2 * r, 8, color::LINE);
    g.drawFastHLine(cx - r + 4, cy, 2 * r - 8, color::LINE);
    g.drawFastVLine(cx, cy - r + 4, 2 * r - 8, color::LINE);
    if (ok) {
      g.fillCircle(cx + (int)(s.x * (r - 8)), cy - (int)(s.y * (r - 8)), 7,
                   s.pressed ? color::OK : color::ACCENT);
    }
    char v[24];
    int x = 108, w = 124, y = BODY_Y + 10;
    kv(x, y, w, "種類", t == joystick::Type::MiniJoyC ? "Mini JoyC" : "Joystick");
    y += 16;
    snprintf(v, sizeof(v), "%+.2f", s.x);
    kv(x, y, w, "X", ok ? v : "-");
    y += 16;
    snprintf(v, sizeof(v), "%+.2f", s.y);
    kv(x, y, w, "Y", ok ? v : "-");
    y += 16;
    snprintf(v, sizeof(v), "%d / %d", s.rawX, s.rawY);
    kv(x, y, w, "生値", ok ? v : "-");
    y += 16;
    kv(x, y, w, "ボタン", !ok ? "-" : s.pressed ? "押下" : "-", s.pressed ? color::OK : color::SUB);
    hints("B", "中心", "A", "再検出", "C", "戻る");
  }

 private:
  uint8_t found_[3][8];
  int n_[3] = {0, 0, 0};
  void rescan() {
    const Bus buses[] = {Bus::Hat, Bus::Grove, Bus::Internal};
    for (int i = 0; i < 3; ++i) n_[i] = extbus::scan(buses[i], found_[i], 8);
    joystick::detect();
    diag::logf("hat screen: scan hat=%d grove=%d int=%d", n_[0], n_[1], n_[2]);
    app::invalidate();
  }
  void fmtList(char* out, size_t n, int bus) {
    if (n_[bus] < 0) { snprintf(out, n, "エラー"); return; }
    if (n_[bus] == 0) { snprintf(out, n, "なし"); return; }
    size_t p = 0;
    out[0] = 0;
    for (int i = 0; i < n_[bus] && p + 6 < n; ++i) {
      p += snprintf(out + p, n - p, "%s0x%02X", i ? " " : "", found_[bus][i]);
    }
  }
};

class SystemScreen : public ListScreen {
 public:
  const char* name() const override { return "system"; }
  uint32_t refreshMs() const override { return 1000; }
  int count() const override { return N; }
  void onKey(Key k) override {
    switch (k) {
      case Key::B: first_ = (first_ + ROWS_KV >= N) ? 0 : first_ + 1; app::invalidate(); break;
      case Key::C: app::pop(); break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar("システム");
    char v[N][28];
    const char* k[N] = {"ファームウェア", "チップ", "CPU", "空きヒープ", "最小ヒープ", "PSRAM空き",
                        "稼働時間", "リセット要因", "起動回数", "連続異常", "ループ平均/最大"};
    snprintf(v[0], 28, "%s %s", FW_NAME, FW_VERSION);
    snprintf(v[1], 28, "ESP32 rev%d", ESP.getChipRevision());
    snprintf(v[2], 28, "%lu MHz", (unsigned long)getCpuFrequencyMhz());
    snprintf(v[3], 28, "%lu B", (unsigned long)ESP.getFreeHeap());
    snprintf(v[4], 28, "%lu B", (unsigned long)ESP.getMinFreeHeap());
    snprintf(v[5], 28, "%lu KB", (unsigned long)(ESP.getFreePsram() / 1024));
    fmtUptime(v[6], 28, millis());
    snprintf(v[7], 28, "%s", diag::resetReasonText());
    snprintf(v[8], 28, "%lu", (unsigned long)diag::bootCount());
    snprintf(v[9], 28, "%u", diag::crashStreak());
    snprintf(v[10], 28, "%lu / %lu us", (unsigned long)diag::loopAvgUs(),
             (unsigned long)diag::loopMaxUs());
    for (int i = 0; i < ROWS_KV && first_ + i < N; ++i) {
      int idx = first_ + i;
      uint32_t col = color::TEXT;
      if (idx == 7 && diag::lastResetAbnormal()) col = color::BAD;
      if (idx == 9 && diag::crashStreak()) col = color::WARN;
      kv(10, BODY_Y + 9 + i * 16, W - 24, k[idx], v[idx], col);
    }
    scrollBar(first_, ROWS_KV, N);
    hints("B", "スクロール", "C", "戻る");
  }

 private:
  static constexpr int N = 11;
  static constexpr int ROWS_KV = 6;
};

class SettingsScreen : public ListScreen {
 public:
  const char* name() const override { return "settings"; }
  int count() const override { return N; }
  void onKey(Key k) override {
    Settings& s = settings::get();
    switch (k) {
      case Key::B: move(1); break;
      case Key::BLong: move(-1); break;
      case Key::A:
        switch (sel_) {
          case 0: s.brightness = (s.brightness + 1) % sizeof(settings::kBrightnessLevels); power::applyBrightness(); break;
          case 1: s.dimAfter = (s.dimAfter + 1) % 4; break;
          case 2: s.offAfter = (s.offAfter + 1) % 4; break;
          case 3: s.autoPowerOff = (s.autoPowerOff + 1) % 4; break;
          case 4: s.flip ^= 1; ui::applyRotation(s.flip); break;
          case 5: s.beep ^= 1; break;
          case 6: s.ble ^= 1; applyBle(true); break;
          case 7: s.menuTilt ^= 1; break;
          case 8:
          case 9: return;  // destructive rows need a long press
        }
        settings::markDirty();
        app::invalidate();
        break;
      case Key::ALong:
        if (sel_ == 8) {
          if (diag::safeMode() || blehid::state() == blehid::State::Off) {
            app::toast("Bluetoothがオフです");
          } else {
            blehid::forgetAll();
            app::toast("ペアリングを解除しました");
          }
        }
        if (sel_ == 9) {
          settings::resetToDefaults();
          ui::applyRotation(settings::get().flip);
          power::applyBrightness();
          applyBle(false);
          app::toast("初期値に戻しました");
        }
        break;
      case Key::C:
        if (settings::saveIfDirty()) app::toast("保存しました");
        app::pop();
        break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar("設定");
    const Settings& s = settings::get();
    char v[N][16];
    snprintf(v[0], 16, "%u / 5", s.brightness + 1);
    secOrNever(v[1], settings::kDimOptions[s.dimAfter], "秒");
    secOrNever(v[2], settings::kScreenOffOptions[s.offAfter], "秒");
    secOrNever(v[3], settings::kAutoPowerOffOptions[s.autoPowerOff], "分");
    snprintf(v[4], 16, "%s", s.flip ? "反転" : "標準");
    snprintf(v[5], 16, "%s", s.beep ? "オン" : "オフ");
    snprintf(v[6], 16, "%s", s.ble ? "オン" : "オフ");
    snprintf(v[7], 16, "%s", s.menuTilt ? "オン" : "オフ");
    snprintf(v[8], 16, "%d台", blehid::bondCount());
    snprintf(v[9], 16, "A長押し");
    const char* labels[N] = {"明るさ", "減光まで", "画面オフまで", "自動電源オフ", "画面の向き", "操作音",
                             "Bluetooth", "振ってメニュー", "ペアリング解除", "初期値に戻す"};
    for (int i = 0; i < ROWS && first_ + i < N; ++i) {
      int idx = first_ + i;
      listRow(BODY_Y + 1 + i * ROW_H, ROW_H, idx == sel_, labels[idx], v[idx]);
    }
    scrollBar(first_, ROWS, N);
    if (sel_ >= 8) hints("B", "次へ", "A", "長押しで実行", "C", "保存");
    else hints("B", "次へ", "A", "変更", "C", "保存");
  }

 private:
  static constexpr int N = 10;
  static void secOrNever(char* out, uint16_t v, const char* unit) {
    if (!v) snprintf(out, 16, "しない");
    else snprintf(out, 16, "%u%s", v, unit);
  }
};

class PowerScreen : public Screen {
 public:
  const char* name() const override { return "power"; }
  void onKey(Key k) override {
    if (k == Key::A) {
      drawOff();
      power::shutdown("user");
    }
    if (k == Key::C) app::pop();
  }
  void draw() override {
    clear();
    statusBar("電源");
    auto& g = c();
    icon(Icon::Power, W / 2 - 7, BODY_Y + 12, color::ACCENT);
    fontBody();
    g.setTextDatum(textdatum_t::middle_center);
    g.setTextColor(color::TEXT);
    g.drawString("電源を切りますか？", W / 2, BODY_Y + 46);
    fontSmall();
    g.setTextColor(color::SUB);
    g.drawString(power::externalPowerGuess() ? "USB給電中は待機状態になります" : "電源ボタン2秒長押しで起動",
                 W / 2, BODY_Y + 70);
    hints("A", "電源を切る", "C", "やめる");
  }

 private:
  void drawOff() {
    clear();
    auto& g = c();
    fontBody();
    g.setTextDatum(textdatum_t::middle_center);
    g.setTextColor(color::SUB);
    g.drawString("電源を切っています", W / 2, H / 2);
    present();
    delay(300);
  }
};

// Settings of one mouse app, opened with C from inside it: sensitivity, up
// side and reversal of each input it uses, and "exit the app" at the bottom.
// The pointer engine is off while this is open (A / B must not click).

class MouseSettingsScreen : public ListScreen {
 public:
  explicit MouseSettingsScreen(mouse::Mode m) : mode_(m) {
    if (m != mouse::Mode::Stick) for (uint8_t r = G_SPEED; r <= G_INVY; ++r) rows_[n_++] = r;
    if (m != mouse::Mode::Gyro) for (uint8_t r = S_SPEED; r <= S_INVY; ++r) rows_[n_++] = r;
    rows_[n_++] = EXIT;
  }
  const char* name() const override { return "mouse-settings"; }
  int count() const override { return n_; }
  void enter() override { sel_ = first_ = 0; }
  void onKey(Key k) override {
    Settings& s = settings::get();
    constexpr uint8_t NS = sizeof(settings::kMouseSpeeds) / sizeof(settings::kMouseSpeeds[0]);
    switch (k) {
      case Key::B: move(1); break;
      case Key::BLong: move(-1); break;
      case Key::A:
        switch (rows_[sel_]) {
          case G_SPEED: s.mouseSpeed = (s.mouseSpeed + 1) % NS; break;
          case G_UP: s.gyroUp = (s.gyroUp + 1) % 4; break;
          case G_INVX: s.gyroInvX ^= 1; break;
          case G_INVY: s.gyroInvY ^= 1; break;
          case S_SPEED: s.stickSpeed = (s.stickSpeed + 1) % NS; break;
          case S_UP: s.stickUp = (s.stickUp + 1) % 4; break;
          case S_INVX: s.stickInvX ^= 1; break;
          case S_INVY: s.stickInvY ^= 1; break;
          case EXIT:
            settings::saveIfDirty();
            g_mouseExitReq = true;
            app::pop();
            return;
        }
        settings::markDirty();
        app::invalidate();
        break;
      case Key::C:
        if (settings::saveIfDirty()) app::toast("保存しました");
        app::pop();
        break;
      default: break;
    }
  }
  void draw() override {
    clear();
    statusBar(mode_ == mouse::Mode::Gyro ? "ジャイロの設定" : mode_ == mouse::Mode::Stick ? "スティックの設定" : "マウスの設定");
    const Settings& s = settings::get();
    static const char* const kUp[4] = {"画面上", "画面右", "画面下", "画面左"};
    const bool both = mode_ == mouse::Mode::Mix;
    for (int i = 0; i < ROWS && first_ + i < n_; ++i) {
      int idx = first_ + i;
      uint8_t r = rows_[idx];
      char label[48], v[16] = "";
      const char* pre = !both ? "" : r <= G_INVY ? "ジャイロ " : "スティック ";
      const char* what = "";
      switch (r) {
        case G_SPEED: what = "感度"; snprintf(v, 16, "%u / 5", s.mouseSpeed + 1); break;
        case G_UP: what = "上向き"; snprintf(v, 16, "%s", kUp[s.gyroUp & 3]); break;
        case G_INVX: what = "左右"; snprintf(v, 16, "%s", s.gyroInvX ? "反転" : "標準"); break;
        case G_INVY: what = "上下"; snprintf(v, 16, "%s", s.gyroInvY ? "反転" : "標準"); break;
        case S_SPEED: what = "感度"; snprintf(v, 16, "%u / 5", s.stickSpeed + 1); break;
        case S_UP: what = "上向き"; snprintf(v, 16, "%s", kUp[s.stickUp & 3]); break;
        case S_INVX: what = "左右"; snprintf(v, 16, "%s", s.stickInvX ? "反転" : "標準"); break;
        case S_INVY: what = "上下"; snprintf(v, 16, "%s", s.stickInvY ? "反転" : "標準"); break;
        case EXIT: pre = ""; what = "アプリを終了"; break;
      }
      snprintf(label, sizeof(label), "%s%s", pre, what);
      listRow(BODY_Y + 1 + i * ROW_H, ROW_H, idx == sel_, label, r == EXIT ? nullptr : v);
    }
    scrollBar(first_, ROWS, n_);
    if (rows_[sel_] == EXIT) hints("B", "次へ", "A", "終了", "C", "戻る");
    else hints("B", "次へ", "A", "変更", "C", "戻る");
  }

 private:
  enum Row : uint8_t { G_SPEED, G_UP, G_INVX, G_INVY, S_SPEED, S_UP, S_INVX, S_INVY, EXIT };
  mouse::Mode mode_;
  uint8_t rows_[9] = {};
  int n_ = 0;
};

HomeScreen g_home;
MouseSettingsScreen g_setMix(mouse::Mode::Mix);
MouseSettingsScreen g_setGyro(mouse::Mode::Gyro);
MouseSettingsScreen g_setStick(mouse::Mode::Stick);
MouseScreen g_mouseMix(mouse::Mode::Mix, "mouse-mix", "マウス", &g_setMix);
MouseScreen g_mouseGyro(mouse::Mode::Gyro, "mouse", "マウス-ジャイロ", &g_setGyro);
MouseScreen g_mouseStick(mouse::Mode::Stick, "mouse-stick", "マウス-スティック", &g_setStick);
SensorScreen g_sensor;
OrientScreen g_orient;
BatteryScreen g_battery;
HatScreen g_hat;
SystemScreen g_system;
SettingsScreen g_settings;
PowerScreen g_power;

const MenuItem kMenu[] = {
    {"マウス", Icon::Mouse, &g_mouseMix},
    {"マウス-ジャイロ", Icon::Mouse, &g_mouseGyro},
    {"マウス-スティック", Icon::Hat, &g_mouseStick},
    {"3D 姿勢", Icon::Cube, &g_orient},
    {"センサー", Icon::Sensor, &g_sensor},
    {"バッテリー", Icon::Battery, &g_battery},
    {"HAT / I2C", Icon::Hat, &g_hat},
    {"システム", Icon::System, &g_system},
    {"設定", Icon::Settings, &g_settings},
    {"電源オフ", Icon::Power, &g_power},
};
MenuScreen g_menu(kMenu, sizeof(kMenu) / sizeof(kMenu[0]));
Screen* menuScreen() { return &g_menu; }
// Home B: the stick mouse when the joystick HAT answers, else the tilt mouse.
// Home B: the mixed mouse (tilt, plus the stick when the HAT answers).
Screen* mouseScreen() { return &g_mouseMix; }

// ---------------------------------------------------------------------------
// Stack / scheduler state
// ---------------------------------------------------------------------------
constexpr int STACK_MAX = 6;
Screen* s_stack[STACK_MAX];
int s_depth = 0;
bool s_dirty = true;
uint32_t s_lastDraw = 0;
char s_toast[48] = {0};
uint32_t s_toastUntil = 0;
bool s_lowWarned = false;

Screen* top() { return s_stack[s_depth - 1]; }

}  // namespace

namespace app {

void begin() {
  s_stack[0] = &g_home;
  s_depth = 1;
  g_home.enter();
  s_dirty = true;
}

void push(Screen* s) {
  if (!s || s_depth >= STACK_MAX) return;
  s_stack[s_depth++] = s;
  s->enter();
  s_dirty = true;
}

void pop() {
  if (s_depth > 1) {
    s_stack[--s_depth]->leave();
    s_dirty = true;
    s_stack[s_depth - 1]->resume();  // may pop again (a mouse app exiting)
  }
}

void home() {
  while (s_depth > 1) s_stack[--s_depth]->leave();
  s_dirty = true;
  s_stack[0]->resume();
}

void invalidate() { s_dirty = true; }

void toast(const char* msg, uint32_t ms) {
  snprintf(s_toast, sizeof(s_toast), "%s", msg);
  s_toastUntil = millis() + ms;
  s_dirty = true;
}

const char* currentName() { return top()->name(); }

void tick(uint32_t now) {
  // input
  for (Key k = input::next(); k != Key::None; k = input::next()) {
    if (power::onActivity()) continue;  // first press only wakes the screen
    beep();
    if (k == Key::CLong && !top()->ownsLongC()) {
      home();
      continue;
    }
    top()->onKey(k);
    s_dirty = true;
  }

  if (!s_lowWarned && power::lowBattery()) {
    s_lowWarned = true;
    toast("電池残量が少なくなっています", 3000);
  }

  if (power::screen() == power::Screen::Off) {  // nothing visible
    nav::reset();
    return;
  }

  // Stick / flick navigation (lists; stick press on the home screen).
  if (top()->navMode() != nav::NONE) {
    Key k = nav::poll(now, (nav::Mode)top()->navMode());
    // Counts as a button press for dimming: without noteActivity() the screen
    // lit up for one tick and the idle timer dimmed it again (a flash).
    if (k != Key::None) input::noteActivity();
    if (k != Key::None && !power::onActivity()) {
      beep();
      top()->onKey(k);
      s_dirty = true;
    }
  } else {
    nav::reset();
  }

  bool toastActive = s_toast[0] && (int32_t)(s_toastUntil - now) > 0;
  if (s_toast[0] && !toastActive) {
    s_toast[0] = 0;
    s_dirty = true;
  }
  if (top()->changed()) s_dirty = true;
  uint32_t period = top()->refreshMs();
  if (!s_dirty && !(period && now - s_lastDraw >= period)) return;
  s_dirty = false;
  s_lastDraw = now;
  top()->draw();
  if (toastActive) ui::toast(s_toast);
  ui::present();
}

}  // namespace app
