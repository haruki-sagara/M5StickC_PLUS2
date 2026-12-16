#include "settings.h"
#include <Preferences.h>
#include <esp_rom_crc.h>
#include "diag.h"

namespace settings {
namespace {

constexpr uint16_t BLOB_VERSION = 4;
constexpr const char* NS = "stickbase";
constexpr const char* KEY = "cfg";

struct Blob {
  uint16_t version;
  uint16_t size;
  Settings data;
  uint32_t crc;
};

// Older layouts are prefixes of Settings: fields are only ever appended and
// all are uint8_t. An old blob is copied over the defaults byte for byte.
//   v1 (0.1.0) 6 bytes, v2 (0.2.0 - 0.4.0) 9 bytes, v3 (0.5.0 dev) 14 bytes
template <size_t N>
struct OldBlob {
  uint16_t version;
  uint16_t size;
  uint8_t data[N];
  uint32_t crc;
};

Settings s_cur;
bool s_dirty = false;
bool s_nvsAllowed = true;

template <typename T, size_t N>
constexpr uint8_t count(const T (&)[N]) { return (uint8_t)N; }

Settings defaults() {
  Settings s{};
  s.brightness = 2;
  s.dimAfter = 2;      // 30 s
  s.offAfter = 2;      // 60 s
  s.autoPowerOff = 2;  // 10 min
  s.flip = 0;
  s.beep = 0;  // quiet by default
  s.ble = 1;
  s.mouseSpeed = 2;  // 800 px/s
  s.tilt = 1;
  s.stickSpeed = 2;
  s.menuTilt = 1;
  return s;
}

void sanitize(Settings& s) {
  const Settings d = defaults();
  if (s.brightness >= count(kBrightnessLevels)) s.brightness = d.brightness;
  if (s.dimAfter >= count(kDimOptions)) s.dimAfter = d.dimAfter;
  if (s.offAfter >= count(kScreenOffOptions)) s.offAfter = d.offAfter;
  if (s.autoPowerOff >= count(kAutoPowerOffOptions)) s.autoPowerOff = d.autoPowerOff;
  if (s.flip > 1) s.flip = d.flip;
  if (s.beep > 1) s.beep = d.beep;
  if (s.ble > 1) s.ble = d.ble;
  if (s.mouseSpeed >= count(kMouseSpeeds)) s.mouseSpeed = d.mouseSpeed;
  if (s.tilt > 1) s.tilt = d.tilt;
  if (s.stickSpeed >= count(kMouseSpeeds)) s.stickSpeed = d.stickSpeed;
  if (s.gyroInvX > 1) s.gyroInvX = 0;
  if (s.gyroInvY > 1) s.gyroInvY = 0;
  if (s.stickInvX > 1) s.stickInvX = 0;
  if (s.stickInvY > 1) s.stickInvY = 0;
  if (s.gyroUp > 3) s.gyroUp = 0;
  if (s.stickUp > 3) s.stickUp = 0;
  if (s.menuTilt > 1) s.menuTilt = d.menuTilt;
}

template <typename T>
uint32_t crcOf(const T& s) {
  return esp_rom_crc32_le(0, reinterpret_cast<const uint8_t*>(&s), sizeof(s));
}

template <size_t N>
bool loadOld(Preferences& p, uint16_t version, Settings& out) {
  static_assert(N < sizeof(Settings), "old layouts are shorter");
  OldBlob<N> b{};
  if (p.getBytesLength(KEY) != sizeof(b) || p.getBytes(KEY, &b, sizeof(b)) != sizeof(b)) return false;
  if (b.version != version || b.size != N || b.crc != esp_rom_crc32_le(0, b.data, N)) return false;
  memcpy(&out, b.data, N);
  return true;
}

}  // namespace

void begin(bool useDefaults) {
  s_cur = defaults();
  s_nvsAllowed = !useDefaults;
  if (useDefaults) {
    diag::logf("settings: safe mode, defaults in RAM only");
    return;
  }
  Preferences p;
  if (!p.begin(NS, true)) {
    diag::logf("settings: no stored settings, using defaults");
    return;
  }
  Blob b{};
  size_t n = p.getBytesLength(KEY) == sizeof(b) ? p.getBytes(KEY, &b, sizeof(b)) : 0;
  if (n != sizeof(b)) {
    int from = loadOld<14>(p, 3, s_cur) ? 3 : loadOld<9>(p, 2, s_cur) ? 2 : loadOld<6>(p, 1, s_cur) ? 1 : 0;
    if (from) {
      if (from < 3) s_cur.stickSpeed = s_cur.mouseSpeed;  // both mice start at the old shared speed
      p.end();
      sanitize(s_cur);
      s_dirty = true;  // rewritten in the current layout now
      saveIfDirty();
      diag::logf("settings: migrated v%d -> v%u", from, BLOB_VERSION);
      return;
    }
  }
  p.end();
  if (n != sizeof(b) || b.version != BLOB_VERSION || b.size != sizeof(Settings) ||
      b.crc != crcOf(b.data)) {
    diag::logf("settings: stored blob invalid (n=%u), using defaults", (unsigned)n);
    return;
  }
  s_cur = b.data;
  sanitize(s_cur);
  diag::logf("settings: loaded");
}

Settings& get() { return s_cur; }
void markDirty() { s_dirty = true; }

bool saveIfDirty() {
  if (!s_dirty) return false;
  s_dirty = false;
  if (!s_nvsAllowed) return false;
  sanitize(s_cur);
  Blob b{};
  b.version = BLOB_VERSION;
  b.size = sizeof(Settings);
  b.data = s_cur;
  b.crc = crcOf(b.data);
  Preferences p;
  if (!p.begin(NS, false)) {
    diag::logf("settings: NVS open failed");
    return false;
  }
  size_t w = p.putBytes(KEY, &b, sizeof(b));
  p.end();
  diag::logf("settings: saved (%u bytes)", (unsigned)w);
  return w == sizeof(b);
}

void resetToDefaults() {
  s_cur = defaults();
  s_dirty = true;
  saveIfDirty();
}

void print(Print& out) {
  out.printf("brightness=%u dim=%u off=%u apo=%u flip=%u beep=%u ble=%u speed=%u sspeed=%u gix=%u giy=%u six=%u siy=%u gup=%u sup=%u mtilt=%u\n",
             s_cur.brightness, s_cur.dimAfter, s_cur.offAfter, s_cur.autoPowerOff, s_cur.flip,
             s_cur.beep, s_cur.ble, s_cur.mouseSpeed, s_cur.stickSpeed, s_cur.gyroInvX, s_cur.gyroInvY,
             s_cur.stickInvX, s_cur.stickInvY, s_cur.gyroUp, s_cur.stickUp, s_cur.menuTilt);
}

bool setByName(const char* name, int v) {
  if (v < 0 || v > 255) return false;
  Settings t = s_cur;
  if (!strcmp(name, "brightness")) t.brightness = v;
  else if (!strcmp(name, "dim")) t.dimAfter = v;
  else if (!strcmp(name, "off")) t.offAfter = v;
  else if (!strcmp(name, "apo")) t.autoPowerOff = v;
  else if (!strcmp(name, "flip")) t.flip = v;
  else if (!strcmp(name, "beep")) t.beep = v;
  else if (!strcmp(name, "ble")) t.ble = v;
  else if (!strcmp(name, "speed")) t.mouseSpeed = v;
  else if (!strcmp(name, "sspeed")) t.stickSpeed = v;
  else if (!strcmp(name, "gix")) t.gyroInvX = v;
  else if (!strcmp(name, "giy")) t.gyroInvY = v;
  else if (!strcmp(name, "six")) t.stickInvX = v;
  else if (!strcmp(name, "siy")) t.stickInvY = v;
  else if (!strcmp(name, "gup")) t.gyroUp = v;
  else if (!strcmp(name, "sup")) t.stickUp = v;
  else if (!strcmp(name, "mtilt")) t.menuTilt = v;
  else return false;
  Settings check = t;
  sanitize(check);
  if (memcmp(&check, &t, sizeof(t)) != 0) return false;  // out of range
  s_cur = t;
  s_dirty = true;
  return true;
}

uint8_t brightnessValue() { return kBrightnessLevels[s_cur.brightness]; }
uint32_t dimAfterMs() { return kDimOptions[s_cur.dimAfter] * 1000UL; }
uint32_t screenOffMs() { return kScreenOffOptions[s_cur.offAfter] * 1000UL; }
uint32_t autoPowerOffMs() { return kAutoPowerOffOptions[s_cur.autoPowerOff] * 60000UL; }
uint16_t mouseSpeedPxPerS(bool stick) { return kMouseSpeeds[stick ? s_cur.stickSpeed : s_cur.mouseSpeed]; }

}  // namespace settings
