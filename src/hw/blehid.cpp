#include "blehid.h"
#include <atomic>
#include <esp_bt.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_gap_bt_api.h>
#include <esp_hf_client_api.h>
#include <esp_hidd_api.h>
#include <esp_system.h>
#include "../sys/diag.h"

// Device ID record (vendor / product), so the host and browsers can tell the
// stick apart. IDF 4.4 has no public call for it; this is the stack's own
// (bta_api.h), and the layout below is its tBTA_DI_RECORD up to the optional
// strings, which stay empty whatever their size.
extern "C" {
struct DiRecord {
  uint16_t vendor, vendorSource, product, version;
  uint8_t primary;
  char strings[1600];
};
uint8_t BTA_DmSetLocalDiRecord(DiRecord* rec, uint32_t* handle);

// Link policy, also without a public call: whether the link may "sniff" (sleep
// between agreed moments). Clearing it wakes the link and refuses the host's
// requests. Must run on the stack's own thread (osi/thread.h, btu_task.h).
void bta_sys_set_policy(uint8_t id, uint8_t policy, uint8_t* peer);
void bta_sys_clear_policy(uint8_t id, uint8_t policy, uint8_t* peer);
struct osi_thread* btu_get_current_thread(void);
bool osi_thread_post(struct osi_thread* thread, void (*func)(void*), void* context, int queue, uint32_t timeout);
}

namespace blehid {
namespace {

constexpr uint8_t REPORT_ID = 1;
constexpr uint8_t ORIENT_ID = 2;
constexpr uint8_t ORIENT_LEN = 9;  // flags, then int16 w, x, y, z
constexpr uint8_t KEY_ID = 3;
constexpr uint8_t BTA_ID_HID_DEVICE = 20, POLICY_SNIFF = 0x04;  // bta_sys.h, hcidefs.h
constexpr uint32_t POLICY_RETRY_MS = 300;
constexpr int MAX_IN_FLIGHT = 4;         // reports handed to the stack, not yet confirmed
constexpr uint32_t IN_FLIGHT_STALE_MS = 500;
// Calling the paired host: often at first, then rarely (each call costs radio time).
constexpr uint32_t RELINK_FAST_MS = 5000, RELINK_SLOW_MS = 30000;
constexpr uint8_t RELINK_FAST_TRIES = 6;
constexpr uint32_t FIRST_CALL_MS = 700, HEADSET_CALL_MS = 1500;  // after the start / after the mouse

// Mouse: 5 buttons, X, Y, wheel (int8), horizontal pan (AC Pan, int8).
const uint8_t kReportMap[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x02,        // Usage (Mouse)
    0xA1, 0x01,        // Collection (Application)
    0x85, REPORT_ID,   //   Report ID
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)
    0x05, 0x09,        //     Usage Page (Buttons)
    0x19, 0x01,        //     Usage Minimum (1)
    0x29, 0x05,        //     Usage Maximum (5)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x05,        //     Report Count (5)
    0x75, 0x01,        //     Report Size (1)
    0x81, 0x02,        //     Input (Data, Var, Abs)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x03,        //     Report Size (3)
    0x81, 0x03,        //     Input (Const) padding
    0x05, 0x01,        //     Usage Page (Generic Desktop)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x03,        //     Report Count (3)
    0x81, 0x06,        //     Input (Data, Var, Rel)
    0x05, 0x0C,        //     Usage Page (Consumer)
    0x0A, 0x38, 0x02,  //     Usage (AC Pan)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7F,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x01,        //     Report Count (1)
    0x81, 0x06,        //     Input (Data, Var, Rel)
    0xC0,              //   End Collection
    0xC0,              // End Collection
    // Attitude for the PC viewer, as a game pad: browsers read game pads
    // through the Gamepad API with no device picker and no permission, so a
    // page that is open simply starts moving when the 3D app starts sending.
    // Axes X, Y, Z, Rx = quaternion w, x, y, z (Q15); buttons 1-8 = flags.
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x05,        // Usage (Game Pad)
    0xA1, 0x01,        // Collection (Application)
    0x85, ORIENT_ID,   //   Report ID
    0x05, 0x09,        //   Usage Page (Buttons)
    0x19, 0x01,        //   Usage Minimum (1)
    0x29, 0x08,        //   Usage Maximum (8)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Var, Abs)
    0x05, 0x01,        //   Usage Page (Generic Desktop)
    0x09, 0x30,        //   Usage (X)
    0x09, 0x31,        //   Usage (Y)
    0x09, 0x32,        //   Usage (Z)
    0x09, 0x33,        //   Usage (Rx)
    0x16, 0x01, 0x80,  //   Logical Minimum (-32767)
    0x26, 0xFF, 0x7F,  //   Logical Maximum (32767)
    0x75, 0x10,        //   Report Size (16)
    0x95, 0x04,        //   Report Count (4)
    0x81, 0x02,        //   Input (Data, Var, Abs)
    0xC0,              // End Collection
    // Keyboard: modifiers + one key, for shortcuts (Win+H opens voice typing).
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, KEY_ID,      //   Report ID
    0x05, 0x07,        //   Usage Page (Keyboard)
    0x19, 0xE0,        //   Usage Minimum (Left Control)
    0x29, 0xE7,        //   Usage Maximum (Right GUI)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Var, Abs)
    0x19, 0x00,        //   Usage Minimum (0)
    0x29, 0x65,        //   Usage Maximum (101)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x65,        //   Logical Maximum (101)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x00,        //   Input (Data, Array)
    0xC0,              // End Collection
};

// Written from the Bluetooth task, read from the loop task.
volatile bool s_hidUp = false, s_hfUp = false, s_audio = false;
volatile bool s_visibleDirty = false;
volatile bool s_logOpen = false, s_logClose = false, s_logHf = false, s_logAudio = false, s_logAuth = false;
volatile int s_authStat = 0;
volatile bool s_awake = false;        // the link is in active mode
volatile bool s_policyDirty = false;  // the stack put its own link policy back
std::atomic<int> s_inFlight{0};
std::atomic<uint32_t> s_sent{0}, s_failed{0};
std::atomic<int> s_silence{0};  // packets of silence owed to the host
volatile MicSource s_source = nullptr;
esp_bd_addr_t s_peer = {0};
char s_peerText[18] = "";

bool s_started = false, s_enabled = false;
uint32_t s_orientSent = 0, s_lastSend = 0, s_lastRelink = 0;
uint8_t s_tries = 0, s_bondTurn = 0;
volatile bool s_lowLatency = false;
uint32_t s_lastPolicy = 0;
esp_hidd_app_param_t s_app;
esp_hidd_qos_param_t s_qos;

void applyVisibility() {
  // Findable only while no host uses it; a paired host can always connect.
  if (!s_enabled) esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
  else esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, s_hidUp ? ESP_BT_NON_DISCOVERABLE : ESP_BT_GENERAL_DISCOVERABLE);
}

void policyOnStack(void*) {
  if (s_lowLatency) bta_sys_clear_policy(BTA_ID_HID_DEVICE, POLICY_SNIFF, s_peer);
  else bta_sys_set_policy(BTA_ID_HID_DEVICE, POLICY_SNIFF, s_peer);
}

void policyTick(uint32_t now) {
  if (!s_hidUp || now - s_lastPolicy < POLICY_RETRY_MS) return;
  if (!s_policyDirty && !(s_lowLatency && !s_awake)) return;
  s_lastPolicy = now;
  s_policyDirty = false;
  osi_thread_post(btu_get_current_thread(), policyOnStack, nullptr, 0, 0);
}

void hidCb(esp_hidd_cb_event_t e, esp_hidd_cb_param_t* p) {
  switch (e) {
    case ESP_HIDD_INIT_EVT: {
      static DiRecord di = {};
      di.vendor = 0x303A;  // Espressif, USB-IF numbering
      di.vendorSource = 0x0002;
      di.product = 0x8001;
      di.version = 0x0100;
      di.primary = 1;
      uint32_t handle = 0;
      BTA_DmSetLocalDiRecord(&di, &handle);
      esp_bt_hid_device_register_app(&s_app, &s_qos, &s_qos);
      break;
    }
    case ESP_HIDD_REGISTER_APP_EVT: s_visibleDirty = true; break;
    case ESP_HIDD_OPEN_EVT:
      if (p->open.status == ESP_HIDD_SUCCESS && p->open.conn_status == ESP_HIDD_CONN_STATE_CONNECTED) {
        memcpy(s_peer, p->open.bd_addr, sizeof(s_peer));
        s_inFlight = 0;
        s_hidUp = true;
        s_awake = s_policyDirty = true;
        s_logOpen = s_visibleDirty = true;
      }
      break;
    case ESP_HIDD_CLOSE_EVT:
    case ESP_HIDD_VC_UNPLUG_EVT:
      if (s_hidUp) s_logClose = true;
      s_hidUp = false;
      s_visibleDirty = true;
      break;
    case ESP_HIDD_SEND_REPORT_EVT:
      if (s_inFlight > 0) s_inFlight--;
      if (p->send_report.status == ESP_HIDD_SUCCESS) s_sent++;
      else s_failed++;
      break;
    case ESP_HIDD_GET_REPORT_EVT: {
      uint8_t zero[ORIENT_LEN] = {0};
      const uint8_t id = p->get_report.report_id;
      const uint16_t n = id == REPORT_ID ? 5 : id == ORIENT_ID ? ORIENT_LEN : 2;
      esp_bt_hid_device_send_report(p->get_report.report_type, id, n, zero);
      break;
    }
    default: break;
  }
}

void gapCb(esp_bt_gap_cb_event_t e, esp_bt_gap_cb_param_t* p) {
  if (e == ESP_BT_GAP_AUTH_CMPL_EVT) {
    s_authStat = p->auth_cmpl.stat;
    s_logAuth = true;
  } else if (e == ESP_BT_GAP_CFM_REQ_EVT) {
    esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, true);  // "Just Works": nothing to type or compare
  } else if (e == ESP_BT_GAP_MODE_CHG_EVT) {
    s_awake = p->mode_chg.mode == ESP_BT_PM_MD_ACTIVE;
  }
}

// The host sends its (unused) speaker audio at a steady rate; that is the
// clock for the microphone packets going the other way.
void audioIn(const uint8_t*, uint32_t) {
  if (s_silence < 4) s_silence++;
  esp_hf_client_outgoing_data_ready();
}

// The stack keeps asking until it gets 0, so silence is rationed too.
uint32_t audioOut(uint8_t* buf, uint32_t sz) {
  MicSource src = s_source;
  if (src) return src(buf, sz);
  if (s_silence <= 0) return 0;
  s_silence--;
  memset(buf, 0, sz);
  return sz;
}

void hfCb(esp_hf_client_cb_event_t e, esp_hf_client_cb_param_t* p) {
  if (e == ESP_HF_CLIENT_CONNECTION_STATE_EVT) {
    const bool up = p->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_SLC_CONNECTED;
    if (up != s_hfUp) s_logHf = s_policyDirty = true;
    s_hfUp = up;
    if (!up) s_audio = false;
  } else if (e == ESP_HF_CLIENT_AUDIO_STATE_EVT) {
    const bool on = p->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED ||
                    p->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC;
    if (on) {
      s_silence = 0;
      esp_hf_client_register_data_callback(audioIn, audioOut);
    }
    if (on != s_audio) s_logAudio = s_policyDirty = true;  // the stack resets the link policy with the audio
    s_audio = on;
  }
}

bool check(const char* what, esp_err_t r) {
  if (r == ESP_OK) return true;
  diag::logf("bt: %s failed (%s)", what, esp_err_to_name(r));
  return false;
}

// Calls the paired host: the mouse first, then the headset (Windows does not
// always bring the headset back by itself).
void relink(uint32_t now) {
  if (!s_enabled || (s_hidUp && s_hfUp)) { s_tries = 0; return; }
  if (now - s_lastRelink < (s_tries < RELINK_FAST_TRIES ? RELINK_FAST_MS : RELINK_SLOW_MS)) return;
  s_lastRelink = now;
  if (s_tries < 255) s_tries++;
  if (s_hidUp) { esp_hf_client_connect(s_peer); return; }
  esp_bd_addr_t list[8];
  int n = 8;
  if (esp_bt_gap_get_bond_device_list(&n, list) != ESP_OK || n < 1) return;
  esp_bt_hid_device_connect(list[s_bondTurn++ % n]);
}

bool send(uint8_t id, uint8_t len, uint8_t* data) {
  if (!ready() || congested()) return false;
  s_inFlight++;
  if (esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, id, len, data) != ESP_OK) {
    s_inFlight--;
    s_failed++;
    return false;
  }
  s_lastSend = millis();
  return true;
}

}  // namespace

bool begin(const char* name) {
  if (s_started) {
    if (!s_enabled) setEnabled(true);
    return true;
  }
  // Referencing btStarted() links Arduino's esp32-hal-bt.c; without it the
  // core gives the Bluetooth memory away at boot and the controller cannot start.
  if (btStarted()) diag::logf("bt: controller was already running");
  // An address of its own (locally administered): hosts that paired the BLE
  // mouse of 0.6.0 must not mistake this device for it.
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  mac[0] |= 0x02;
  esp_base_mac_addr_set(mac);

  esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  if (!check("controller init", esp_bt_controller_init(&cfg)) ||
      !check("controller enable", esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) ||
      !check("stack init", esp_bluedroid_init()) || !check("stack enable", esp_bluedroid_enable())) return false;
  s_started = s_enabled = true;
  esp_bt_gap_register_callback(gapCb);
  esp_bt_dev_set_device_name(name);
  esp_bt_io_cap_t io = ESP_BT_IO_CAP_NONE;
  esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(uint8_t));
  esp_bt_cod_t cod = {};
  cod.major = ESP_BT_COD_MAJOR_DEV_PERIPHERAL;
  cod.minor = 0x30;  // keyboard + pointing device
  cod.service = ESP_BT_COD_SRVC_AUDIO;
  check("class", esp_bt_gap_set_cod(cod, ESP_BT_INIT_COD));

  s_app.name = "StickBase";
  s_app.description = "Mouse, keyboard, mic";
  s_app.provider = "StickBase";
  s_app.subclass = 0xC0;  // keyboard + pointing device
  s_app.desc_list = const_cast<uint8_t*>(kReportMap);
  s_app.desc_list_len = sizeof(kReportMap);
  // The headset first: both services are then in place when the HID app
  // registers, which is what makes the device visible.
  bool ok = check("headset callback", esp_hf_client_register_callback(hfCb)) &&
            check("headset", esp_hf_client_init()) &&
            check("hid callback", esp_bt_hid_device_register_callback(hidCb)) &&
            check("hid", esp_bt_hid_device_init());
  s_lastRelink = millis() - RELINK_FAST_MS + FIRST_CALL_MS;
  diag::logf("bt: started as \"%s\" bonds %d", name, bondCount());
  return ok;
}

void setEnabled(bool on) {
  if (!s_started || on == s_enabled) return;
  s_enabled = on;
  s_tries = 0;
  if (!on) {
    if (s_hfUp) esp_hf_client_disconnect(s_peer);
    if (s_hidUp) esp_bt_hid_device_disconnect();
  }
  applyVisibility();
  diag::logf("bt: %s", on ? "enabled" : "disabled");
}

void tick(uint32_t now) {
  if (!s_started) return;
  if (s_logAuth) { s_logAuth = false; diag::logf("bt: pairing / security %s (%d)", s_authStat ? "FAILED" : "ok", s_authStat); }
  if (s_logOpen) {
    s_logOpen = false;
    snprintf(s_peerText, sizeof(s_peerText), "%02x:%02x:%02x:%02x:%02x:%02x", s_peer[0], s_peer[1], s_peer[2],
             s_peer[3], s_peer[4], s_peer[5]);
    diag::logf("bt: mouse connected");
    s_lastRelink = now - RELINK_FAST_MS + HEADSET_CALL_MS;  // the host may bring the headset up itself
    s_tries = 0;
  }
  if (s_logClose) { s_logClose = false; s_tries = 0; diag::logf("bt: mouse disconnected"); }
  if (s_logHf) { s_logHf = false; diag::logf("bt: headset %s", s_hfUp ? "connected" : "disconnected"); }
  if (s_logAudio) { s_logAudio = false; diag::logf("bt: audio %s", s_audio ? "open" : "closed"); }
  if (s_visibleDirty) { s_visibleDirty = false; applyVisibility(); }
  if (s_inFlight > 0 && now - s_lastSend > IN_FLIGHT_STALE_MS) s_inFlight = 0;  // a confirmation got lost
  policyTick(now);
  relink(now);
}

void setLowLatency(bool on) {
  if (on == s_lowLatency) return;
  s_lowLatency = on;
  s_policyDirty = true;
}

State state() {
  if (!s_started || !s_enabled) return State::Off;
  if (s_hidUp) return State::Ready;
  return s_hfUp ? State::Connected : State::Advertising;
}

const char* stateName(State s) {
  switch (s) {
    case State::Advertising: return "waiting";
    case State::Connected: return "connected";
    case State::Ready: return "ready";
    default: return "off";
  }
}

bool ready() { return state() == State::Ready; }
bool congested() { return s_inFlight >= MAX_IN_FLIGHT; }
bool micLink() { return s_enabled && s_hfUp; }
bool audioOpen() { return s_audio; }
void setMicSource(MicSource src) { s_source = src; }

bool sendMouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel, int8_t pan) {
  uint8_t r[5] = {(uint8_t)(buttons & 0x1F), (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel, (uint8_t)pan};
  return send(REPORT_ID, sizeof(r), r);
}

bool sendKey(uint8_t modifiers, uint8_t key) {
  uint8_t r[2] = {modifiers, key};
  return send(KEY_ID, sizeof(r), r);
}

bool sendOrient(const int16_t q[4], uint8_t flags) {
  uint8_t r[ORIENT_LEN];
  r[0] = flags;
  for (int i = 0; i < 4; ++i) {
    int16_t v = q[i] < -32767 ? -32767 : q[i];  // stay inside the logical range
    r[1 + i * 2] = (uint8_t)(v & 0xFF);
    r[2 + i * 2] = (uint8_t)((uint16_t)v >> 8);
  }
  if (!send(ORIENT_ID, sizeof(r), r)) return false;
  s_orientSent++;
  return true;
}

uint32_t orientSent() { return s_orientSent; }

int bondCount() {
  if (!s_started) return 0;
  int n = esp_bt_gap_get_bond_device_num();
  return n < 0 ? 0 : n;
}

bool forgetAll() {
  if (!s_started) return false;
  if (s_hfUp) esp_hf_client_disconnect(s_peer);
  if (s_hidUp) esp_bt_hid_device_disconnect();
  esp_bd_addr_t list[8];
  int n = 8;
  bool ok = true;
  if (esp_bt_gap_get_bond_device_list(&n, list) == ESP_OK) {
    for (int i = 0; i < n; ++i) ok = esp_bt_gap_remove_bond_device(list[i]) == ESP_OK && ok;
  }
  diag::logf("bt: bonds cleared (%s)", ok ? "ok" : "failed");
  return ok;
}

const char* peerAddress() { return s_hidUp ? s_peerText : ""; }
uint32_t sentReports() { return s_sent; }
uint32_t failedReports() { return s_failed; }

}  // namespace blehid
