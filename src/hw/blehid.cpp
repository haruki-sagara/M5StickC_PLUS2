#include "blehid.h"
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include "../sys/diag.h"
#include "../sys/power.h"

namespace blehid {
namespace {

constexpr uint8_t REPORT_ID = 1;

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
};

NimBLEServer* s_server = nullptr;
NimBLEHIDDevice* s_hid = nullptr;
NimBLECharacteristic* s_input = nullptr;

// Written from the NimBLE host task, read from the loop task.
volatile bool s_enabled = false;
volatile bool s_connected = false;
volatile bool s_encrypted = false;
volatile bool s_subscribed = false;
volatile uint16_t s_connHandle = 0xFFFF;
volatile uint16_t s_intervalUnits = 0;
volatile bool s_logConnect = false, s_logDisconnect = false, s_logAuth = false;
volatile int s_lastReason = 0;
char s_peer[18] = "";

uint32_t s_sent = 0, s_failed = 0;
uint32_t s_lastBattery = 0, s_lastAdvCheck = 0;
int s_lastBatteryPct = -1;

void startAdvertising() {
  if (!s_enabled || s_connected) return;
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv->isAdvertising()) adv->start();
}

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* srv, NimBLEConnInfo& ci) override {
    s_connHandle = ci.getConnHandle();
    s_intervalUnits = ci.getConnInterval();
    snprintf(s_peer, sizeof(s_peer), "%s", ci.getAddress().toString().c_str());
    s_encrypted = ci.isEncrypted();
    s_subscribed = false;
    s_connected = true;
    s_logConnect = true;
    // 7.5-15 ms interval for a responsive pointer; slave latency 4 lets the
    // radio skip idle events; 4 s supervision timeout.
    srv->updateConnParams(ci.getConnHandle(), 6, 12, 4, 400);
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    s_connected = false;
    s_encrypted = false;
    s_subscribed = false;
    s_connHandle = 0xFFFF;
    s_intervalUnits = 0;
    s_peer[0] = 0;
    s_lastReason = reason;
    s_logDisconnect = true;
    // Advertising is restarted from tick(): keeps the decision in one place.
  }
  void onAuthenticationComplete(NimBLEConnInfo& ci) override {
    s_encrypted = ci.isEncrypted();
    s_logAuth = true;
  }
  void onConnParamsUpdate(NimBLEConnInfo& ci) override { s_intervalUnits = ci.getConnInterval(); }
};

class InputCb : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo&, uint16_t subValue) override {
    s_subscribed = (subValue & 0x0001) != 0;  // notifications enabled
  }
};

ServerCb s_serverCb;
InputCb s_inputCb;

}  // namespace

bool begin(const char* name) {
  if (s_server) {
    setEnabled(true);
    return true;
  }
  if (!NimBLEDevice::init(name)) {
    diag::logf("ble: init failed");
    return false;
  }
  NimBLEDevice::setPower(3);  // dBm; enough for a desk, gentler on the battery
  // Bonding, no MITM (no display/keyboard to confirm a code), LE Secure Connections.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  s_server = NimBLEDevice::createServer();
  s_server->setCallbacks(&s_serverCb, false);
  s_server->advertiseOnDisconnect(false);

  s_hid = new NimBLEHIDDevice(s_server);
  s_hid->setManufacturer("StickBase");
  s_hid->setPnp(0x02, 0x303A, 0x8001, 0x0100);  // USB-IF VID source; Espressif VID
  s_hid->setHidInfo(0x00, 0x02);                // not localized; normally connectable
  s_hid->setReportMap(const_cast<uint8_t*>(kReportMap), sizeof(kReportMap));
  s_input = s_hid->getInputReport(REPORT_ID);
  s_input->setCallbacks(&s_inputCb);
  s_hid->setBatteryLevel((uint8_t)power::batteryPercent());
  s_server->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(HID_MOUSE);
  adv->addServiceUUID(s_hid->getHidService()->getUUID());
  adv->setName(name);
  adv->setMinInterval(48);  // 30 ms
  adv->setMaxInterval(96);  // 60 ms

  s_enabled = true;
  startAdvertising();
  diag::logf("ble: started as \"%s\" addr %s bonds %d", name,
             NimBLEDevice::getAddress().toString().c_str(), NimBLEDevice::getNumBonds());
  return true;
}

void setEnabled(bool on) {
  if (!s_server) return;
  s_enabled = on;
  if (on) {
    startAdvertising();
  } else {
    NimBLEDevice::getAdvertising()->stop();
    if (s_connected) s_server->disconnect(s_connHandle);
  }
  diag::logf("ble: %s", on ? "enabled" : "disabled");
}

void tick(uint32_t now) {
  if (!s_server) return;
  if (s_logConnect) { s_logConnect = false; diag::logf("ble: connected %s", s_peer); }
  if (s_logAuth) { s_logAuth = false; diag::logf("ble: security %s", s_encrypted ? "encrypted" : "FAILED"); }
  if (s_logDisconnect) { s_logDisconnect = false; diag::logf("ble: disconnected (reason 0x%02X)", s_lastReason); }

  // Keep advertising alive while enabled and unconnected (also covers the
  // restart after a disconnect, and an advertising start that failed).
  if (now - s_lastAdvCheck >= 1000) {
    s_lastAdvCheck = now;
    if (s_enabled && !s_connected && !NimBLEDevice::getAdvertising()->isAdvertising()) {
      startAdvertising();
    }
  }

  if (ready() && (s_lastBatteryPct < 0 || now - s_lastBattery >= 30000)) {
    s_lastBattery = now;
    int pct = power::batteryPercent();
    if (pct != s_lastBatteryPct) {
      s_lastBatteryPct = pct;
      s_hid->setBatteryLevel((uint8_t)pct, true);
    }
  }
  if (!s_connected) s_lastBatteryPct = -1;  // resend after reconnect
}

State state() {
  if (!s_server || !s_enabled) return State::Off;
  if (!s_connected) return State::Advertising;
  return (s_encrypted && s_subscribed) ? State::Ready : State::Connected;
}

const char* stateName(State s) {
  switch (s) {
    case State::Advertising: return "advertising";
    case State::Connected: return "connected";
    case State::Ready: return "ready";
    default: return "off";
  }
}

bool ready() { return state() == State::Ready; }

bool sendMouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel, int8_t pan) {
  if (!ready()) return false;
  uint8_t r[5] = {(uint8_t)(buttons & 0x1F), (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel, (uint8_t)pan};
  s_input->setValue(r, sizeof(r));
  bool ok = s_input->notify();
  if (ok) s_sent++;
  else s_failed++;
  return ok;
}

int bondCount() { return s_server ? NimBLEDevice::getNumBonds() : 0; }

bool forgetAll() {
  if (!s_server) return false;
  if (s_connected) s_server->disconnect(s_connHandle);
  bool ok = NimBLEDevice::deleteAllBonds();
  diag::logf("ble: bonds cleared (%s)", ok ? "ok" : "failed");
  return ok;
}

const char* peerAddress() { return s_connected ? s_peer : ""; }
uint32_t connIntervalUs() { return (uint32_t)s_intervalUnits * 1250u; }
uint32_t sentReports() { return s_sent; }
uint32_t failedReports() { return s_failed; }

}  // namespace blehid
