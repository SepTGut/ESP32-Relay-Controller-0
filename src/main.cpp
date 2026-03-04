// ============================================================
//  ESP32 Relay Controller — main.cpp
//
//  Relay backends:
//    GPIO    — native ESP32 pin
//    PCF8574 — I2C 8-bit expander, up to 8 chips (0x20–0x27)
//    MCP23017— I2C 16-bit expander, up to 8 chips (0x20–0x27)
//
//  Relays are fully dynamic: add / remove at runtime via API.
//  Definitions saved to /relays.json on LittleFS.
//  Network config saved to /config.json on LittleFS.
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <PubSubClient.h>
#include <time.h>

// ── I2C pins (change if your board uses different pins) ──────
#define I2C_SDA 21
#define I2C_SCL 22

// ── AP fallback (when WiFi credentials missing/wrong) ────────
#define AP_SSID      "ESP32-Relay"
#define AP_PASS      "relay1234"
#define OTA_PASSWORD "relay_ota"

// ── Relay limits ─────────────────────────────────────────────
// GPIO: limited by ESP32 pins
// PCF8574:  8 chips × 8 pins  = 64
// MCP23017: 8 chips × 16 pins = 128
#define MAX_RELAYS      128
#define MAX_PATTERN_STEPS 16

// ============================================================
//  EXPANDER TYPES
// ============================================================
enum ExpanderType : uint8_t { EXP_GPIO = 0, EXP_PCF8574, EXP_MCP23017 };

// ============================================================
//  STRUCTS
// ============================================================
struct Schedule {
  bool    enabled;
  uint8_t onHour, onMin;
  uint8_t offHour, offMin;
  uint8_t days;   // bitmask bit0=Sun … bit6=Sat, 0x7F = every day
};

struct RelayDef {
  char         name[24];
  ExpanderType expType;
  uint8_t      addr;       // I2C address for expanders (0x20–0x27)
  uint8_t      pin;        // GPIO pin or expander pin (MCP23017: 0–15)
  bool         activeLow;
};

struct RelayRuntime {
  bool          state;
  unsigned long timerEnd;
  Schedule      schedule;
};

struct PatternStep { uint8_t mask; uint16_t durationMs; };

struct PatternEngine {
  bool        active;
  PatternStep steps[MAX_PATTERN_STEPS];
  int         numSteps, currentStep, repeat;
  unsigned long stepEnd;
};

// ============================================================
//  NETWORK CONFIG
// ============================================================
struct Config {
  char     wifi_ssid[64];
  char     wifi_pass[64];
  char     hostname[32];
  bool     mqtt_enabled;
  char     mqtt_broker[64];
  uint16_t mqtt_port;
  char     mqtt_user[32];
  char     mqtt_pass[32];
  char     mqtt_prefix[32];
  char     mqtt_group_topic[80]; // WLED group topic (empty = disabled)
  uint16_t mqtt_state_interval;  // seconds; 0 = off
  int32_t  gmt_offset;
};

// ============================================================
//  GLOBALS
// ============================================================
Config       cfg;
RelayDef     relayDefs[MAX_RELAYS];
RelayRuntime relayRt[MAX_RELAYS];
int          numRelays = 0;

PatternEngine  pattern;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");          // WLED-compatible WebSocket
WiFiClient     wifiClient;
PubSubClient   mqtt(wifiClient);

// I2C expander output state caches (index = addr - 0x20)
uint8_t pcf8574State[8];
uint8_t mcp23017StateA[8];   // port A (pins 0–7)
uint8_t mcp23017StateB[8];   // port B (pins 8–15)
bool    pcf8574Used[8];
bool    mcp23017Used[8];

unsigned long lastScheduleMs = 0;
int           lastCheckedMin  = -1;
unsigned long lastMqttRetryMs = 0;
unsigned long lastStateMs     = 0;
bool          externalPresent = false;
unsigned long externalSeenMs  = 0;

// ============================================================
//  ── I2C LOW-LEVEL DRIVERS ───────────────────────────────────
// ============================================================

// ── PCF8574 ─────────────────────────────────────────────────
// Simple 8-bit I/O expander. Writing 0 = LOW, 1 = HIGH.
// Internal pull-ups mean unset pins float HIGH (safe).
void pcf8574Write(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(val);
  Wire.endTransmission();
}

// ── MCP23017 ─────────────────────────────────────────────────
// 16-bit I/O expander. Registers (IOCON.BANK=0 default):
//   0x00 IODIRA  0x01 IODIRB  (direction: 0=output)
//   0x14 OLATA   0x15 OLATB   (output latch)
void mcp23017Init(uint8_t addr) {
  // Set both ports as OUTPUT
  Wire.beginTransmission(addr);
  Wire.write(0x00);  // IODIRA
  Wire.write(0x00);  // all output, port A
  Wire.endTransmission();
  Wire.beginTransmission(addr);
  Wire.write(0x01);  // IODIRB
  Wire.write(0x00);  // all output, port B
  Wire.endTransmission();
}
void mcp23017WriteA(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(0x14); Wire.write(val);
  Wire.endTransmission();
}
void mcp23017WriteB(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(0x15); Wire.write(val);
  Wire.endTransmission();
}

// ============================================================
//  ── RELAY HARDWARE WRITE ────────────────────────────────────
// ============================================================
void writeRelay(int idx, bool on) {
  if (idx < 0 || idx >= numRelays) return;
  RelayDef& d = relayDefs[idx];
  bool level = d.activeLow ? !on : on;  // physical pin level

  switch (d.expType) {
    case EXP_GPIO:
      digitalWrite(d.pin, level ? HIGH : LOW);
      break;

    case EXP_PCF8574: {
      int ai = d.addr - 0x20;
      if (ai < 0 || ai > 7) break;
      if (level) pcf8574State[ai] |=  (1 << d.pin);
      else       pcf8574State[ai] &= ~(1 << d.pin);
      pcf8574Write(d.addr, pcf8574State[ai]);
      break;
    }

    case EXP_MCP23017: {
      int ai = d.addr - 0x20;
      if (ai < 0 || ai > 7) break;
      if (d.pin < 8) {
        if (level) mcp23017StateA[ai] |=  (1 << d.pin);
        else       mcp23017StateA[ai] &= ~(1 << d.pin);
        mcp23017WriteA(d.addr, mcp23017StateA[ai]);
      } else {
        uint8_t bp = d.pin - 8;
        if (level) mcp23017StateB[ai] |=  (1 << bp);
        else       mcp23017StateB[ai] &= ~(1 << bp);
        mcp23017WriteB(d.addr, mcp23017StateB[ai]);
      }
      break;
    }
  }
}

// ============================================================
//  ── EXPANDER / GPIO INITIALIZER ─────────────────────────────
// ============================================================
// Call after loading relay definitions. Sets all relays to OFF,
// initializes MCP23017 direction registers, writes initial state.
void initRelayHardware() {
  // Reset caches — OFF default depends on activeLow per relay
  memset(pcf8574State,    0x00, sizeof(pcf8574State));
  memset(mcp23017StateA,  0x00, sizeof(mcp23017StateA));
  memset(mcp23017StateB,  0x00, sizeof(mcp23017StateB));
  memset(pcf8574Used,  false, sizeof(pcf8574Used));
  memset(mcp23017Used, false, sizeof(mcp23017Used));

  // PCF8574 starts at 0xFF (all HIGH). Active-low off = HIGH.
  // We'll compute correct OFF bits below.
  for (int ai = 0; ai < 8; ai++) pcf8574State[ai] = 0xFF;

  for (int i = 0; i < numRelays; i++) {
    RelayDef& d = relayDefs[i];
    int ai = d.addr - 0x20;

    // Compute "OFF" pin level
    bool offLevel = d.activeLow ? true : false;  // true=HIGH, false=LOW

    switch (d.expType) {
      case EXP_GPIO:
        if (d.pin < 40) {
          pinMode(d.pin, OUTPUT);
          digitalWrite(d.pin, offLevel ? HIGH : LOW);
        }
        break;

      case EXP_PCF8574:
        if (ai >= 0 && ai < 8) {
          pcf8574Used[ai] = true;
          if (offLevel) pcf8574State[ai] |=  (1 << d.pin);
          else          pcf8574State[ai] &= ~(1 << d.pin);
        }
        break;

      case EXP_MCP23017:
        if (ai >= 0 && ai < 8) {
          mcp23017Used[ai] = true;
          if (d.pin < 8) {
            if (offLevel) mcp23017StateA[ai] |=  (1 << d.pin);
            else          mcp23017StateA[ai] &= ~(1 << d.pin);
          } else {
            uint8_t bp = d.pin - 8;
            if (offLevel) mcp23017StateB[ai] |=  (1 << bp);
            else          mcp23017StateB[ai] &= ~(1 << bp);
          }
        }
        break;
    }

    relayRt[i].state   = false;
    relayRt[i].timerEnd = 0;
  }

  // Init and write all used expanders
  for (int ai = 0; ai < 8; ai++) {
    uint8_t addr = 0x20 + ai;
    if (pcf8574Used[ai]) {
      pcf8574Write(addr, pcf8574State[ai]);
      Serial.printf("[PCF8574]  0x%02X init → 0x%02X\n", addr, pcf8574State[ai]);
    }
    if (mcp23017Used[ai]) {
      mcp23017Init(addr);
      mcp23017WriteA(addr, mcp23017StateA[ai]);
      mcp23017WriteB(addr, mcp23017StateB[ai]);
      Serial.printf("[MCP23017] 0x%02X init → A:0x%02X B:0x%02X\n",
                    addr, mcp23017StateA[ai], mcp23017StateB[ai]);
    }
  }
}

// ============================================================
//  ── RELAY DEFINITIONS: LOAD / SAVE ──────────────────────────
// ============================================================
const char* RELAYS_FILE = "/relays.json";

void relayDefaults() { numRelays = 0; }

bool loadRelays() {
  File f = LittleFS.open(RELAYS_FILE, "r");
  if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();

  numRelays = 0;
  for (JsonObject obj : doc.as<JsonArray>()) {
    if (numRelays >= MAX_RELAYS) break;
    int i = numRelays;

    strlcpy(relayDefs[i].name, obj["name"] | "Relay", sizeof(relayDefs[i].name));
    relayDefs[i].pin       = obj["pin"]       | 0;
    relayDefs[i].activeLow = obj["activeLow"] | true;
    relayDefs[i].addr      = obj["addr"]      | 0x20;

    const char* t = obj["type"] | "gpio";
    if      (strcmp(t, "pcf8574")  == 0) relayDefs[i].expType = EXP_PCF8574;
    else if (strcmp(t, "mcp23017") == 0) relayDefs[i].expType = EXP_MCP23017;
    else                                 relayDefs[i].expType = EXP_GPIO;

    JsonObject s = obj["schedule"];
    relayRt[i].schedule.enabled  = s["enabled"] | false;
    relayRt[i].schedule.days     = s["days"]    | 0x7F;
    String on  = s["on"]  | String("00:00");
    String off = s["off"] | String("00:00");
    relayRt[i].schedule.onHour   = on.substring(0,2).toInt();
    relayRt[i].schedule.onMin    = on.substring(3,5).toInt();
    relayRt[i].schedule.offHour  = off.substring(0,2).toInt();
    relayRt[i].schedule.offMin   = off.substring(3,5).toInt();

    relayRt[i].state   = false;
    relayRt[i].timerEnd = 0;
    numRelays++;
  }
  return true;
}

bool saveRelays() {
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject obj = arr.add<JsonObject>();
    obj["name"]      = relayDefs[i].name;
    obj["pin"]       = relayDefs[i].pin;
    obj["activeLow"] = relayDefs[i].activeLow;
    if (relayDefs[i].expType != EXP_GPIO) obj["addr"] = relayDefs[i].addr;
    switch (relayDefs[i].expType) {
      case EXP_PCF8574:  obj["type"] = "pcf8574";  break;
      case EXP_MCP23017: obj["type"] = "mcp23017"; break;
      default:           obj["type"] = "gpio";     break;
    }
    JsonObject s  = obj["schedule"].to<JsonObject>();
    s["enabled"]  = relayRt[i].schedule.enabled;
    s["days"]     = relayRt[i].schedule.days;
    char buf[6];
    snprintf(buf,sizeof(buf),"%02d:%02d",relayRt[i].schedule.onHour, relayRt[i].schedule.onMin);
    s["on"] = buf;
    snprintf(buf,sizeof(buf),"%02d:%02d",relayRt[i].schedule.offHour, relayRt[i].schedule.offMin);
    s["off"] = buf;
  }
  File f = LittleFS.open(RELAYS_FILE, "w");
  if (!f) return false;
  serializeJson(doc, f);
  f.close();
  return true;
}

// ============================================================
//  ── NETWORK CONFIG: LOAD / SAVE ────────────────────────────
// ============================================================
const char* CONFIG_FILE = "/config.json";

void configDefaults() {
  strlcpy(cfg.wifi_ssid,     "",           sizeof(cfg.wifi_ssid));
  strlcpy(cfg.wifi_pass,     "",           sizeof(cfg.wifi_pass));
  strlcpy(cfg.hostname,      "relaycrtl",  sizeof(cfg.hostname));
  cfg.mqtt_enabled  = false;
  strlcpy(cfg.mqtt_broker,   "",           sizeof(cfg.mqtt_broker));
  cfg.mqtt_port     = 1883;
  strlcpy(cfg.mqtt_user,     "",           sizeof(cfg.mqtt_user));
  strlcpy(cfg.mqtt_pass,     "",           sizeof(cfg.mqtt_pass));
  strlcpy(cfg.mqtt_prefix,   "home/relay", sizeof(cfg.mqtt_prefix));
  cfg.mqtt_state_interval = 0;
  cfg.gmt_offset    = 0;
}

bool loadConfig() {
  File f = LittleFS.open(CONFIG_FILE, "r");
  if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();
  strlcpy(cfg.wifi_ssid,     doc["wifi_ssid"]     | "", sizeof(cfg.wifi_ssid));
  strlcpy(cfg.wifi_pass,     doc["wifi_pass"]     | "", sizeof(cfg.wifi_pass));
  strlcpy(cfg.hostname,      doc["hostname"]      | "relaycrtl", sizeof(cfg.hostname));
  cfg.mqtt_enabled   = doc["mqtt_enabled"]   | false;
  strlcpy(cfg.mqtt_broker,   doc["mqtt_broker"]   | "", sizeof(cfg.mqtt_broker));
  cfg.mqtt_port      = doc["mqtt_port"]      | 1883;
  strlcpy(cfg.mqtt_user,     doc["mqtt_user"]     | "", sizeof(cfg.mqtt_user));
  strlcpy(cfg.mqtt_pass,     doc["mqtt_pass"]     | "", sizeof(cfg.mqtt_pass));
  strlcpy(cfg.mqtt_prefix,   doc["mqtt_prefix"]   | "home/relay", sizeof(cfg.mqtt_prefix));
  strlcpy(cfg.mqtt_group_topic, doc["mqtt_group_topic"] | "", sizeof(cfg.mqtt_group_topic));
  cfg.mqtt_state_interval = doc["mqtt_state_interval"] | 0;
  cfg.gmt_offset     = doc["gmt_offset"]     | 0;
  return true;
}

bool saveConfig() {
  JsonDocument doc;
  doc["wifi_ssid"] = cfg.wifi_ssid; doc["wifi_pass"] = cfg.wifi_pass;
  doc["hostname"]  = cfg.hostname;
  doc["mqtt_enabled"] = cfg.mqtt_enabled; doc["mqtt_broker"] = cfg.mqtt_broker;
  doc["mqtt_port"]  = cfg.mqtt_port;  doc["mqtt_user"] = cfg.mqtt_user;
  doc["mqtt_pass"]  = cfg.mqtt_pass;  doc["mqtt_prefix"] = cfg.mqtt_prefix;
  doc["mqtt_group_topic"] = cfg.mqtt_group_topic;
  doc["mqtt_state_interval"] = cfg.mqtt_state_interval;
  doc["gmt_offset"] = cfg.gmt_offset;
  File f = LittleFS.open(CONFIG_FILE, "w");
  if (!f) return false;
  serializeJson(doc, f); f.close(); return true;
}

// ============================================================
//  ── RELAY CONTROL ───────────────────────────────────────────
// ============================================================
void mqttPublishState(int idx);  // forward declare
void wsNotifyAll();              // forward declare

void setRelay(int idx, bool on) {
  if (idx < 0 || idx >= numRelays) return;
  relayRt[idx].state   = on;
  relayRt[idx].timerEnd = 0;
  writeRelay(idx, on);
  mqttPublishState(idx);
  wsNotifyAll();
}

void pulseRelay(int idx, uint32_t ms) {
  if (idx < 0 || idx >= numRelays) return;
  relayRt[idx].state   = true;
  relayRt[idx].timerEnd = millis() + ms;
  writeRelay(idx, true);
  mqttPublishState(idx);
}

void timerRelay(int idx, uint32_t sec) { pulseRelay(idx, sec * 1000UL); }

void allOff() {
  for (int i = 0; i < numRelays; i++) setRelay(i, false);
  pattern.active = false;
}

// ── Dynamic add / remove ─────────────────────────────────────
bool addRelay(const char* name, ExpanderType expType,
              uint8_t addr, uint8_t pin, bool activeLow) {
  if (numRelays >= MAX_RELAYS) return false;
  int i = numRelays;

  strlcpy(relayDefs[i].name, name, sizeof(relayDefs[i].name));
  relayDefs[i].expType   = expType;
  relayDefs[i].addr      = addr;
  relayDefs[i].pin       = pin;
  relayDefs[i].activeLow = activeLow;
  relayRt[i] = {false, 0, {false, 0, 0, 0, 0, 0x7F}};

  int ai = addr - 0x20;
  bool offLevel = activeLow ? true : false;

  switch (expType) {
    case EXP_GPIO:
      if (pin < 40) { pinMode(pin, OUTPUT); digitalWrite(pin, offLevel ? HIGH : LOW); }
      break;

    case EXP_PCF8574:
      if (ai >= 0 && ai < 8) {
        if (!pcf8574Used[ai]) {
          pcf8574Used[ai] = true;
          pcf8574State[ai] = 0xFF;  // safe default
          pcf8574Write(addr, pcf8574State[ai]);
        }
        if (offLevel) pcf8574State[ai] |=  (1 << pin);
        else          pcf8574State[ai] &= ~(1 << pin);
        pcf8574Write(addr, pcf8574State[ai]);
      }
      break;

    case EXP_MCP23017:
      if (ai >= 0 && ai < 8) {
        if (!mcp23017Used[ai]) {
          mcp23017Used[ai] = true;
          mcp23017StateA[ai] = 0; mcp23017StateB[ai] = 0;
          mcp23017Init(addr);
        }
        if (pin < 8) {
          if (offLevel) mcp23017StateA[ai] |=  (1 << pin);
          else          mcp23017StateA[ai] &= ~(1 << pin);
          mcp23017WriteA(addr, mcp23017StateA[ai]);
        } else {
          uint8_t bp = pin - 8;
          if (offLevel) mcp23017StateB[ai] |=  (1 << bp);
          else          mcp23017StateB[ai] &= ~(1 << bp);
          mcp23017WriteB(addr, mcp23017StateB[ai]);
        }
      }
      break;
  }

  numRelays++;
  return true;
}

bool removeRelay(int idx) {
  if (idx < 0 || idx >= numRelays) return false;
  writeRelay(idx, false);         // turn off before removing
  pattern.active = false;         // stop pattern (indices shift)
  for (int i = idx; i < numRelays - 1; i++) {
    relayDefs[i] = relayDefs[i + 1];
    relayRt[i]   = relayRt[i + 1];
  }
  numRelays--;
  return true;
}

// ============================================================
//  ── PATTERN ENGINE ──────────────────────────────────────────
// ============================================================
void startPattern(PatternStep* steps, int n, int repeat) {
  if (n == 0) return;
  allOff();
  memcpy(pattern.steps, steps, sizeof(PatternStep) * n);
  pattern.numSteps = n; pattern.currentStep = 0;
  pattern.repeat = repeat; pattern.active = true;
  pattern.stepEnd = millis() + steps[0].durationMs;
  for (int i = 0; i < numRelays; i++)
    writeRelay(i, (steps[0].mask >> i) & 1);
}

void tickPattern() {
  if (!pattern.active) return;
  if (millis() < pattern.stepEnd) return;
  pattern.currentStep++;
  if (pattern.currentStep >= pattern.numSteps) {
    if (pattern.repeat == 0) { allOff(); pattern.active = false; return; }
    if (pattern.repeat > 0) pattern.repeat--;
    pattern.currentStep = 0;
  }
  PatternStep& s = pattern.steps[pattern.currentStep];
  pattern.stepEnd = millis() + s.durationMs;
  for (int i = 0; i < numRelays; i++)
    writeRelay(i, (s.mask >> i) & 1);
}

// ============================================================
//  ── SCHEDULE ENGINE ─────────────────────────────────────────
// ============================================================
void checkSchedules() {
  struct tm t;
  if (!getLocalTime(&t)) return;
  int key = t.tm_hour * 60 + t.tm_min;
  if (key == lastCheckedMin) return;
  lastCheckedMin = key;
  uint8_t dayBit = 1 << t.tm_wday;
  for (int i = 0; i < numRelays; i++) {
    Schedule& s = relayRt[i].schedule;
    if (!s.enabled || !(s.days & dayBit)) continue;
    if (t.tm_hour == s.onHour  && t.tm_min == s.onMin)  setRelay(i, true);
    if (t.tm_hour == s.offHour && t.tm_min == s.offMin) setRelay(i, false);
  }
}

// ============================================================
//  ── MQTT  (WLED-style topics)
//
//  SUBSCRIBE (input):
//    {prefix}             → ON / OFF / T  (all relays)
//    {prefix}/api         → JSON API  (main control topic)
//    {prefix}/relay/N     → ON / OFF / T  (single relay)
//    {prefix}/relay/N/api → JSON API  (single relay)
//    {prefix}/ping        → request state push
//    {prefix}/presence    → online / offline  (external web LWT)
//
//  PUBLISH (output):
//    {prefix}/v           → full JSON state  (retained)
//    {prefix}/relay/N/v   → "on" / "off"  (retained)
//    {prefix}/status      → online / offline  (LWT)
// ============================================================

// ── Per-relay state → {prefix}/relay/N/v ────────────────────
void mqttPublishRelayState(int idx) {
  if (!cfg.mqtt_enabled || !mqtt.connected() || idx < 0 || idx >= numRelays) return;
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/relay/%d/v", cfg.mqtt_prefix, idx);
  mqtt.publish(topic, relayRt[idx].state ? "on" : "off", true);
}

void mqttPublishAll() { for (int i = 0; i < numRelays; i++) mqttPublishRelayState(i); }

// ── Backward-compat alias used by setRelay/pulseRelay etc. ──
void mqttPublishState(int idx) { mqttPublishRelayState(idx); }


// ── Full JSON state → {prefix}/v  (retained) ────────────────
// {
//   "on": true,          ← true if ANY relay is on
//   "num": 4,
//   "ip": "...",
//   "hostname": "...",
//   "relays": [
//     {"id":0,"name":"Pump","on":true,"timer":0},
//     ...
//   ]
// }
void mqttPublishFullState() {
  if (!cfg.mqtt_enabled || !mqtt.connected()) return;
  JsonDocument doc;
  bool anyOn = false;
  JsonArray arr = doc["relays"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject r = arr.add<JsonObject>();
    r["id"]   = i;
    r["name"] = relayDefs[i].name;
    r["on"]   = relayRt[i].state;
    long rem  = relayRt[i].timerEnd > 0 ? (long)((relayRt[i].timerEnd - millis()) / 1000) : 0;
    r["timer"] = max(0L, rem);
    if (relayRt[i].state) anyOn = true;
  }
  doc["on"]       = anyOn;
  doc["num"]      = numRelays;
  doc["ip"]       = WiFi.localIP().toString();
  doc["hostname"] = cfg.hostname;
  char buf[2048]; serializeJson(doc, buf, sizeof(buf));
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/v", cfg.mqtt_prefix);
  mqtt.publish(topic, buf, true);

  // WLED-compatible additional topics
  bool anyOn = false;
  for (int i = 0; i < numRelays; i++) if (relayRt[i].state) { anyOn = true; break; }
  snprintf(topic, sizeof(topic), "%s/g", cfg.mqtt_prefix);
  mqtt.publish(topic, anyOn ? "255" : "0", true);   // brightness
  snprintf(topic, sizeof(topic), "%s/c", cfg.mqtt_prefix);
  mqtt.publish(topic, "#FFFFFF", true);              // color (relays = binary, always white)

  lastStateMs = millis();
  Serial.println("[MQTT] State → /v /g /c");
}

// ── Apply string command to one relay ───────────────────────
// Accepts: ON, OFF, T, TOGGLE, 1, 0, PULSE:ms, TIMER:sec
void applyRelayStr(int id, const char* raw) {
  if (id < 0 || id >= numRelays) return;
  String s = String(raw); s.trim(); s.toUpperCase();
  if (s=="ON"  || s=="1" || s=="TRUE")  { setRelay(id, true);  return; }
  if (s=="OFF" || s=="0" || s=="FALSE") { setRelay(id, false); return; }
  if (s=="T"   || s=="TOGGLE")          { setRelay(id, !relayRt[id].state); return; }
  if (s.startsWith("PULSE:")) { pulseRelay(id, s.substring(6).toInt()); return; }
  if (s.startsWith("TIMER:")) { timerRelay(id, s.substring(6).toInt()); return; }
}

// ── Apply JSON command to one relay ─────────────────────────
// {"on":true}  {"on":"t"}  {"pulse":500}  {"timer":30}
void applyRelayJson(int id, JsonObject& b) {
  if (id < 0 || id >= numRelays) return;
  if (b.containsKey("on")) {
    JsonVariant v = b["on"];
    if (v.is<bool>())         { setRelay(id, v.as<bool>()); return; }
    if (v.is<int>())          { setRelay(id, v.as<int>() != 0); return; }
    String sv = v.as<String>(); sv.trim(); sv.toUpperCase();
    if (sv=="T"||sv=="TOGGLE")  { setRelay(id, !relayRt[id].state); return; }
    if (sv=="TRUE"||sv=="ON")   { setRelay(id, true);  return; }
    if (sv=="FALSE"||sv=="OFF") { setRelay(id, false); return; }
  }
  if (b.containsKey("pulse")) { pulseRelay(id, b["pulse"].as<uint32_t>()); return; }
  if (b.containsKey("timer")) { timerRelay(id, b["timer"].as<uint32_t>()); return; }
}

// ── Handle {prefix}/api JSON payload ────────────────────────
// Single relay:  {"relay":0, "on":true}
// All relays:    {"on":true}
// Relay array:   {"relays":[{"id":0,"on":true},{"id":1,"pulse":500}]}
// Pattern:       {"pattern":{"steps":[{"mask":3,"duration_ms":500}],"repeat":-1}}
// Pattern stop:  {"pattern":"stop"}  or  {"pattern":false}
void handleApiJson(JsonDocument& doc) {
  JsonObject root = doc.as<JsonObject>();

  // ── Pattern ─────────────────────────────────────────────
  if (root.containsKey("pattern")) {
    JsonVariant pv = root["pattern"];
    if (pv.is<bool>() && !pv.as<bool>()) { pattern.active = false; allOff(); return; }
    if (pv.is<const char*>()) {
      String ps = pv.as<String>(); ps.toUpperCase();
      if (ps=="STOP"||ps=="FALSE"||ps=="OFF") { pattern.active = false; allOff(); return; }
    }
    if (pv.is<JsonObject>()) {
      JsonObject po = pv.as<JsonObject>();
      JsonArray  arr = po["steps"].as<JsonArray>();
      if (!arr.isNull()) {
        int n = min((int)arr.size(), MAX_PATTERN_STEPS);
        PatternStep steps[MAX_PATTERN_STEPS];
        for (int i = 0; i < n; i++) {
          steps[i].mask = arr[i]["mask"] | 0;
          steps[i].durationMs = arr[i]["duration_ms"] | 500;
        }
        startPattern(steps, n, po["repeat"] | -1);
      }
    }
    return;
  }

  // ── Relay array ──────────────────────────────────────────
  if (root.containsKey("relays")) {
    JsonArray arr = root["relays"].as<JsonArray>();
    for (JsonObject item : arr) {
      int id = item["id"] | -1;
      if (id >= 0 && id < numRelays) applyRelayJson(id, item);
    }
    return;
  }

  // ── Single relay targeted ────────────────────────────────
  if (root.containsKey("relay")) {
    int id = root["relay"] | -1;
    if (id >= 0 && id < numRelays) applyRelayJson(id, root);
    return;
  }

  // ── Global on/off (no relay key = all relays) ────────────
  if (root.containsKey("on")) {
    JsonVariant v = root["on"];
    bool st = false;
    bool toggle = false;
    if (v.is<bool>())       st = v.as<bool>();
    else if (v.is<int>())   st = v.as<int>() != 0;
    else {
      String sv = v.as<String>(); sv.toUpperCase();
      if (sv=="T"||sv=="TOGGLE") toggle = true;
      else st = (sv=="TRUE"||sv=="ON"||sv=="1");
    }
    for (int i = 0; i < numRelays; i++)
      setRelay(i, toggle ? !relayRt[i].state : st);
  }
}

// ── Parse WLED HTTP-style API query string ───────────────────
// e.g. "T=1" "A=255" "T=2&SS=0&SV=1" "FX=0" (FX/SX/etc are no-ops)
void applyHttpApiStr(const char* qs) {
  String s = String(qs);
  // Split by & and handle each param
  int start = 0;
  while (start < (int)s.length()) {
    int amp = s.indexOf('&', start);
    if (amp == -1) amp = s.length();
    String pair = s.substring(start, amp);
    int eq = pair.indexOf('=');
    String key = (eq >= 0) ? pair.substring(0, eq) : pair;
    String val = (eq >= 0) ? pair.substring(eq + 1) : "";
    key.toUpperCase();
    if (key == "T") {
      int v = val.toInt();
      if (v == 0)      for(int i=0;i<numRelays;i++) setRelay(i,false);
      else if (v == 1) for(int i=0;i<numRelays;i++) setRelay(i,true);
      else if (v == 2) for(int i=0;i<numRelays;i++) setRelay(i,!relayRt[i].state);
    }
    else if (key == "A") {
      int a = val.toInt();
      bool s2 = (a > 0);
      for(int i=0;i<numRelays;i++) setRelay(i,s2);
    }
    else if (key == "NL") {
      int nl = val.toInt();
      if (nl == 0) for(int i=0;i<numRelays;i++) setRelay(i,false);
      else for(int i=0;i<numRelays;i++) timerRelay(i, (uint32_t)nl * 60);
    }
    else if (key == "SB") {
      // handled after full parse (needs SS= context)
    }
    else if (key == "FX") {
      if (val.toInt() == 0) pattern.active = false;
    }
    // SV handled together with SS by scanning full string
    start = amp + 1;
  }
  // Handle SS+SV pair (WLED segment on/off)
  if (s.indexOf("SS=") >= 0 && s.indexOf("SV=") >= 0) {
    int ssPos = s.indexOf("SS=") + 3;
    int svPos = s.indexOf("SV=") + 3;
    int id = s.substring(ssPos).toInt();
    int sv = s.substring(svPos).toInt();
    if (id >= 0 && id < numRelays) setRelay(id, sv != 0);
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  if (len == 0) return;
  payload[len] = '\0';
  String t      = String(topic);
  String prefix = String(cfg.mqtt_prefix);
  String grp    = String(cfg.mqtt_group_topic);

  // ── Parse JSON if payload starts with { ─────────────────
  JsonDocument jdoc;
  bool isJson = (payload[0] == '{');
  if (isJson && deserializeJson(jdoc, (char*)payload) != DeserializationError::Ok)
    isJson = false;

  // ── Helper: check if topic matches device or group topic ─
  // Handles routing identical logic to both device + group topics
  auto handleForPrefix = [&](const String& pfx) {
    // ─── {pfx}  →  ON / OFF / T / brightness ──────────────
    if (t == pfx) {
      if (isJson) { handleApiJson(jdoc); }
      else {
        String s = String((char*)payload); s.trim();
        // Numeric brightness? (WLED sends 0-255 as ASCII int)
        bool isNum = true;
        for (unsigned i = 0; i < s.length(); i++) if (!isDigit(s[i])) { isNum = false; break; }
        if (isNum) {
          int bri = s.toInt();
          for (int i = 0; i < numRelays; i++) setRelay(i, bri > 0);
        } else {
          for (int i = 0; i < numRelays; i++) applyRelayStr(i, s.c_str());
        }
      }
      mqttPublishFullState();
      return true;
    }
    // ─── {pfx}/api  →  JSON or HTTP-style API string ───────
    if (t == pfx + "/api") {
      if (isJson) {
        // WLED JSON API: could be state object with "on","seg", etc.
        if (jdoc.containsKey("on") || jdoc.containsKey("seg") || jdoc.containsKey("bri"))
          applyWledState(jdoc);
        else
          handleApiJson(jdoc);
      } else {
        // HTTP-style query string, e.g. "T=1" or "T=2&SS=0&SV=1"
        String s = String((char*)payload); s.trim();
        if (s.indexOf('=') >= 0) applyHttpApiStr(s.c_str());
        else for (int i = 0; i < numRelays; i++) applyRelayStr(i, s.c_str());
      }
      mqttPublishFullState();
      return true;
    }
    // ─── {pfx}/col  →  color (no-op, just ack) ────────────
    if (t == pfx + "/col") {
      // Relays have no colour — accept but ignore
      return true;
    }
    // ─── {pfx}/relay/N  or  {pfx}/relay/N/api ─────────────
    {
      String relBase = pfx + "/relay/";
      if (t.startsWith(relBase)) {
        String rest = t.substring(relBase.length());
        bool isApiSuffix = rest.endsWith("/api");
        if (isApiSuffix) rest = rest.substring(0, rest.length() - 4);
        int id = rest.toInt();
        if (id >= 0 && id < numRelays) {
          if (isJson) applyRelayJson(id, jdoc.as<JsonObject>());
          else        applyRelayStr(id, (char*)payload);
          mqttPublishRelayState(id);
          mqttPublishFullState();
        }
        return true;
      }
    }
    // ─── {pfx}/ping ────────────────────────────────────────
    if (t == pfx + "/ping") {
      mqttPublishFullState(); mqttPublishAll(); return true;
    }
    // ─── {pfx}/presence ────────────────────────────────────
    if (t == pfx + "/presence") {
      String val = String((char*)payload); val.trim();
      if (val == "online") {
        externalPresent = true; externalSeenMs = millis();
        mqttPublishFullState(); mqttPublishAll();
      } else { externalPresent = false; }
      return true;
    }
    return false;
  };

  // Route to device topic first
  if (handleForPrefix(prefix)) return;
  // Then try group topic (if configured)
  if (grp.length() > 0) handleForPrefix(grp);
}

void mqttConnect() {
  if (!cfg.mqtt_enabled || strlen(cfg.mqtt_broker) == 0) return;
  if (WiFi.status() != WL_CONNECTED) return;
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "relay-%06X", (uint32_t)ESP.getEfuseMac());
  char lwtTopic[80];
  snprintf(lwtTopic, sizeof(lwtTopic), "%s/status", cfg.mqtt_prefix);
  mqtt.setServer(cfg.mqtt_broker, cfg.mqtt_port);
  mqtt.setCallback(mqttCallback);
  mqtt.setKeepAlive(60);
  bool ok = (strlen(cfg.mqtt_user) > 0)
    ? mqtt.connect(clientId, cfg.mqtt_user, cfg.mqtt_pass, lwtTopic, 1, true, "offline")
    : mqtt.connect(clientId, nullptr, nullptr, lwtTopic, 1, true, "offline");
  if (ok) {
    Serial.println("[MQTT] Connected");
    mqtt.publish(lwtTopic, "online", true);
    char sub[80];
    snprintf(sub, sizeof(sub), "%s",             cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/api",         cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/col",         cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/relay/+",     cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/relay/+/api", cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/ping",        cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/presence",    cfg.mqtt_prefix); mqtt.subscribe(sub);
    // Group topic subscriptions (WLED group topic compatibility)
    if (strlen(cfg.mqtt_group_topic) > 0) {
      mqtt.subscribe(cfg.mqtt_group_topic);
      snprintf(sub, sizeof(sub), "%s/api", cfg.mqtt_group_topic); mqtt.subscribe(sub);
      snprintf(sub, sizeof(sub), "%s/col", cfg.mqtt_group_topic); mqtt.subscribe(sub);
    }
    mqttPublishFullState();
    mqttPublishAll();
  } else Serial.printf("[MQTT] Failed rc=%d\n", mqtt.state());
}

// ============================================================
//  ── JSON HELPERS ────────────────────────────────────────────
// ============================================================
void relayToJson(int idx, JsonObject& obj) {
  RelayDef&     d = relayDefs[idx];
  RelayRuntime& r = relayRt[idx];
  obj["id"]    = idx;
  obj["name"]  = d.name;
  obj["state"] = r.state;
  obj["pin"]   = d.pin;
  obj["activeLow"] = d.activeLow;
  switch (d.expType) {
    case EXP_PCF8574:  obj["type"] = "pcf8574";  obj["addr"] = d.addr; break;
    case EXP_MCP23017: obj["type"] = "mcp23017"; obj["addr"] = d.addr; break;
    default:           obj["type"] = "gpio"; break;
  }
  long rem = r.timerEnd > 0 ? (long)((r.timerEnd - millis()) / 1000) : 0;
  obj["timer_remaining"] = max(0L, rem);
  JsonObject s = obj["schedule"].to<JsonObject>();
  s["enabled"] = r.schedule.enabled; s["days"] = r.schedule.days;
  char buf[6];
  snprintf(buf,sizeof(buf),"%02d:%02d",r.schedule.onHour,r.schedule.onMin);   s["on"]  = buf;
  snprintf(buf,sizeof(buf),"%02d:%02d",r.schedule.offHour,r.schedule.offMin); s["off"] = buf;
}

// ============================================================
//  ── WLED-COMPATIBLE HELPERS ─────────────────────────────────
// ============================================================

// ── Build WLED JSON state object ────────────────────────────
// Relays are mapped as WLED "segments": seg[].id = relay index
//   seg[].on   = relay state
//   seg[].bri  = 255 if on, 0 if off
// Root "on"  = true if any relay is on
// Root "bri" = 255 always (relay = binary, no dim)
String buildWledState() {
  JsonDocument doc;
  bool anyOn = false;
  JsonArray segs = doc["seg"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject s = segs.add<JsonObject>();
    s["id"]  = i;
    s["on"]  = relayRt[i].state;
    s["bri"] = relayRt[i].state ? 255 : 0;
    s["n"]   = relayDefs[i].name;
    long rem = relayRt[i].timerEnd > 0 ? (long)((relayRt[i].timerEnd - millis()) / 1000) : 0;
    s["timer"] = max(0L, rem);
    if (relayRt[i].state) anyOn = true;
  }
  doc["on"]  = anyOn;
  doc["bri"] = anyOn ? 255 : 0;
  doc["transition"] = 0;
  doc["ps"]  = -1;
  doc["pl"]  = -1;
  doc["mainseg"] = 0;
  String out; serializeJson(doc, out); return out;
}

// ── Build WLED info object ───────────────────────────────────
String buildWledInfo() {
  JsonDocument doc;
  doc["ver"]     = "0.14.0-relay";
  doc["vid"]     = 2403122;
  doc["name"]    = cfg.hostname;
  doc["udpport"] = 21324;
  doc["live"]    = false;
  doc["fxcount"] = 1;
  doc["palcount"]= 1;
  doc["arch"]    = "esp32";
  doc["brand"]   = "WLED-Relay";
  doc["product"] = "ESP32 Relay Controller";
  doc["mac"]     = String((uint32_t)ESP.getEfuseMac(), HEX);
  doc["ip"]      = WiFi.localIP().toString();
  doc["freeheap"]= ESP.getFreeHeap();
  doc["uptime"]  = millis() / 1000;
  JsonObject leds = doc["leds"].to<JsonObject>();
  leds["count"]  = numRelays;
  leds["rgbw"]   = false;
  leds["maxseg"] = MAX_RELAYS;
  leds["pwr"]    = 0;
  leds["maxpwr"] = 0;
  String out; serializeJson(doc, out); return out;
}

// ── Build full WLED /json response ──────────────────────────
String buildWledFull() {
  JsonDocument state; deserializeJson(state, buildWledState());
  JsonDocument info;  deserializeJson(info,  buildWledInfo());
  JsonDocument doc;
  doc["state"] = state;
  doc["info"]  = info;
  JsonArray fx  = doc["effects"].to<JsonArray>();  fx.add("Solid");
  JsonArray pal = doc["palettes"].to<JsonArray>(); pal.add("Default");
  String out; serializeJson(doc, out); return out;
}

// ── Build WLED XML response (HTTP API /win) ──────────────────
String buildWledXml() {
  bool anyOn = false;
  for (int i = 0; i < numRelays; i++) if (relayRt[i].state) { anyOn = true; break; }
  String x = "<vs>";
  x += "<ac>" + String(anyOn ? 255 : 0) + "</ac>";
  x += "<cl>FFFFFF</cl><cs>000000</cs>";
  x += "<ns>0</ns><nr>1</nr><nl>0</nl><nf>1</nf><nd>60</nd><nt>0</nt>";
  x += "<fx>0</fx><sx>127</sx><ix>127</ix><fp>0</fp><wv>-1</wv><ws>0</ws>";
  x += "<ps>-1</ps><pl>-1</pl><lm>0</lm>";
  // Per-relay as <seg> blocks
  for (int i = 0; i < numRelays; i++) {
    x += "<seg><id>" + String(i) + "</id>";
    x += "<on>" + String(relayRt[i].state ? 1 : 0) + "</on>";
    x += "<bri>" + String(relayRt[i].state ? 255 : 0) + "</bri>";
    x += "<n>" + String(relayDefs[i].name) + "</n></seg>";
  }
  x += "</vs>";
  return x;
}

// ── Apply a WLED-style JSON state payload ────────────────────
// Mirrors WLED's POST /json/state behaviour
void applyWledState(JsonDocument& doc) {
  JsonObject root = doc.as<JsonObject>();

  // Root "on" → all relays
  if (root.containsKey("on") && !root.containsKey("seg")) {
    JsonVariant v = root["on"];
    if (v.is<bool>())      { bool s = v.as<bool>(); for (int i=0;i<numRelays;i++) setRelay(i,s); }
    else if (v.is<int>())  { bool s = v.as<int>()!=0; for (int i=0;i<numRelays;i++) setRelay(i,s); }
    else {
      String sv = v.as<String>(); sv.toUpperCase();
      if (sv=="T"||sv=="TOGGLE") for(int i=0;i<numRelays;i++) setRelay(i,!relayRt[i].state);
      else { bool s=(sv=="TRUE"||sv=="ON"||sv=="1"); for(int i=0;i<numRelays;i++) setRelay(i,s); }
    }
  }

  // "bri" at root = 0 means all off, >0 means all on
  if (root.containsKey("bri") && !root.containsKey("seg")) {
    int bri = root["bri"] | -1;
    if (bri == 0) for (int i=0;i<numRelays;i++) setRelay(i, false);
    else if (bri > 0) for (int i=0;i<numRelays;i++) setRelay(i, true);
  }

  // "seg" array → per-relay (segment) control
  if (root.containsKey("seg")) {
    JsonVariant sv = root["seg"];
    auto applySegObj = [](JsonObject seg) {
      int id = seg["id"] | -1;
      if (id < 0 || id >= numRelays) return;
      if (seg.containsKey("on")) {
        JsonVariant v = seg["on"];
        if (v.is<bool>())     setRelay(id, v.as<bool>());
        else if (v.is<int>()) setRelay(id, v.as<int>() != 0);
        else {
          String s = v.as<String>(); s.toUpperCase();
          if (s=="T"||s=="TOGGLE") setRelay(id, !relayRt[id].state);
          else setRelay(id, s=="TRUE"||s=="ON"||s=="1");
        }
      }
      if (seg.containsKey("bri")) {
        int b = seg["bri"] | -1;
        if (b == 0) setRelay(id, false);
        else if (b > 0) setRelay(id, true);
      }
      if (seg.containsKey("pulse")) pulseRelay(id, seg["pulse"].as<uint32_t>());
      if (seg.containsKey("timer")) timerRelay(id, seg["timer"].as<uint32_t>());
    };
    if (sv.is<JsonArray>()) {
      for (JsonObject seg : sv.as<JsonArray>()) applySegObj(seg);
    } else if (sv.is<JsonObject>()) {
      applySegObj(sv.as<JsonObject>());
    }
  }

  // "v":true → nothing extra needed, caller sends full state back
}

// ── Notify all WebSocket clients of current state ───────────
void wsNotifyAll() {
  if (ws.count() == 0) return;
  // WLED WebSocket sends state+info object like GET /json/si
  JsonDocument state; deserializeJson(state, buildWledState());
  JsonDocument info;  deserializeJson(info,  buildWledInfo());
  JsonDocument doc;
  doc["state"] = state;
  doc["info"]  = info;
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

// ── WebSocket event handler ──────────────────────────────────
void onWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] client #%u connected\n", client->id());
    // Send full state+info on connect (WLED behaviour)
    JsonDocument state; deserializeJson(state, buildWledState());
    JsonDocument info;  deserializeJson(info,  buildWledInfo());
    JsonDocument doc; doc["state"] = state; doc["info"] = info;
    String out; serializeJson(doc, out);
    client->text(out);
  }
  else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] client #%u disconnected\n", client->id());
  }
  else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info2 = (AwsFrameInfo*)arg;
    if (info2->final && info2->index == 0 && info2->len == len && info2->opcode == WS_TEXT) {
      data[len] = 0;
      JsonDocument doc;
      if (deserializeJson(doc, (char*)data) == DeserializationError::Ok) {
        JsonObject root = doc.as<JsonObject>();
        if (root.containsKey("v") && root["v"].as<bool>()) {
          // {"v":true} → send full state
          client->text(buildWledFull());
          return;
        }
        if (root.containsKey("lv")) {
          // {"lv":true} → live mode not needed for relays, just send state
          client->text(buildWledState());
          return;
        }
        applyWledState(doc);
        wsNotifyAll();
      }
    }
  }
}

// ============================================================
//  ── HTTP API ────────────────────────────────────────────────
// ============================================================
void setupAPI() {

  // GET /api/relays
  server.on("/api/relays", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument doc; JsonArray arr = doc.to<JsonArray>();
    for (int i = 0; i < numRelays; i++) { JsonObject o = arr.add<JsonObject>(); relayToJson(i, o); }
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // GET /api/relay?id=N
  server.on("/api/relay", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
    int id = req->getParam("id")->value().toInt();
    if (id < 0 || id >= numRelays) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
    JsonDocument doc; JsonObject o = doc.to<JsonObject>(); relayToJson(id, o);
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  // POST /api/relay?id=N  — control + name + schedule
  auto* relayPost = new AsyncCallbackJsonWebHandler("/api/relay",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
      int id = req->getParam("id")->value().toInt();
      if (id < 0 || id >= numRelays) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
      JsonObject body = json.as<JsonObject>();
      if (body.containsKey("name"))  strlcpy(relayDefs[id].name, body["name"].as<const char*>(), sizeof(relayDefs[id].name));
      if (body.containsKey("state")) setRelay(id, body["state"].as<bool>());
      if (body.containsKey("pulse")) pulseRelay(id, body["pulse"].as<uint32_t>());
      if (body.containsKey("timer")) timerRelay(id, body["timer"].as<uint32_t>());
      if (body.containsKey("schedule")) {
        JsonObject s = body["schedule"];
        relayRt[id].schedule.enabled = s["enabled"] | false;
        relayRt[id].schedule.days    = s["days"]    | 0x7F;
        String on  = s["on"]  | String("00:00");
        String off = s["off"] | String("00:00");
        relayRt[id].schedule.onHour  = on.substring(0,2).toInt();
        relayRt[id].schedule.onMin   = on.substring(3,5).toInt();
        relayRt[id].schedule.offHour = off.substring(0,2).toInt();
        relayRt[id].schedule.offMin  = off.substring(3,5).toInt();
      }
      if (body.containsKey("name") || body.containsKey("schedule")) saveRelays();
      JsonDocument doc; JsonObject o = doc.to<JsonObject>(); relayToJson(id, o);
      String out; serializeJson(doc, out); req->send(200, "application/json", out);
    });
  server.addHandler(relayPost);

  // POST /api/relays/add  — { name, type, pin, addr, activeLow }
  auto* addPost = new AsyncCallbackJsonWebHandler("/api/relays/add",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject body = json.as<JsonObject>();
      const char* name      = body["name"]      | "Relay";
      const char* typeStr   = body["type"]      | "gpio";
      uint8_t pin           = body["pin"]       | 0;
      uint8_t addr          = body["addr"]      | 0x20;
      bool    activeLow     = body["activeLow"] | true;

      ExpanderType expType = EXP_GPIO;
      if      (strcmp(typeStr, "pcf8574")  == 0) expType = EXP_PCF8574;
      else if (strcmp(typeStr, "mcp23017") == 0) expType = EXP_MCP23017;

      if (numRelays >= MAX_RELAYS) {
        req->send(507, "application/json", "{\"error\":\"max relays reached\"}"); return;
      }
      // Validate pin range
      if (expType == EXP_PCF8574  && pin > 7)  { req->send(400, "application/json", "{\"error\":\"PCF8574 pin 0-7\"}"); return; }
      if (expType == EXP_MCP23017 && pin > 15) { req->send(400, "application/json", "{\"error\":\"MCP23017 pin 0-15\"}"); return; }
      if (expType != EXP_GPIO && (addr < 0x20 || addr > 0x27)) {
        req->send(400, "application/json", "{\"error\":\"I2C addr 0x20-0x27\"}"); return;
      }

      addRelay(name, expType, addr, pin, activeLow);
      saveRelays();

      JsonDocument doc; JsonObject o = doc.to<JsonObject>();
      relayToJson(numRelays - 1, o);
      String out; serializeJson(doc, out);
      req->send(201, "application/json", out);
    });
  server.addHandler(addPost);

  // POST /api/relay/remove?id=N
  server.on("/api/relay/remove", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
    int id = req->getParam("id")->value().toInt();
    if (!removeRelay(id)) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
    saveRelays();
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // POST /api/alloff
  server.on("/api/alloff", HTTP_POST, [](AsyncWebServerRequest* req) {
    allOff(); req->send(200, "application/json", "{\"ok\":true}");
  });

  // POST /api/pattern
  auto* patPost = new AsyncCallbackJsonWebHandler("/api/pattern",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject body = json.as<JsonObject>();
      JsonArray  arr  = body["steps"].as<JsonArray>();
      if (arr.isNull() || arr.size() == 0) { req->send(400, "application/json", "{\"error\":\"steps required\"}"); return; }
      int n = min((int)arr.size(), MAX_PATTERN_STEPS);
      PatternStep steps[MAX_PATTERN_STEPS];
      for (int i = 0; i < n; i++) { steps[i].mask = arr[i]["mask"] | 0; steps[i].durationMs = arr[i]["duration_ms"] | 500; }
      startPattern(steps, n, body["repeat"] | -1);
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(patPost);

  // POST /api/pattern/stop
  server.on("/api/pattern/stop", HTTP_POST, [](AsyncWebServerRequest* req) {
    pattern.active = false; allOff();
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // GET /api/i2c/scan  — detect I2C devices on the bus
  server.on("/api/i2c/scan", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument doc;
    JsonArray devices = doc["devices"].to<JsonArray>();
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        JsonObject d = devices.add<JsonObject>();
        d["addr"] = addr;
        char hex[7]; snprintf(hex, sizeof(hex), "0x%02X", addr);
        d["hex"] = hex;
        // guess type
        if (addr >= 0x20 && addr <= 0x27) d["guess"] = "PCF8574 or MCP23017";
        else d["guess"] = "unknown";
      }
    }
    doc["count"] = devices.size();
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // GET /api/status
  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument doc;
    doc["uptime_s"]       = millis() / 1000;
    doc["free_heap"]      = ESP.getFreeHeap();
    doc["wifi_rssi"]      = WiFi.RSSI();
    doc["ip"]             = WiFi.localIP().toString();
    doc["mdns_url"]       = String("http://") + cfg.hostname + ".local";
    doc["num_relays"]     = numRelays;
    doc["pattern_active"] = pattern.active;
    doc["mqtt_connected"] = mqtt.connected();
    doc["external_present"] = externalPresent;
    struct tm t; char buf[20];
    if (getLocalTime(&t)) { strftime(buf, sizeof(buf), "%H:%M:%S", &t); doc["time"] = buf; }
    else doc["time"] = "NTP sync...";
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  // GET /api/config
  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument doc;
    doc["wifi_ssid"] = cfg.wifi_ssid;
    doc["wifi_pass"] = strlen(cfg.wifi_pass) > 0 ? "••••••••" : "";
    doc["hostname"]  = cfg.hostname;
    doc["mqtt_enabled"] = cfg.mqtt_enabled; doc["mqtt_broker"] = cfg.mqtt_broker;
    doc["mqtt_port"] = cfg.mqtt_port; doc["mqtt_user"] = cfg.mqtt_user;
    doc["mqtt_pass"] = strlen(cfg.mqtt_pass) > 0 ? "••••••••" : "";
    doc["mqtt_prefix"] = cfg.mqtt_prefix;
    doc["mqtt_group_topic"] = cfg.mqtt_group_topic;
    doc["mqtt_state_interval"] = cfg.mqtt_state_interval;
    doc["gmt_offset"] = cfg.gmt_offset;
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  // POST /api/config
  auto* cfgPost = new AsyncCallbackJsonWebHandler("/api/config",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject b = json.as<JsonObject>();
      if (b.containsKey("wifi_ssid")) strlcpy(cfg.wifi_ssid, b["wifi_ssid"] | "", sizeof(cfg.wifi_ssid));
      if (b.containsKey("wifi_pass")) { const char* p = b["wifi_pass"] | ""; if (strcmp(p,"••••••••")!=0) strlcpy(cfg.wifi_pass, p, sizeof(cfg.wifi_pass)); }
      if (b.containsKey("hostname"))  strlcpy(cfg.hostname, b["hostname"] | "relaycrtl", sizeof(cfg.hostname));
      cfg.mqtt_enabled = b["mqtt_enabled"] | false;
      if (b.containsKey("mqtt_broker")) strlcpy(cfg.mqtt_broker, b["mqtt_broker"] | "", sizeof(cfg.mqtt_broker));
      if (b.containsKey("mqtt_port"))   cfg.mqtt_port = b["mqtt_port"] | 1883;
      if (b.containsKey("mqtt_user"))   strlcpy(cfg.mqtt_user, b["mqtt_user"] | "", sizeof(cfg.mqtt_user));
      if (b.containsKey("mqtt_pass"))   { const char* p = b["mqtt_pass"] | ""; if (strcmp(p,"••••••••")!=0) strlcpy(cfg.mqtt_pass, p, sizeof(cfg.mqtt_pass)); }
      if (b.containsKey("mqtt_prefix")) strlcpy(cfg.mqtt_prefix, b["mqtt_prefix"] | "home/relay", sizeof(cfg.mqtt_prefix));
      if (b.containsKey("mqtt_group_topic")) strlcpy(cfg.mqtt_group_topic, b["mqtt_group_topic"] | "", sizeof(cfg.mqtt_group_topic));
      if (b.containsKey("mqtt_state_interval")) cfg.mqtt_state_interval = b["mqtt_state_interval"] | 0;
      if (b.containsKey("gmt_offset"))  cfg.gmt_offset = b["gmt_offset"] | 0;
      if (saveConfig()) { req->send(200, "application/json", "{\"ok\":true,\"reboot\":true}"); delay(500); ESP.restart(); }
      else req->send(500, "application/json", "{\"error\":\"save failed\"}");
    });
  server.addHandler(cfgPost);

  // ── WLED HTTP API (/win) ─────────────────────────────────────
  // GET /win&T=0/1/2  &A=bri  &SS=seg&SV=0/1  &SM=seg  &RB  &NL= etc.
  // Also handles POST /win (same params in body, just return XML)
  auto handleWin = [](AsyncWebServerRequest* req) {
    // T= master on/off/toggle
    if (req->hasParam("T")) {
      int t = req->getParam("T")->value().toInt();
      if (t == 0)      for(int i=0;i<numRelays;i++) setRelay(i,false);
      else if (t == 1) for(int i=0;i<numRelays;i++) setRelay(i,true);
      else if (t == 2) for(int i=0;i<numRelays;i++) setRelay(i,!relayRt[i].state);
    }
    // A= brightness → >0 = all on, 0 = all off
    if (req->hasParam("A")) {
      int a = req->getParam("A")->value().toInt();
      for(int i=0;i<numRelays;i++) setRelay(i, a > 0);
    }
    // SS= + SV=  segment select + set value (relay on/off)
    if (req->hasParam("SS") && req->hasParam("SV")) {
      int id = req->getParam("SS")->value().toInt();
      int sv = req->getParam("SV")->value().toInt();
      if (id >= 0 && id < numRelays) setRelay(id, sv != 0);
    }
    // SM= main segment (set single relay on, all others off)
    if (req->hasParam("SM")) {
      int id = req->getParam("SM")->value().toInt();
      if (id >= 0 && id < numRelays) {
        for (int i=0;i<numRelays;i++) setRelay(i, i == id);
      }
    }
    // RB → reboot
    if (req->hasParam("RB")) {
      req->send(200, "text/xml", buildWledXml());
      delay(200); ESP.restart(); return;
    }
    // NL= nightlight (maps to timer: NL=X sets X-minute auto-off timer on all relays)
    if (req->hasParam("NL")) {
      int nl = req->getParam("NL")->value().toInt();
      if (nl == 0) { for(int i=0;i<numRelays;i++) setRelay(i,false); }
      else { for(int i=0;i<numRelays;i++) timerRelay(i, (uint32_t)nl * 60); }
    }
    // SB= segment brightness per selected segment (relay)
    // Must come after SS= processing above — re-read SS if present
    if (req->hasParam("SB")) {
      int sb = req->getParam("SB")->value().toInt();
      if (req->hasParam("SS")) {
        int id = req->getParam("SS")->value().toInt();
        if (id >= 0 && id < numRelays) setRelay(id, sb > 0);
      } else {
        for(int i=0;i<numRelays;i++) setRelay(i, sb > 0);
      }
    }
    // FX= effect index: 0 = stop pattern, 1+ = reserved (no-op for relay controller)
    if (req->hasParam("FX") && req->getParam("FX")->value().toInt() == 0) {
      pattern.active = false;
    }
    // R= reboot alias
    if (req->hasParam("R") && req->getParam("R")->value() == "1") {
      req->send(200, "text/xml", buildWledXml());
      delay(200); ESP.restart(); return;
    }
    wsNotifyAll();  // notify WS clients on any change
    req->send(200, "text/xml", buildWledXml());
  };
  server.on("/win", HTTP_GET,  handleWin);
  server.on("/win", HTTP_POST, handleWin);

  // ── WLED JSON API (/json, /json/state, /json/info) ───────────
  server.on("/json", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", buildWledFull());
  });
  server.on("/json/state", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", buildWledState());
  });
  server.on("/json/info", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", buildWledInfo());
  });
  server.on("/json/eff", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", "[\"Solid\"]");
  });
  server.on("/json/pal", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", "[\"Default\"]");
  });

  // GET /json/si  →  state + info  (WLED WebSocket equivalent)
  server.on("/json/si", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument state; deserializeJson(state, buildWledState());
    JsonDocument info;  deserializeJson(info,  buildWledInfo());
    JsonDocument doc; doc["state"] = state; doc["info"] = info;
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // POST /json  and  POST /json/state
  auto jsonStatePost = new AsyncCallbackJsonWebHandler("/json/state",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonDocument doc; doc.set(json);
      // {"v":true} → return full state
      bool returnFull = doc["v"] | false;
      applyWledState(doc);
      wsNotifyAll();
      if (returnFull) req->send(200, "application/json", buildWledFull());
      else             req->send(200, "application/json", buildWledState());
    });
  server.addHandler(jsonStatePost);

  auto jsonPost = new AsyncCallbackJsonWebHandler("/json",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonDocument doc; doc.set(json);
      // WLED: POST /json treats as state if it has state keys
      if (doc.containsKey("state")) {
        JsonDocument sub; sub.set(doc["state"]);
        applyWledState(sub);
      } else {
        applyWledState(doc);
      }
      wsNotifyAll();
      req->send(200, "application/json", buildWledFull());
    });
  server.addHandler(jsonPost);

  // ── WebSocket /ws ─────────────────────────────────────────────
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest* req) { req->send(404, "text/plain", "Not found"); });
}

// ============================================================
//  ── SETUP ───────────────────────────────────────────────────
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32 Relay Controller ===");

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.printf("[I2C] SDA=%d SCL=%d\n", I2C_SDA, I2C_SCL);

  if (!LittleFS.begin(true)) Serial.println("[WARN] LittleFS failed");
  else                       Serial.println("[OK] LittleFS mounted");

  configDefaults(); if (loadConfig()) Serial.println("[OK] config.json loaded");
  relayDefaults();
  if (loadRelays()) Serial.printf("[OK] relays.json loaded (%d relays)\n", numRelays);
  else              Serial.println("[INFO] No relays.json — add relays via web UI or configure.py");

  initRelayHardware();
  pattern.active = false;

  // WiFi
  WiFi.mode(WIFI_STA);
  if (strlen(cfg.wifi_ssid) > 0) {
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    Serial.printf("[WiFi] Connecting to '%s'", cfg.wifi_ssid);
    for (int i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) { delay(500); Serial.print("."); }
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] http://%s  or  http://%s.local\n",
      WiFi.localIP().toString().c_str(), cfg.hostname);
  } else {
    WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("\n[WiFi] AP mode → '%s'  http://192.168.4.1\n", AP_SSID);
  }

  if (MDNS.begin(cfg.hostname)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[mDNS] http://%s.local\n", cfg.hostname);
  }
  configTime(cfg.gmt_offset, 0, "pool.ntp.org", "time.nist.gov");

  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { Serial.println("[OTA] Start"); });
  ArduinoOTA.onEnd([]()   { Serial.println("[OTA] Done"); });
  ArduinoOTA.begin();
  Serial.println("[OK] OTA ready");

  if (cfg.mqtt_enabled) mqttConnect();

  setupAPI();
  server.begin();
  Serial.println("[OK] HTTP server started");
}

// ============================================================
//  ── LOOP ────────────────────────────────────────────────────
// ============================================================
void loop() {
  ArduinoOTA.handle();
  ws.cleanupClients();   // prevent WebSocket memory leak
  unsigned long now = millis();

  for (int i = 0; i < numRelays; i++) {
    if (relayRt[i].timerEnd > 0 && now >= relayRt[i].timerEnd) {
      relayRt[i].state = false; relayRt[i].timerEnd = 0;
      writeRelay(i, false); mqttPublishState(i);
    }
  }
  tickPattern();
  if (now - lastScheduleMs >= 1000) { lastScheduleMs = now; checkSchedules(); }
  if (cfg.mqtt_enabled) {
    if (mqtt.connected()) {
      mqtt.loop();
      // Auto state-push when external web is present, or on configured interval
      uint16_t iv = cfg.mqtt_state_interval;
      if (iv > 0 && externalPresent && (now - lastStateMs >= (unsigned long)iv * 1000UL)) {
        mqttPublishFullState();
      }
      // Presence timeout: if no ping in 3× interval, mark as gone
      if (externalPresent && iv > 0 && (now - externalSeenMs > (unsigned long)iv * 3000UL)) {
        externalPresent = false;
        Serial.println("[MQTT] External web presence timed out");
      }
    }
    else if (now - lastMqttRetryMs >= 30000) { lastMqttRetryMs = now; mqttConnect(); }
  }
}
