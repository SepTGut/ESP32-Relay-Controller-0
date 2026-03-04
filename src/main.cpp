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

PatternEngine pattern;
AsyncWebServer server(80);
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

void setRelay(int idx, bool on) {
  if (idx < 0 || idx >= numRelays) return;
  relayRt[idx].state   = on;
  relayRt[idx].timerEnd = 0;
  writeRelay(idx, on);
  mqttPublishState(idx);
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
//  ── MQTT ────────────────────────────────────────────────────
// ============================================================
void mqttPublishState(int idx) {
  if (!cfg.mqtt_enabled || !mqtt.connected() || idx < 0 || idx >= numRelays) return;
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/%d/state", cfg.mqtt_prefix, idx);
  mqtt.publish(topic, relayRt[idx].state ? "ON" : "OFF", true);
}

void mqttPublishAll() { for (int i = 0; i < numRelays; i++) mqttPublishState(i); }

// Full JSON state dump → {prefix}/state  (retained)
// {"ip":"...","relays":[{"id":0,"name":"...","state":false},…]}
void mqttPublishFullState() {
  if (!cfg.mqtt_enabled || !mqtt.connected()) return;
  JsonDocument doc;
  doc["ip"]       = WiFi.localIP().toString();
  doc["hostname"] = cfg.hostname;
  doc["num"]      = numRelays;
  JsonArray arr = doc["relays"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject r = arr.add<JsonObject>();
    r["id"]    = i;
    r["name"]  = relayDefs[i].name;
    r["state"] = relayRt[i].state;
    long rem = relayRt[i].timerEnd > 0 ? (long)((relayRt[i].timerEnd - millis()) / 1000) : 0;
    r["timer"] = max(0L, rem);
  }
  char buf[2048]; serializeJson(doc, buf, sizeof(buf));
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/state", cfg.mqtt_prefix);
  mqtt.publish(topic, buf, true);
  lastStateMs = millis();
  Serial.println("[MQTT] Full state published");
}

// ── Handle one relay command (string or JSON payload) ────────
void handleRelayCmd(int id, const char* rawPayload, JsonDocument* jdoc) {
  if (id < 0 || id >= numRelays) return;
  if (jdoc) {
    // JSON path
    JsonObject b = jdoc->as<JsonObject>();
    if (b.containsKey("state"))  { setRelay(id, b["state"].as<bool>());             return; }
    if (b.containsKey("pulse"))  { pulseRelay(id, b["pulse"].as<uint32_t>());        return; }
    if (b.containsKey("timer"))  { timerRelay(id, b["timer"].as<uint32_t>());        return; }
    if (b.containsKey("toggle")) { setRelay(id, !relayRt[id].state);                return; }
  } else {
    // String path
    String msg = String(rawPayload); msg.trim(); msg.toUpperCase();
    if (msg == "ON")               { setRelay(id, true);                             return; }
    if (msg == "OFF")              { setRelay(id, false);                            return; }
    if (msg == "TOGGLE")           { setRelay(id, !relayRt[id].state);              return; }
    if (msg.startsWith("PULSE:"))  { pulseRelay(id, msg.substring(6).toInt());      return; }
    if (msg.startsWith("TIMER:"))  { timerRelay(id, msg.substring(6).toInt());      return; }
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  if (len == 0) return;
  payload[len] = '\0';
  String t = String(topic);
  String prefix = String(cfg.mqtt_prefix);

  // ── Detect JSON payload ──────────────────────────────────
  JsonDocument jdoc;
  bool isJson = (payload[0] == '{');
  if (isJson && deserializeJson(jdoc, (char*)payload)) isJson = false;
  JsonDocument* jp = isJson ? &jdoc : nullptr;

  // ── {prefix}/ping  → publish full state ─────────────────
  if (t == prefix + "/ping") {
    mqttPublishFullState();
    return;
  }

  // ── {prefix}/presence  → external web presence ──────────
  if (t == prefix + "/presence") {
    String val = String((char*)payload); val.trim();
    if (val == "online") {
      externalPresent = true;
      externalSeenMs  = millis();
      mqttPublishFullState();   // push full state on connect
    } else {
      externalPresent = false;
    }
    return;
  }

  // ── {prefix}/alloff  → all OFF ──────────────────────────
  if (t == prefix + "/alloff") { allOff(); return; }

  // ── {prefix}/allon  → all ON ────────────────────────────
  if (t == prefix + "/allon") {
    for (int i = 0; i < numRelays; i++) setRelay(i, true);
    return;
  }

  // ── {prefix}/cmd  → JSON bulk/targeted command ──────────
  // {"id":0,"state":true} or {"id":"all","state":false}
  // or array: [{"id":0,"state":true},{"id":1,"pulse":500}]
  if (t == prefix + "/cmd") {
    if (!isJson) return;
    if (jdoc.is<JsonArray>()) {
      for (JsonObject item : jdoc.as<JsonArray>()) {
        JsonDocument sub; sub.set(item);
        int id = item["id"] | -1;
        if (id >= 0) handleRelayCmd(id, nullptr, &sub);
      }
    } else {
      JsonObject b = jdoc.as<JsonObject>();
      const char* idStr = b["id"] | "";
      if (strcmp(idStr, "all") == 0) {
        bool st = b["state"] | false;
        for (int i = 0; i < numRelays; i++) setRelay(i, st);
      } else {
        int id = b["id"] | -1;
        handleRelayCmd(id, nullptr, jp);
      }
    }
    return;
  }

  // ── {prefix}/json  → same as /cmd, alias ────────────────
  if (t == prefix + "/json") {
    // Re-enter as /cmd
    String fakeT = prefix + "/cmd";
    char fakeTc[80]; fakeT.toCharArray(fakeTc, sizeof(fakeTc));
    mqttCallback(fakeTc, payload, len);
    return;
  }

  // ── {prefix}/{id}/set  → per-relay control ──────────────
  String setBase = prefix + "/";
  if (t.startsWith(setBase) && t.endsWith("/set")) {
    int id = t.substring(setBase.length()).toInt();
    handleRelayCmd(id, (char*)payload, jp);
  }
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
    // Per-relay control
    snprintf(sub, sizeof(sub), "%s/+/set",    cfg.mqtt_prefix); mqtt.subscribe(sub);
    // Global topics
    snprintf(sub, sizeof(sub), "%s/alloff",   cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/allon",    cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/cmd",      cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/json",     cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/ping",     cfg.mqtt_prefix); mqtt.subscribe(sub);
    snprintf(sub, sizeof(sub), "%s/presence", cfg.mqtt_prefix); mqtt.subscribe(sub);
    mqttPublishFullState();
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
      if (b.containsKey("mqtt_state_interval")) cfg.mqtt_state_interval = b["mqtt_state_interval"] | 0;
      if (b.containsKey("gmt_offset"))  cfg.gmt_offset = b["gmt_offset"] | 0;
      if (saveConfig()) { req->send(200, "application/json", "{\"ok\":true,\"reboot\":true}"); delay(500); ESP.restart(); }
      else req->send(500, "application/json", "{\"error\":\"save failed\"}");
    });
  server.addHandler(cfgPost);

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
