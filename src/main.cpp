// ============================================================
//  ESP32 Relay Controller — main.cpp  (refactored)
//
//  Key design decisions:
//    • Deferred WS/MQTT notifications — wsPending/mqttPending
//      flags are set by all relay-control paths and flushed
//      exactly once per loop() tick by flushNotifications().
//      This prevents N WebSocket/MQTT messages when changing
//      N relays in a tight loop (allOff, pattern step, etc.).
//
//    • writeRelay()     — pure hardware write, zero side effects
//    • setRelayState()  — updates runtime + marks dirty flags
//    • setRelay()       — setRelayState() + immediate flush
//                         (used for single HTTP/WS operations)
//    • Batch helpers    — call setRelayState() in a loop,
//                         flush once after (allOff, applyWledState)
//
//    • buildWledFull()  — single JsonDocument, built directly.
//                         Old version: 5 allocs + 2 round-trips.
//
//    • mqttPublishFullState() — uses static char[] buffer,
//                         not a 2 KB stack-allocated array.
//
//    • I2C scan         — feeds esp_task_wdt between addresses.
//
//    • Pattern engine   — notifies WS/MQTT once per step change,
//                         not once per relay per step.
//
//    • Timer expiry     — collects all expirations in one pass,
//                         single WS/MQTT notify at end.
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
#include <esp_task_wdt.h>

// ── I2C pins ──────────────────────────────────────────────────
#define I2C_SDA 21
#define I2C_SCL 22

// ── AP fallback ───────────────────────────────────────────────
#define AP_SSID      "ESP32-Relay"
#define AP_PASS      "relay1234"
#define OTA_PASSWORD "relay_ota"

// ── Limits ────────────────────────────────────────────────────
#define MAX_RELAYS         128
#define MAX_PATTERN_STEPS   16
#define MQTT_BUF_SIZE     2560
#define MAX_SENSORS         32
#define SENSOR_NAME_LEN     24

// ── Heap guard — skip large JSON ops below this threshold ─────
#define HEAP_MIN_BYTES    20000

// ============================================================
//  TYPES
// ============================================================
enum ExpanderType : uint8_t { EXP_GPIO = 0, EXP_PCF8574, EXP_MCP23017 };

// Sensor automation: what happens to a linked relay when sensor fires
enum TriggerMode : uint8_t {
  TRIG_NONE        = 0,  // no automation
  TRIG_RELAY_ON    = 1,  // set relay ON  on active edge
  TRIG_RELAY_OFF   = 2,  // set relay OFF on active edge
  TRIG_RELAY_TOGGLE= 3,  // toggle relay  on active edge
  TRIG_RELAY_MIRROR= 4,  // relay always mirrors sensor state
};

struct SensorDef {
  char      name[SENSOR_NAME_LEN];
  uint8_t   pin;
  bool      activeLow;    // LOW = active/triggered (most NPN sensor modules)
  bool      pullup;       // enable internal INPUT_PULLUP
  uint16_t  debounce_ms;  // debounce window in ms
  int8_t    trigger_relay;// relay index to act on, -1 = none
  TriggerMode trigger_mode;
};

struct SensorRuntime {
  bool          state;         // current debounced logical state (true = active)
  bool          rawLast;       // last raw GPIO read (before debounce)
  unsigned long debounceEnd;   // millis() deadline for debounce; 0 = stable
  unsigned long lastChangeMs;  // when state last changed
};

struct Schedule {
  bool    enabled;
  uint8_t onHour,  onMin;
  uint8_t offHour, offMin;
  uint8_t days;   // bit0=Sun … bit6=Sat
};

struct RelayDef {
  char         name[24];
  ExpanderType expType;
  uint8_t      addr;        // I2C address 0x20–0x27
  uint8_t      pin;         // GPIO pin or expander pin (MCP23017: 0–15)
  bool         activeLow;
};

struct RelayRuntime {
  bool          state;
  unsigned long timerEnd;   // millis() deadline; 0 = no timer
  Schedule      schedule;
};

struct PatternStep { uint8_t mask; uint16_t durationMs; };

struct PatternEngine {
  bool        active;
  PatternStep steps[MAX_PATTERN_STEPS];
  int         numSteps, currentStep, repeat;
  unsigned long stepEnd;
};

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
  char     mqtt_group_topic[80];
  uint16_t mqtt_state_interval;   // seconds; 0 = push on change only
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
AsyncWebSocket ws("/ws");
WiFiClient     wifiClient;
PubSubClient   mqtt(wifiClient);

// Sensor globals
SensorDef     sensorDefs[MAX_SENSORS];
SensorRuntime sensorRt[MAX_SENSORS];
int           numSensors = 0;
static bool   sensorWsPending = false;  // sensor-only WS push flag

// Expander caches (index = addr - 0x20)
uint8_t pcf8574State[8];
uint8_t mcp23017StateA[8];
uint8_t mcp23017StateB[8];
bool    pcf8574Used[8];
bool    mcp23017Used[8];

// Deferred notification flags
static volatile bool wsPending   = false;
static volatile bool mqttPending = false;

unsigned long lastScheduleMs  = 0;
int           lastCheckedMin  = -1;
unsigned long lastMqttRetryMs = 0;
unsigned long lastStateMs     = 0;
bool          externalPresent = false;
unsigned long externalSeenMs  = 0;

// Static MQTT publish buffer — keeps 2.5 KB off the stack
static char mqttBuf[MQTT_BUF_SIZE];

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void flushNotifications();
void setRelayState(int idx, bool on);
void setRelay(int idx, bool on);
void pulseRelay(int idx, uint32_t ms);
void timerRelay(int idx, uint32_t sec);
void allOff();
bool addRelay(const char* name, ExpanderType expType,
              uint8_t addr, uint8_t pin, bool activeLow);
bool removeRelay(int idx);
void wsNotifyAll();
void mqttPublishFullState();
void mqttPublishRelayState(int idx);
void mqttPublishAll();
void applyWledState(JsonDocument& doc);
void applyRelayStr(int id, const char* raw);
void applyRelayJson(int id, JsonObject body);
void applyHttpApiStr(const char* qs);
void handleApiJson(JsonDocument& doc);
String buildWledState();
String buildWledInfo();
String buildWledFull();
String buildWledXml();
void relayToJson(int idx, JsonObject obj);

// Sensor forward declarations
bool addSensor(const char* name, uint8_t pin, bool activeLow,
               bool pullup, uint16_t debounce_ms,
               int8_t trigger_relay, TriggerMode trigger_mode);
bool removeSensor(int idx);
void initSensorHardware();
void tickSensors();
void mqttPublishSensorState(int idx);
bool saveSensors();
bool loadSensors();
void sensorToJson(int idx, JsonObject obj);

// ============================================================
//  I2C DRIVERS
// ============================================================
void pcf8574Write(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(val); Wire.endTransmission();
}

void mcp23017Init(uint8_t addr) {
  Wire.beginTransmission(addr); Wire.write(0x00); Wire.write(0x00); Wire.endTransmission(); // IODIRA
  Wire.beginTransmission(addr); Wire.write(0x01); Wire.write(0x00); Wire.endTransmission(); // IODIRB
}
void mcp23017WriteA(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(0x14); Wire.write(val); Wire.endTransmission();
}
void mcp23017WriteB(uint8_t addr, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(0x15); Wire.write(val); Wire.endTransmission();
}

// ============================================================
//  RELAY HARDWARE WRITE  (pure — no side effects)
// ============================================================
void writeRelay(int idx, bool on) {
  if (idx < 0 || idx >= numRelays) return;
  const RelayDef& d = relayDefs[idx];
  bool level = d.activeLow ? !on : on;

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
//  EXPANDER INITIALISER
// ============================================================
void initRelayHardware() {
  memset(pcf8574State,   0x00, sizeof(pcf8574State));
  memset(mcp23017StateA, 0x00, sizeof(mcp23017StateA));
  memset(mcp23017StateB, 0x00, sizeof(mcp23017StateB));
  memset(pcf8574Used,  false, sizeof(pcf8574Used));
  memset(mcp23017Used, false, sizeof(mcp23017Used));
  for (int ai = 0; ai < 8; ai++) pcf8574State[ai] = 0xFF; // safe default HIGH

  for (int i = 0; i < numRelays; i++) {
    const RelayDef& d = relayDefs[i];
    int ai = d.addr - 0x20;
    bool offLevel = d.activeLow;

    switch (d.expType) {
      case EXP_GPIO:
        if (d.pin < 40) { pinMode(d.pin, OUTPUT); digitalWrite(d.pin, offLevel ? HIGH : LOW); }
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
            if (offLevel) mcp23017StateA[ai] |=  (1 << d.pin); else mcp23017StateA[ai] &= ~(1 << d.pin);
          } else {
            uint8_t bp = d.pin - 8;
            if (offLevel) mcp23017StateB[ai] |=  (1 << bp); else mcp23017StateB[ai] &= ~(1 << bp);
          }
        }
        break;
    }
    relayRt[i].state    = false;
    relayRt[i].timerEnd = 0;
  }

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

// Rebuild expander caches after removeRelay() shifts the array.
void rebuildExpanderCaches() {
  memset(pcf8574State,   0x00, sizeof(pcf8574State));
  memset(mcp23017StateA, 0x00, sizeof(mcp23017StateA));
  memset(mcp23017StateB, 0x00, sizeof(mcp23017StateB));
  memset(pcf8574Used,  false, sizeof(pcf8574Used));
  memset(mcp23017Used, false, sizeof(mcp23017Used));
  for (int ai = 0; ai < 8; ai++) pcf8574State[ai] = 0xFF;

  for (int i = 0; i < numRelays; i++) {
    const RelayDef& d = relayDefs[i];
    const RelayRuntime& r = relayRt[i];
    int ai = d.addr - 0x20;
    bool level = d.activeLow ? !r.state : r.state;

    switch (d.expType) {
      case EXP_GPIO: if (d.pin < 40) pinMode(d.pin, OUTPUT); break;
      case EXP_PCF8574:
        if (ai >= 0 && ai < 8) {
          pcf8574Used[ai] = true;
          if (level) pcf8574State[ai] |=  (1 << d.pin); else pcf8574State[ai] &= ~(1 << d.pin);
        }
        break;
      case EXP_MCP23017:
        if (ai >= 0 && ai < 8) {
          mcp23017Used[ai] = true;
          if (d.pin < 8) {
            if (level) mcp23017StateA[ai] |=  (1 << d.pin); else mcp23017StateA[ai] &= ~(1 << d.pin);
          } else {
            uint8_t bp = d.pin - 8;
            if (level) mcp23017StateB[ai] |=  (1 << bp); else mcp23017StateB[ai] &= ~(1 << bp);
          }
        }
        break;
    }
  }

  for (int ai = 0; ai < 8; ai++) {
    uint8_t addr = 0x20 + ai;
    if (pcf8574Used[ai])  pcf8574Write(addr, pcf8574State[ai]);
    if (mcp23017Used[ai]) { mcp23017WriteA(addr, mcp23017StateA[ai]); mcp23017WriteB(addr, mcp23017StateB[ai]); }
  }
}

// ============================================================
//  PERSISTENT STORAGE
// ============================================================
const char* RELAYS_FILE = "/relays.json";
const char* CONFIG_FILE = "/config.json";

bool loadRelays() {
  File f = LittleFS.open(RELAYS_FILE, "r");
  if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();
  numRelays = 0;
  for (JsonObject obj : doc.as<JsonArray>()) {
    if (numRelays >= MAX_RELAYS) break;
    int i = numRelays++;
    strlcpy(relayDefs[i].name, obj["name"] | "Relay", sizeof(relayDefs[i].name));
    relayDefs[i].pin       = obj["pin"]       | 0;
    relayDefs[i].activeLow = obj["activeLow"] | true;
    relayDefs[i].addr      = obj["addr"]      | 0x20;
    const char* t = obj["type"] | "gpio";
    relayDefs[i].expType =
      (strcmp(t,"pcf8574")==0)  ? EXP_PCF8574  :
      (strcmp(t,"mcp23017")==0) ? EXP_MCP23017 : EXP_GPIO;
    JsonObject s = obj["schedule"];
    relayRt[i].schedule.enabled = s["enabled"] | false;
    relayRt[i].schedule.days    = s["days"]    | 0x7F;
    String on  = s["on"]  | String("00:00");
    String off = s["off"] | String("00:00");
    relayRt[i].schedule.onHour  = on.substring(0,2).toInt();
    relayRt[i].schedule.onMin   = on.substring(3,5).toInt();
    relayRt[i].schedule.offHour = off.substring(0,2).toInt();
    relayRt[i].schedule.offMin  = off.substring(3,5).toInt();
    relayRt[i].state    = false;
    relayRt[i].timerEnd = 0;
  }
  return true;
}

bool saveRelays() {
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject obj = arr.add<JsonObject>();
    obj["name"] = relayDefs[i].name; obj["pin"] = relayDefs[i].pin; obj["activeLow"] = relayDefs[i].activeLow;
    if (relayDefs[i].expType != EXP_GPIO) obj["addr"] = relayDefs[i].addr;
    switch (relayDefs[i].expType) {
      case EXP_PCF8574:  obj["type"] = "pcf8574";  break;
      case EXP_MCP23017: obj["type"] = "mcp23017"; break;
      default:           obj["type"] = "gpio";     break;
    }
    JsonObject s = obj["schedule"].to<JsonObject>();
    s["enabled"] = relayRt[i].schedule.enabled; s["days"] = relayRt[i].schedule.days;
    char buf[6];
    snprintf(buf,sizeof(buf),"%02d:%02d",relayRt[i].schedule.onHour, relayRt[i].schedule.onMin);   s["on"]  = buf;
    snprintf(buf,sizeof(buf),"%02d:%02d",relayRt[i].schedule.offHour,relayRt[i].schedule.offMin);  s["off"] = buf;
  }
  File f = LittleFS.open(RELAYS_FILE,"w"); if (!f) return false;
  serializeJson(doc,f); f.close(); return true;
}

void configDefaults() {
  strlcpy(cfg.wifi_ssid,"",sizeof(cfg.wifi_ssid)); strlcpy(cfg.wifi_pass,"",sizeof(cfg.wifi_pass));
  strlcpy(cfg.hostname,"relaycrtl",sizeof(cfg.hostname));
  cfg.mqtt_enabled=false; strlcpy(cfg.mqtt_broker,"",sizeof(cfg.mqtt_broker));
  cfg.mqtt_port=1883;
  strlcpy(cfg.mqtt_user,"",sizeof(cfg.mqtt_user)); strlcpy(cfg.mqtt_pass,"",sizeof(cfg.mqtt_pass));
  strlcpy(cfg.mqtt_prefix,"home/relay",sizeof(cfg.mqtt_prefix));
  strlcpy(cfg.mqtt_group_topic,"",sizeof(cfg.mqtt_group_topic));
  cfg.mqtt_state_interval=0; cfg.gmt_offset=0;
}

bool loadConfig() {
  File f = LittleFS.open(CONFIG_FILE,"r"); if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc,f)) { f.close(); return false; }
  f.close();
  strlcpy(cfg.wifi_ssid,       doc["wifi_ssid"]          |"",           sizeof(cfg.wifi_ssid));
  strlcpy(cfg.wifi_pass,       doc["wifi_pass"]          |"",           sizeof(cfg.wifi_pass));
  strlcpy(cfg.hostname,        doc["hostname"]           |"relaycrtl",  sizeof(cfg.hostname));
  cfg.mqtt_enabled       = doc["mqtt_enabled"]           |false;
  strlcpy(cfg.mqtt_broker,     doc["mqtt_broker"]        |"",           sizeof(cfg.mqtt_broker));
  cfg.mqtt_port          = doc["mqtt_port"]              |1883;
  strlcpy(cfg.mqtt_user,       doc["mqtt_user"]          |"",           sizeof(cfg.mqtt_user));
  strlcpy(cfg.mqtt_pass,       doc["mqtt_pass"]          |"",           sizeof(cfg.mqtt_pass));
  strlcpy(cfg.mqtt_prefix,     doc["mqtt_prefix"]        |"home/relay", sizeof(cfg.mqtt_prefix));
  strlcpy(cfg.mqtt_group_topic,doc["mqtt_group_topic"]   |"",           sizeof(cfg.mqtt_group_topic));
  cfg.mqtt_state_interval= doc["mqtt_state_interval"]    |0;
  cfg.gmt_offset         = doc["gmt_offset"]             |0;
  return true;
}

bool saveConfig() {
  JsonDocument doc;
  doc["wifi_ssid"]=cfg.wifi_ssid; doc["wifi_pass"]=cfg.wifi_pass; doc["hostname"]=cfg.hostname;
  doc["mqtt_enabled"]=cfg.mqtt_enabled; doc["mqtt_broker"]=cfg.mqtt_broker;
  doc["mqtt_port"]=cfg.mqtt_port; doc["mqtt_user"]=cfg.mqtt_user; doc["mqtt_pass"]=cfg.mqtt_pass;
  doc["mqtt_prefix"]=cfg.mqtt_prefix; doc["mqtt_group_topic"]=cfg.mqtt_group_topic;
  doc["mqtt_state_interval"]=cfg.mqtt_state_interval; doc["gmt_offset"]=cfg.gmt_offset;
  File f = LittleFS.open(CONFIG_FILE,"w"); if (!f) return false;
  serializeJson(doc,f); f.close(); return true;
}

// ============================================================
//  SENSOR STORAGE
// ============================================================
const char* SENSORS_FILE = "/sensors.json";

bool loadSensors() {
  File f = LittleFS.open(SENSORS_FILE, "r");
  if (!f) return false;
  JsonDocument doc;
  if (deserializeJson(doc, f)) { f.close(); return false; }
  f.close();
  numSensors = 0;
  for (JsonObject obj : doc.as<JsonArray>()) {
    if (numSensors >= MAX_SENSORS) break;
    int i = numSensors++;
    strlcpy(sensorDefs[i].name,    obj["name"]       | "Sensor", sizeof(sensorDefs[i].name));
    sensorDefs[i].pin          = obj["pin"]           | 0;
    sensorDefs[i].activeLow    = obj["activeLow"]     | true;
    sensorDefs[i].pullup       = obj["pullup"]        | true;
    sensorDefs[i].debounce_ms  = obj["debounce_ms"]   | 50;
    sensorDefs[i].trigger_relay= obj["trigger_relay"] | -1;
    sensorDefs[i].trigger_mode = (TriggerMode)(int)(obj["trigger_mode"] | 0);
    sensorRt[i] = { false, false, 0, 0 };
  }
  return true;
}

bool saveSensors() {
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < numSensors; i++) {
    JsonObject obj = arr.add<JsonObject>();
    obj["name"]          = sensorDefs[i].name;
    obj["pin"]           = sensorDefs[i].pin;
    obj["activeLow"]     = sensorDefs[i].activeLow;
    obj["pullup"]        = sensorDefs[i].pullup;
    obj["debounce_ms"]   = sensorDefs[i].debounce_ms;
    obj["trigger_relay"] = sensorDefs[i].trigger_relay;
    obj["trigger_mode"]  = (int)sensorDefs[i].trigger_mode;
  }
  File f = LittleFS.open(SENSORS_FILE, "w"); if (!f) return false;
  serializeJson(doc, f); f.close(); return true;
}

// ============================================================
//  NOTIFICATION SYSTEM
// ============================================================
void wsNotifyAll() {
  if (ws.count() == 0) return;
  if (ESP.getFreeHeap() < HEAP_MIN_BYTES) { Serial.println("[WS] Skipped — low heap"); return; }
  JsonDocument state; deserializeJson(state, buildWledState());
  JsonDocument info;  deserializeJson(info,  buildWledInfo());
  JsonDocument doc;
  doc["state"] = state;
  doc["info"]  = info;
  // Append sensor states so the UI stays in sync
  JsonArray sarr = doc["sensors"].to<JsonArray>();
  for (int i = 0; i < numSensors; i++) {
    JsonObject s = sarr.add<JsonObject>();
    sensorToJson(i, s);
  }
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

// Push a sensors-only update (cheaper than full state push)
void wsSensorNotify() {
  if (ws.count() == 0) return;
  if (ESP.getFreeHeap() < HEAP_MIN_BYTES) return;
  JsonDocument doc;
  JsonArray sarr = doc["sensors"].to<JsonArray>();
  for (int i = 0; i < numSensors; i++) {
    JsonObject s = sarr.add<JsonObject>();
    sensorToJson(i, s);
  }
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

void mqttPublishRelayState(int idx) {
  if (!cfg.mqtt_enabled || !mqtt.connected() || idx < 0 || idx >= numRelays) return;
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/relay/%d/v", cfg.mqtt_prefix, idx);
  mqtt.publish(topic, relayRt[idx].state ? "on" : "off", true);
}

void mqttPublishAll() { for (int i = 0; i < numRelays; i++) mqttPublishRelayState(i); }

void mqttPublishFullState() {
  if (!cfg.mqtt_enabled || !mqtt.connected()) return;
  if (ESP.getFreeHeap() < HEAP_MIN_BYTES) { Serial.println("[MQTT] Skipped — low heap"); return; }
  JsonDocument doc;
  bool anyOn = false;
  JsonArray arr = doc["relays"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject r = arr.add<JsonObject>();
    r["id"]=i; r["name"]=relayDefs[i].name; r["on"]=relayRt[i].state;
    long rem = relayRt[i].timerEnd > 0 ? (long)((relayRt[i].timerEnd-millis())/1000) : 0;
    r["timer"] = max(0L,rem);
    if (relayRt[i].state) anyOn = true;
  }
  doc["on"]=anyOn; doc["num"]=numRelays;
  doc["ip"]=WiFi.localIP().toString(); doc["hostname"]=cfg.hostname;
  serializeJson(doc, mqttBuf, sizeof(mqttBuf));  // static buffer, not stack
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/v", cfg.mqtt_prefix); mqtt.publish(topic, mqttBuf, true);
  snprintf(topic, sizeof(topic), "%s/g", cfg.mqtt_prefix); mqtt.publish(topic, anyOn?"255":"0", true);
  snprintf(topic, sizeof(topic), "%s/c", cfg.mqtt_prefix); mqtt.publish(topic, "#FFFFFF", true);
  lastStateMs = millis();
}

// Single flush point — called once per loop() tick
void flushNotifications() {
  if (wsPending)       { wsNotifyAll();      wsPending       = false; sensorWsPending = false; }
  else if (sensorWsPending) { wsSensorNotify(); sensorWsPending = false; }
  if (mqttPending)     { mqttPublishFullState(); mqttPending  = false; }
}

// ============================================================
//  SENSOR ENGINE
// ============================================================

void initSensorHardware() {
  for (int i = 0; i < numSensors; i++) {
    const SensorDef& d = sensorDefs[i];
    if (d.pin > 39) continue;
    pinMode(d.pin, d.pullup ? INPUT_PULLUP : INPUT);
    bool raw = digitalRead(d.pin) == HIGH;
    bool logical = d.activeLow ? !raw : raw;
    sensorRt[i].state       = logical;
    sensorRt[i].rawLast     = raw;
    sensorRt[i].debounceEnd = 0;
    sensorRt[i].lastChangeMs = 0;
    Serial.printf("[Sensor] #%d '%s' GPIO%d  initial=%s\n",
                  i, d.name, d.pin, logical ? "ACTIVE" : "idle");
  }
}

void mqttPublishSensorState(int idx) {
  if (!cfg.mqtt_enabled || !mqtt.connected() || idx < 0 || idx >= numSensors) return;
  char topic[80];
  snprintf(topic, sizeof(topic), "%s/sensor/%d/v", cfg.mqtt_prefix, idx);
  mqtt.publish(topic, sensorRt[idx].state ? "on" : "off", true);
}

// sensorToJson: populate a JsonObject with full sensor info
void sensorToJson(int idx, JsonObject obj) {
  const SensorDef& d    = sensorDefs[idx];
  const SensorRuntime& r = sensorRt[idx];
  obj["id"]            = idx;
  obj["name"]          = d.name;
  obj["pin"]           = d.pin;
  obj["activeLow"]     = d.activeLow;
  obj["pullup"]        = d.pullup;
  obj["debounce_ms"]   = d.debounce_ms;
  obj["trigger_relay"] = d.trigger_relay;
  obj["trigger_mode"]  = (int)d.trigger_mode;
  obj["state"]         = r.state;
  obj["last_change_ms"]= (r.lastChangeMs > 0) ? (long)(millis() - r.lastChangeMs) : -1L;
}

// tickSensors: call every loop().
// Reads all GPIO pins, applies debounce, fires automation on edge, marks WS/MQTT dirty.
void tickSensors() {
  unsigned long now = millis();
  for (int i = 0; i < numSensors; i++) {
    const SensorDef& d = sensorDefs[i];
    if (d.pin > 39) continue;

    bool rawNow = digitalRead(d.pin) == HIGH;

    // Debounce: if raw changed, reset debounce window
    if (rawNow != sensorRt[i].rawLast) {
      sensorRt[i].rawLast    = rawNow;
      sensorRt[i].debounceEnd = now + d.debounce_ms;
      continue; // don't commit yet
    }

    // Debounce window still open? wait.
    if (sensorRt[i].debounceEnd > 0 && now < sensorRt[i].debounceEnd) continue;

    // Debounce settled — compute logical state
    bool logical = d.activeLow ? !rawNow : rawNow;

    if (logical == sensorRt[i].state) {
      sensorRt[i].debounceEnd = 0; // already stable, clear flag
      continue;
    }

    // ── State changed ──────────────────────────────────────
    bool wasActive    = sensorRt[i].state;
    sensorRt[i].state         = logical;
    sensorRt[i].debounceEnd   = 0;
    sensorRt[i].lastChangeMs  = now;
    sensorWsPending  = true;

    Serial.printf("[Sensor] #%d '%s' → %s\n", i, d.name, logical ? "ACTIVE" : "idle");
    mqttPublishSensorState(i);

    // ── Automation ─────────────────────────────────────────
    int tr = d.trigger_relay;
    if (tr >= 0 && tr < numRelays) {
      switch (d.trigger_mode) {
        case TRIG_RELAY_ON:
          if (logical && !wasActive) setRelayState(tr, true);
          break;
        case TRIG_RELAY_OFF:
          if (logical && !wasActive) setRelayState(tr, false);
          break;
        case TRIG_RELAY_TOGGLE:
          if (logical && !wasActive) setRelayState(tr, !relayRt[tr].state);
          break;
        case TRIG_RELAY_MIRROR:
          setRelayState(tr, logical);
          break;
        default: break;
      }
    }
  }
}

bool addSensor(const char* name, uint8_t pin, bool activeLow,
               bool pullup, uint16_t debounce_ms,
               int8_t trigger_relay, TriggerMode trigger_mode) {
  if (numSensors >= MAX_SENSORS) return false;
  if (pin > 39) return false;
  int i = numSensors++;
  strlcpy(sensorDefs[i].name,  name, sizeof(sensorDefs[i].name));
  sensorDefs[i].pin           = pin;
  sensorDefs[i].activeLow     = activeLow;
  sensorDefs[i].pullup        = pullup;
  sensorDefs[i].debounce_ms   = debounce_ms;
  sensorDefs[i].trigger_relay = trigger_relay;
  sensorDefs[i].trigger_mode  = trigger_mode;
  // Init pin + runtime immediately
  pinMode(pin, pullup ? INPUT_PULLUP : INPUT);
  bool raw     = digitalRead(pin) == HIGH;
  bool logical = activeLow ? !raw : raw;
  sensorRt[i] = { logical, raw, 0, 0 };
  Serial.printf("[Sensor] Added #%d '%s' GPIO%d  state=%s\n",
                i, name, pin, logical ? "ACTIVE" : "idle");
  return true;
}

bool removeSensor(int idx) {
  if (idx < 0 || idx >= numSensors) return false;
  // Restore pin to input (no pullup) to reduce current draw
  if (sensorDefs[idx].pin <= 39)
    pinMode(sensorDefs[idx].pin, INPUT);
  // Shift arrays down
  for (int i = idx; i < numSensors - 1; i++) {
    sensorDefs[i] = sensorDefs[i + 1];
    sensorRt[i]   = sensorRt[i + 1];
  }
  numSensors--;
  return true;
}

// ============================================================
//  RELAY CONTROL
// ============================================================

// setRelayState: update runtime state + hardware + mark dirty.
// Never flushes — let the caller decide when to flush.
void setRelayState(int idx, bool on) {
  if (idx < 0 || idx >= numRelays) return;
  relayRt[idx].state    = on;
  relayRt[idx].timerEnd = 0;
  writeRelay(idx, on);
  wsPending   = true;
  mqttPending = true;
}

// setRelay: single relay change + immediate flush (HTTP/WS use)
void setRelay(int idx, bool on) {
  setRelayState(idx, on);
  flushNotifications();
}

void pulseRelay(int idx, uint32_t ms) {
  if (idx < 0 || idx >= numRelays) return;
  relayRt[idx].state    = true;
  relayRt[idx].timerEnd = millis() + ms;
  writeRelay(idx, true);
  wsPending = true; mqttPending = true;
  flushNotifications();
}

void timerRelay(int idx, uint32_t sec) { pulseRelay(idx, sec * 1000UL); }

// allOff: batch — sets all relays off, flushes once
void allOff() {
  pattern.active = false;
  for (int i = 0; i < numRelays; i++) {
    relayRt[i].state    = false;
    relayRt[i].timerEnd = 0;
    writeRelay(i, false);
  }
  wsPending = true; mqttPending = true;
  flushNotifications();
}

bool addRelay(const char* name, ExpanderType expType,
              uint8_t addr, uint8_t pin, bool activeLow) {
  if (numRelays >= MAX_RELAYS) return false;
  int i = numRelays; int ai = addr - 0x20; bool offLevel = activeLow;
  strlcpy(relayDefs[i].name, name, sizeof(relayDefs[i].name));
  relayDefs[i].expType=expType; relayDefs[i].addr=addr;
  relayDefs[i].pin=pin; relayDefs[i].activeLow=activeLow;
  relayRt[i] = {false, 0, {false,0,0,0,0,0x7F}};

  switch (expType) {
    case EXP_GPIO:
      if (pin < 40) { pinMode(pin, OUTPUT); digitalWrite(pin, offLevel ? HIGH : LOW); }
      break;
    case EXP_PCF8574:
      if (ai>=0&&ai<8) {
        if (!pcf8574Used[ai]) { pcf8574Used[ai]=true; pcf8574State[ai]=0xFF; pcf8574Write(addr, pcf8574State[ai]); }
        if (offLevel) pcf8574State[ai]|=(1<<pin); else pcf8574State[ai]&=~(1<<pin);
        pcf8574Write(addr, pcf8574State[ai]);
      }
      break;
    case EXP_MCP23017:
      if (ai>=0&&ai<8) {
        if (!mcp23017Used[ai]) { mcp23017Used[ai]=true; mcp23017StateA[ai]=0; mcp23017StateB[ai]=0; mcp23017Init(addr); }
        if (pin<8) {
          if (offLevel) mcp23017StateA[ai]|=(1<<pin); else mcp23017StateA[ai]&=~(1<<pin);
          mcp23017WriteA(addr, mcp23017StateA[ai]);
        } else {
          uint8_t bp=pin-8;
          if (offLevel) mcp23017StateB[ai]|=(1<<bp); else mcp23017StateB[ai]&=~(1<<bp);
          mcp23017WriteB(addr, mcp23017StateB[ai]);
        }
      }
      break;
  }
  numRelays++; return true;
}

bool removeRelay(int idx) {
  if (idx < 0 || idx >= numRelays) return false;
  writeRelay(idx, false);
  pattern.active = false;
  for (int i = idx; i < numRelays - 1; i++) {
    relayDefs[i] = relayDefs[i+1];
    relayRt[i]   = relayRt[i+1];
  }
  numRelays--;
  rebuildExpanderCaches(); // must rebuild after index shift
  return true;
}

// ============================================================
//  PATTERN ENGINE
// ============================================================
void startPattern(PatternStep* steps, int n, int repeat) {
  if (n == 0) return;
  pattern.active = false;
  // Reset all relays to off without notifying (pattern sets them next)
  for (int i = 0; i < numRelays; i++) {
    relayRt[i].state=false; relayRt[i].timerEnd=0; writeRelay(i,false);
  }
  memcpy(pattern.steps, steps, sizeof(PatternStep)*n);
  pattern.numSteps=n; pattern.currentStep=0;
  pattern.repeat=repeat; pattern.active=true;
  pattern.stepEnd = millis() + steps[0].durationMs;
  for (int i = 0; i < numRelays; i++) {
    bool on = (steps[0].mask>>i)&1;
    relayRt[i].state = on;
    writeRelay(i, on);
  }
  wsPending=true; mqttPending=true;
  // flushNotifications() called from loop()
}

void tickPattern() {
  if (!pattern.active || millis() < pattern.stepEnd) return;
  pattern.currentStep++;
  if (pattern.currentStep >= pattern.numSteps) {
    if (pattern.repeat == 0) { allOff(); pattern.active=false; return; }
    if (pattern.repeat  > 0) pattern.repeat--;
    pattern.currentStep = 0;
  }
  PatternStep& s = pattern.steps[pattern.currentStep];
  pattern.stepEnd = millis() + s.durationMs;
  for (int i = 0; i < numRelays; i++) {
    bool on = (s.mask>>i)&1;
    relayRt[i].state = on;
    writeRelay(i, on);
  }
  wsPending=true; mqttPending=true; // flushed in loop()
}

// ============================================================
//  SCHEDULE ENGINE
// ============================================================
void checkSchedules() {
  struct tm t; if (!getLocalTime(&t)) return;
  int key = t.tm_hour*60 + t.tm_min;
  if (key == lastCheckedMin) return;
  lastCheckedMin = key;
  uint8_t dayBit = 1 << t.tm_wday;
  for (int i = 0; i < numRelays; i++) {
    Schedule& s = relayRt[i].schedule;
    if (!s.enabled || !(s.days & dayBit)) continue;
    if (t.tm_hour==s.onHour  && t.tm_min==s.onMin)  setRelayState(i, true);
    if (t.tm_hour==s.offHour && t.tm_min==s.offMin) setRelayState(i, false);
  }
  // dirty flags flushed in loop()
}

// ============================================================
//  WLED JSON BUILDERS
// ============================================================
String buildWledState() {
  JsonDocument doc;
  bool anyOn = false;
  JsonArray segs = doc["seg"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject s = segs.add<JsonObject>();
    s["id"]=i; s["on"]=relayRt[i].state; s["bri"]=relayRt[i].state?255:0; s["n"]=relayDefs[i].name;
    long rem = relayRt[i].timerEnd>0 ? (long)((relayRt[i].timerEnd-millis())/1000) : 0;
    s["timer"]=max(0L,rem);
    if (relayRt[i].state) anyOn=true;
  }
  doc["on"]=anyOn; doc["bri"]=anyOn?255:0; doc["transition"]=0;
  doc["ps"]=-1; doc["pl"]=-1; doc["mainseg"]=0;
  String out; serializeJson(doc,out); return out;
}

String buildWledInfo() {
  JsonDocument doc;
  doc["ver"]="0.14.0-relay"; doc["vid"]=2403122; doc["name"]=cfg.hostname;
  doc["udpport"]=21324; doc["live"]=false; doc["fxcount"]=1; doc["palcount"]=1;
  doc["arch"]="esp32"; doc["brand"]="WLED-Relay"; doc["product"]="ESP32 Relay Controller";
  doc["mac"]=String((uint32_t)ESP.getEfuseMac(),HEX);
  doc["ip"]=WiFi.localIP().toString(); doc["freeheap"]=ESP.getFreeHeap(); doc["uptime"]=millis()/1000;
  JsonObject leds = doc["leds"].to<JsonObject>();
  leds["count"]=numRelays; leds["rgbw"]=false; leds["maxseg"]=MAX_RELAYS; leds["pwr"]=0; leds["maxpwr"]=0;
  String out; serializeJson(doc,out); return out;
}

// Build full WLED response in ONE document — no double-serialize/deserialize.
String buildWledFull() {
  if (ESP.getFreeHeap() < HEAP_MIN_BYTES) return buildWledState(); // graceful degradation

  JsonDocument doc;

  // state
  JsonObject state = doc["state"].to<JsonObject>();
  bool anyOn = false;
  JsonArray segs = state["seg"].to<JsonArray>();
  for (int i = 0; i < numRelays; i++) {
    JsonObject s = segs.add<JsonObject>();
    s["id"]=i; s["on"]=relayRt[i].state; s["bri"]=relayRt[i].state?255:0; s["n"]=relayDefs[i].name;
    long rem = relayRt[i].timerEnd>0 ? (long)((relayRt[i].timerEnd-millis())/1000) : 0;
    s["timer"]=max(0L,rem);
    if (relayRt[i].state) anyOn=true;
  }
  state["on"]=anyOn; state["bri"]=anyOn?255:0; state["transition"]=0;
  state["ps"]=-1; state["pl"]=-1; state["mainseg"]=0;

  // info
  JsonObject info = doc["info"].to<JsonObject>();
  info["ver"]="0.14.0-relay"; info["vid"]=2403122; info["name"]=cfg.hostname;
  info["udpport"]=21324; info["live"]=false; info["fxcount"]=1; info["palcount"]=1;
  info["arch"]="esp32"; info["brand"]="WLED-Relay"; info["product"]="ESP32 Relay Controller";
  info["mac"]=String((uint32_t)ESP.getEfuseMac(),HEX);
  info["ip"]=WiFi.localIP().toString(); info["freeheap"]=ESP.getFreeHeap(); info["uptime"]=millis()/1000;
  JsonObject leds = info["leds"].to<JsonObject>();
  leds["count"]=numRelays; leds["rgbw"]=false; leds["maxseg"]=MAX_RELAYS; leds["pwr"]=0; leds["maxpwr"]=0;

  doc["effects"].to<JsonArray>().add("Solid");
  doc["palettes"].to<JsonArray>().add("Default");

  String out; serializeJson(doc,out); return out;
}

String buildWledXml() {
  bool anyOn=false; for(int i=0;i<numRelays;i++) if(relayRt[i].state){anyOn=true;break;}
  String x="<vs><ac>"+String(anyOn?255:0)+"</ac><cl>FFFFFF</cl><cs>000000</cs>";
  x+="<ns>0</ns><nr>1</nr><nl>0</nl><nf>1</nf><nd>60</nd><nt>0</nt>";
  x+="<fx>0</fx><sx>127</sx><ix>127</ix><fp>0</fp><wv>-1</wv><ws>0</ws>";
  x+="<ps>-1</ps><pl>-1</pl><lm>0</lm>";
  for(int i=0;i<numRelays;i++) x+="<seg><id>"+String(i)+"</id><on>"+String(relayRt[i].state?1:0)+"</on><bri>"+String(relayRt[i].state?255:0)+"</bri><n>"+String(relayDefs[i].name)+"</n></seg>";
  x+="</vs>"; return x;
}

// ============================================================
//  RELAY JSON HELPER
// ============================================================
void relayToJson(int idx, JsonObject obj) {
  const RelayDef& d = relayDefs[idx]; const RelayRuntime& r = relayRt[idx];
  obj["id"]=idx; obj["name"]=d.name; obj["state"]=r.state;
  obj["pin"]=d.pin; obj["activeLow"]=d.activeLow;
  switch(d.expType) {
    case EXP_PCF8574:  obj["type"]="pcf8574";  obj["addr"]=d.addr; break;
    case EXP_MCP23017: obj["type"]="mcp23017"; obj["addr"]=d.addr; break;
    default:           obj["type"]="gpio"; break;
  }
  long rem = r.timerEnd>0?(long)((r.timerEnd-millis())/1000):0;
  obj["timer_remaining"]=max(0L,rem);
  JsonObject s = obj["schedule"].to<JsonObject>();
  s["enabled"]=r.schedule.enabled; s["days"]=r.schedule.days;
  char buf[6];
  snprintf(buf,sizeof(buf),"%02d:%02d",r.schedule.onHour, r.schedule.onMin);  s["on"] =buf;
  snprintf(buf,sizeof(buf),"%02d:%02d",r.schedule.offHour,r.schedule.offMin); s["off"]=buf;
}

// ============================================================
//  RELAY COMMAND PARSERS
// ============================================================
void applyRelayStr(int id, const char* raw) {
  if (id<0||id>=numRelays) return;
  String s=String(raw); s.trim(); s.toUpperCase();
  if (s=="ON"||s=="1"||s=="TRUE")  { setRelayState(id,true);  return; }
  if (s=="OFF"||s=="0"||s=="FALSE"){ setRelayState(id,false); return; }
  if (s=="T"||s=="TOGGLE")         { setRelayState(id,!relayRt[id].state); return; }
  if (s.startsWith("PULSE:")) { pulseRelay(id,s.substring(6).toInt()); return; }
  if (s.startsWith("TIMER:")) { timerRelay(id,s.substring(6).toInt()); return; }
}

void applyRelayJson(int id, JsonObject body) {
  if (id<0||id>=numRelays) return;
  if (!body["on"].isNull()) {
    JsonVariant v=body["on"];
    if (v.is<bool>())      { setRelayState(id,v.as<bool>()); return; }
    if (v.is<int>())       { setRelayState(id,v.as<int>()!=0); return; }
    String sv=v.as<String>(); sv.trim(); sv.toUpperCase();
    if (sv=="T"||sv=="TOGGLE") { setRelayState(id,!relayRt[id].state); return; }
    setRelayState(id, sv=="TRUE"||sv=="ON"||sv=="1"); return;
  }
  if (!body["pulse"].isNull()) { pulseRelay(id,body["pulse"].as<uint32_t>()); return; }
  if (!body["timer"].isNull()) { timerRelay(id,body["timer"].as<uint32_t>()); return; }
}

void handleApiJson(JsonDocument& doc) {
  JsonObject root = doc.as<JsonObject>();
  if (!root["pattern"].isNull()) {
    JsonVariant pv=root["pattern"];
    { String _pvs = pv.is<const char*>() ? String(pv.as<const char*>()) : String(); _pvs.toUpperCase();
    if ((pv.is<bool>()&&!pv.as<bool>())||(_pvs=="STOP"))
      { allOff(); return; }
    } // end _pvs scope
    if (pv.is<JsonObject>()) {
      JsonObject po=pv.as<JsonObject>(); JsonArray arr=po["steps"].as<JsonArray>();
      if (!arr.isNull()) {
        int n=min((int)arr.size(),MAX_PATTERN_STEPS); PatternStep steps[MAX_PATTERN_STEPS];
        for(int i=0;i<n;i++){steps[i].mask=arr[i]["mask"]|0;steps[i].durationMs=arr[i]["duration_ms"]|500;}
        startPattern(steps,n,po["repeat"]|-1);
      }
    }
    return;
  }
  if (!root["relays"].isNull()) {
    for (JsonObject item:root["relays"].as<JsonArray>()) { int id=item["id"]|-1; if(id>=0) applyRelayJson(id,item); }
    return;
  }
  if (!root["relay"].isNull()) { int id=root["relay"]|-1; if(id>=0) applyRelayJson(id,root); return; }
  if (!root["on"].isNull()) {
    JsonVariant v=root["on"]; bool st=false,tog=false;
    if (v.is<bool>()) st=v.as<bool>(); else if(v.is<int>()) st=v.as<int>()!=0;
    else { String sv=v.as<String>(); sv.toUpperCase(); tog=(sv=="T"||sv=="TOGGLE"); if(!tog) st=(sv=="TRUE"||sv=="ON"||sv=="1"); }
    for(int i=0;i<numRelays;i++) setRelayState(i,tog?!relayRt[i].state:st);
  }
}

void applyHttpApiStr(const char* qs) {
  String s=String(qs); int start=0;
  while(start<(int)s.length()) {
    int amp=s.indexOf('&',start); if(amp==-1) amp=s.length();
    String pair=s.substring(start,amp); int eq=pair.indexOf('=');
    String key=eq>=0?pair.substring(0,eq):pair; String val=eq>=0?pair.substring(eq+1):"";
    key.toUpperCase();
    if (key=="T"){int t=val.toInt();if(t==0)for(int i=0;i<numRelays;i++)setRelayState(i,false);else if(t==1)for(int i=0;i<numRelays;i++)setRelayState(i,true);else if(t==2)for(int i=0;i<numRelays;i++)setRelayState(i,!relayRt[i].state);}
    else if(key=="A"){bool on=val.toInt()>0;for(int i=0;i<numRelays;i++)setRelayState(i,on);}
    else if(key=="NL"){int nl=val.toInt();if(nl==0)for(int i=0;i<numRelays;i++)setRelayState(i,false);else for(int i=0;i<numRelays;i++)timerRelay(i,(uint32_t)nl*60);}
    else if(key=="FX"&&val.toInt()==0) pattern.active=false;
    start=amp+1;
  }
  if (s.indexOf("SS=")>=0&&s.indexOf("SV=")>=0) {
    int id=s.substring(s.indexOf("SS=")+3).toInt(); int sv=s.substring(s.indexOf("SV=")+3).toInt();
    if(id>=0&&id<numRelays) setRelayState(id,sv!=0);
  }
}

void applyWledState(JsonDocument& doc) {
  JsonObject root=doc.as<JsonObject>();
  if (!root["on"].isNull() && root["seg"].isNull()) {
    JsonVariant v=root["on"];
    if (v.is<bool>()){bool s=v.as<bool>();for(int i=0;i<numRelays;i++)setRelayState(i,s);}
    else if(v.is<int>()){bool s=v.as<int>()!=0;for(int i=0;i<numRelays;i++)setRelayState(i,s);}
    else{String sv=v.as<String>();sv.toUpperCase();
      if(sv=="T"||sv=="TOGGLE")for(int i=0;i<numRelays;i++)setRelayState(i,!relayRt[i].state);
      else{bool s=(sv=="TRUE"||sv=="ON"||sv=="1");for(int i=0;i<numRelays;i++)setRelayState(i,s);}
    }
  }
  if (!root["bri"].isNull() && root["seg"].isNull()) {
    int bri=root["bri"]|-1;
    if(bri==0)for(int i=0;i<numRelays;i++)setRelayState(i,false);
    else if(bri>0)for(int i=0;i<numRelays;i++)setRelayState(i,true);
  }
  if (!root["seg"].isNull()) {
    auto applySegObj=[](JsonObject seg){
      int id=seg["id"]|-1; if(id<0||id>=numRelays) return;
      if(!seg["on"].isNull()){
        JsonVariant v=seg["on"];
        if(v.is<bool>())setRelayState(id,v.as<bool>());
        else if(v.is<int>())setRelayState(id,v.as<int>()!=0);
        else{String s=v.as<String>();s.toUpperCase();
          if(s=="T"||s=="TOGGLE")setRelayState(id,!relayRt[id].state);
          else setRelayState(id,s=="TRUE"||s=="ON"||s=="1");}
      }
      if(!seg["bri"].isNull()){int b=seg["bri"]|-1;if(b==0)setRelayState(id,false);else if(b>0)setRelayState(id,true);}
      if(!seg["pulse"].isNull())pulseRelay(id,seg["pulse"].as<uint32_t>());
      if(!seg["timer"].isNull())timerRelay(id,seg["timer"].as<uint32_t>());
    };
    JsonVariant sv=root["seg"];
    if(sv.is<JsonArray>()) for(JsonObject seg:sv.as<JsonArray>()) applySegObj(seg);
    else if(sv.is<JsonObject>()) applySegObj(sv.as<JsonObject>());
  }
}

// ============================================================
//  WEBSOCKET
// ============================================================
void onWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type==WS_EVT_CONNECT) {
    Serial.printf("[WS] client #%u connected\n", client->id());
    client->text(buildWledFull());
  }
  else if (type==WS_EVT_DISCONNECT) {
    Serial.printf("[WS] client #%u disconnected\n", client->id());
  }
  else if (type==WS_EVT_DATA) {
    AwsFrameInfo* fi=(AwsFrameInfo*)arg;
    if (!fi->final||fi->index!=0||fi->len!=len||fi->opcode!=WS_TEXT) return;
    data[len]=0;
    JsonDocument doc;
    if (deserializeJson(doc,(char*)data)!=DeserializationError::Ok) return;
    JsonObject root=doc.as<JsonObject>();
    if (!root["v"].isNull()&&root["v"].as<bool>()) { client->text(buildWledFull()); return; }
    if (!root["lv"].isNull()) { client->text(buildWledState()); return; }
    applyWledState(doc);
    flushNotifications();
  }
}

// ============================================================
//  MQTT
// ============================================================
void mqttCallback(char* topic, byte* payload, unsigned int len) {
  if (len==0) return;
  payload[len]='\0';
  String t=String(topic), prefix=String(cfg.mqtt_prefix), grp=String(cfg.mqtt_group_topic);
  JsonDocument jdoc;
  bool isJson=(payload[0]=='{');
  if (isJson&&deserializeJson(jdoc,(char*)payload)!=DeserializationError::Ok) isJson=false;

  auto handleForPrefix=[&](const String& pfx)->bool{
    if (t==pfx) {
      if (isJson) { handleApiJson(jdoc); }
      else {
        String s=String((char*)payload); s.trim();
        bool isNum=true; for(unsigned i=0;i<s.length();i++) if(!isDigit(s[i])){isNum=false;break;}
        if(isNum){bool on=s.toInt()>0;for(int i=0;i<numRelays;i++)setRelayState(i,on);}
        else for(int i=0;i<numRelays;i++) applyRelayStr(i,s.c_str());
      }
      wsPending=true; mqttPending=true; return true;
    }
    if (t==pfx+"/api") {
      if(isJson){if(!jdoc["on"].isNull()||!jdoc["seg"].isNull()||!jdoc["bri"].isNull())applyWledState(jdoc);else handleApiJson(jdoc);}
      else{String s=String((char*)payload);s.trim();if(s.indexOf('=')>=0)applyHttpApiStr(s.c_str());else for(int i=0;i<numRelays;i++)applyRelayStr(i,s.c_str());}
      wsPending=true; mqttPending=true; return true;
    }
    if (t==pfx+"/col") return true;
    {
      String relBase=pfx+"/relay/";
      if (t.startsWith(relBase)) {
        String rest=t.substring(relBase.length()); bool isApiSfx=rest.endsWith("/api");
        if(isApiSfx) rest=rest.substring(0,rest.length()-4);
        int id=rest.toInt();
        if(id>=0&&id<numRelays){
          if(isJson) applyRelayJson(id,jdoc.as<JsonObject>());
          else       applyRelayStr(id,(char*)payload);
          wsPending=true; mqttPending=true;
        }
        return true;
      }
    }
    if (t==pfx+"/ping") { mqttPublishFullState(); mqttPublishAll(); return true; }
    if (t==pfx+"/presence") {
      String val=String((char*)payload); val.trim();
      if(val=="online"){externalPresent=true;externalSeenMs=millis();mqttPublishFullState();mqttPublishAll();}
      else externalPresent=false;
      return true;
    }
    return false;
  };

  if (handleForPrefix(prefix)) { flushNotifications(); return; }
  if (grp.length()>0&&handleForPrefix(grp)) { flushNotifications(); return; }
}

void mqttConnect() {
  if (!cfg.mqtt_enabled||strlen(cfg.mqtt_broker)==0||WiFi.status()!=WL_CONNECTED) return;
  char clientId[32]; snprintf(clientId,sizeof(clientId),"relay-%06X",(uint32_t)ESP.getEfuseMac());
  char lwtTopic[80]; snprintf(lwtTopic,sizeof(lwtTopic),"%s/status",cfg.mqtt_prefix);
  mqtt.setServer(cfg.mqtt_broker,cfg.mqtt_port); mqtt.setCallback(mqttCallback); mqtt.setKeepAlive(60);
  bool ok=(strlen(cfg.mqtt_user)>0)
    ? mqtt.connect(clientId,cfg.mqtt_user,cfg.mqtt_pass,lwtTopic,1,true,"offline")
    : mqtt.connect(clientId,nullptr,nullptr,lwtTopic,1,true,"offline");
  if (!ok) { Serial.printf("[MQTT] Failed rc=%d\n",mqtt.state()); return; }
  Serial.println("[MQTT] Connected");
  mqtt.publish(lwtTopic,"online",true);
  char sub[80];
  snprintf(sub,sizeof(sub),"%s",             cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/api",         cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/col",         cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/relay/+",     cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/relay/+/api", cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/ping",        cfg.mqtt_prefix); mqtt.subscribe(sub);
  snprintf(sub,sizeof(sub),"%s/presence",    cfg.mqtt_prefix); mqtt.subscribe(sub);
  if (strlen(cfg.mqtt_group_topic)>0) {
    mqtt.subscribe(cfg.mqtt_group_topic);
    snprintf(sub,sizeof(sub),"%s/api",cfg.mqtt_group_topic); mqtt.subscribe(sub);
    snprintf(sub,sizeof(sub),"%s/col",cfg.mqtt_group_topic); mqtt.subscribe(sub);
  }
  mqttPublishFullState(); mqttPublishAll();
  // Publish initial sensor states
  for (int i = 0; i < numSensors; i++) mqttPublishSensorState(i);
}

// ============================================================
//  HTTP API
// ============================================================
void setupAPI() {

  server.on("/api/relays",HTTP_GET,[](AsyncWebServerRequest* req){
    JsonDocument doc; JsonArray arr=doc.to<JsonArray>();
    for(int i=0;i<numRelays;i++){JsonObject o=arr.add<JsonObject>();relayToJson(i,o);}
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  server.on("/api/relay",HTTP_GET,[](AsyncWebServerRequest* req){
    if(!req->hasParam("id")){req->send(400,"application/json","{\"error\":\"missing id\"}");return;}
    int id=req->getParam("id")->value().toInt();
    if(id<0||id>=numRelays){req->send(404,"application/json","{\"error\":\"invalid id\"}");return;}
    JsonDocument doc; JsonObject o=doc.to<JsonObject>(); relayToJson(id,o);
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  auto* relayPost=new AsyncCallbackJsonWebHandler("/api/relay",[](AsyncWebServerRequest* req,JsonVariant& json){
    if(!req->hasParam("id")){req->send(400,"application/json","{\"error\":\"missing id\"}");return;}
    int id=req->getParam("id")->value().toInt();
    if(id<0||id>=numRelays){req->send(404,"application/json","{\"error\":\"invalid id\"}");return;}
    JsonObject body=json.as<JsonObject>(); bool needSave=false;
    if(!body["name"].isNull()){strlcpy(relayDefs[id].name,body["name"].as<const char*>(),sizeof(relayDefs[id].name));needSave=true;}
    if(!body["state"].isNull())setRelay(id,body["state"].as<bool>());
    if(!body["pulse"].isNull())pulseRelay(id,body["pulse"].as<uint32_t>());
    if(!body["timer"].isNull())timerRelay(id,body["timer"].as<uint32_t>());
    if(!body["schedule"].isNull()){
      JsonObject s=body["schedule"];
      relayRt[id].schedule.enabled=s["enabled"]|false; relayRt[id].schedule.days=s["days"]|0x7F;
      String on=s["on"]|String("00:00"); String off=s["off"]|String("00:00");
      relayRt[id].schedule.onHour=on.substring(0,2).toInt();relayRt[id].schedule.onMin=on.substring(3,5).toInt();
      relayRt[id].schedule.offHour=off.substring(0,2).toInt();relayRt[id].schedule.offMin=off.substring(3,5).toInt();
      needSave=true;
    }
    if(needSave) saveRelays();
    JsonDocument doc; JsonObject o=doc.to<JsonObject>(); relayToJson(id,o);
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });
  server.addHandler(relayPost);

  auto* addPost=new AsyncCallbackJsonWebHandler("/api/relays/add",[](AsyncWebServerRequest* req,JsonVariant& json){
    JsonObject body=json.as<JsonObject>();
    const char* name=body["name"]|"Relay"; const char* tStr=body["type"]|"gpio";
    uint8_t pin=body["pin"]|0; uint8_t addr=body["addr"]|0x20; bool actLow=body["activeLow"]|true;
    ExpanderType exp=(strcmp(tStr,"pcf8574")==0)?EXP_PCF8574:(strcmp(tStr,"mcp23017")==0)?EXP_MCP23017:EXP_GPIO;
    if(numRelays>=MAX_RELAYS){req->send(507,"application/json","{\"error\":\"max relays\"}");return;}
    if(exp==EXP_PCF8574&&pin>7){req->send(400,"application/json","{\"error\":\"PCF8574 pin 0-7\"}");return;}
    if(exp==EXP_MCP23017&&pin>15){req->send(400,"application/json","{\"error\":\"MCP23017 pin 0-15\"}");return;}
    if(exp!=EXP_GPIO&&(addr<0x20||addr>0x27)){req->send(400,"application/json","{\"error\":\"addr 0x20-0x27\"}");return;}
    addRelay(name,exp,addr,pin,actLow); saveRelays();
    JsonDocument doc; JsonObject o=doc.to<JsonObject>(); relayToJson(numRelays-1,o);
    String out; serializeJson(doc,out); req->send(201,"application/json",out);
  });
  server.addHandler(addPost);

  server.on("/api/relay/remove",HTTP_POST,[](AsyncWebServerRequest* req){
    if(!req->hasParam("id")){req->send(400,"application/json","{\"error\":\"missing id\"}");return;}
    int id=req->getParam("id")->value().toInt();
    if(!removeRelay(id)){req->send(404,"application/json","{\"error\":\"invalid id\"}");return;}
    saveRelays(); wsPending=true; mqttPending=true;
    req->send(200,"application/json","{\"ok\":true}");
  });

  server.on("/api/alloff",HTTP_POST,[](AsyncWebServerRequest* req){
    allOff(); req->send(200,"application/json","{\"ok\":true}");
  });

  auto* patPost=new AsyncCallbackJsonWebHandler("/api/pattern",[](AsyncWebServerRequest* req,JsonVariant& json){
    JsonObject body=json.as<JsonObject>(); JsonArray arr=body["steps"].as<JsonArray>();
    if(arr.isNull()||arr.size()==0){req->send(400,"application/json","{\"error\":\"steps required\"}");return;}
    int n=min((int)arr.size(),MAX_PATTERN_STEPS); PatternStep steps[MAX_PATTERN_STEPS];
    for(int i=0;i<n;i++){steps[i].mask=arr[i]["mask"]|0;steps[i].durationMs=arr[i]["duration_ms"]|500;}
    startPattern(steps,n,body["repeat"]|-1);
    req->send(200,"application/json","{\"ok\":true}");
  });
  server.addHandler(patPost);

  server.on("/api/pattern/stop",HTTP_POST,[](AsyncWebServerRequest* req){
    allOff(); req->send(200,"application/json","{\"ok\":true}");
  });

  // I2C scan — feeds watchdog between addresses (~200ms total)
  server.on("/api/i2c/scan",HTTP_GET,[](AsyncWebServerRequest* req){
    JsonDocument doc; JsonArray devices=doc["devices"].to<JsonArray>();
    for(uint8_t addr=0x08;addr<=0x77;addr++){
      Wire.beginTransmission(addr);
      if(Wire.endTransmission()==0){
        JsonObject d=devices.add<JsonObject>(); d["addr"]=addr;
        char hex[7]; snprintf(hex,sizeof(hex),"0x%02X",addr); d["hex"]=hex;
        d["guess"]=(addr>=0x20&&addr<=0x27)?"PCF8574 or MCP23017":"unknown";
      }
      esp_task_wdt_reset(); yield();
    }
    doc["count"]=devices.size();
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  server.on("/api/status",HTTP_GET,[](AsyncWebServerRequest* req){
    JsonDocument doc;
    doc["uptime_s"]=millis()/1000; doc["free_heap"]=ESP.getFreeHeap();
    doc["wifi_rssi"]=WiFi.RSSI(); doc["ip"]=WiFi.localIP().toString();
    doc["mdns_url"]=String("http://")+cfg.hostname+".local";
    doc["num_relays"]=numRelays; doc["num_sensors"]=numSensors; doc["pattern_active"]=pattern.active;
    doc["mqtt_connected"]=mqtt.connected(); doc["external_present"]=externalPresent;
    struct tm t; char buf[20];
    if(getLocalTime(&t)){strftime(buf,sizeof(buf),"%H:%M:%S",&t);doc["time"]=buf;}else doc["time"]="NTP sync...";
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  server.on("/api/config",HTTP_GET,[](AsyncWebServerRequest* req){
    JsonDocument doc;
    doc["wifi_ssid"]=cfg.wifi_ssid; doc["wifi_pass"]=strlen(cfg.wifi_pass)>0?"••••••••":"";
    doc["hostname"]=cfg.hostname; doc["mqtt_enabled"]=cfg.mqtt_enabled;
    doc["mqtt_broker"]=cfg.mqtt_broker; doc["mqtt_port"]=cfg.mqtt_port;
    doc["mqtt_user"]=cfg.mqtt_user; doc["mqtt_pass"]=strlen(cfg.mqtt_pass)>0?"••••••••":"";
    doc["mqtt_prefix"]=cfg.mqtt_prefix; doc["mqtt_group_topic"]=cfg.mqtt_group_topic;
    doc["mqtt_state_interval"]=cfg.mqtt_state_interval; doc["gmt_offset"]=cfg.gmt_offset;
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  auto* cfgPost=new AsyncCallbackJsonWebHandler("/api/config",[](AsyncWebServerRequest* req,JsonVariant& json){
    JsonObject b=json.as<JsonObject>();
    if(!b["wifi_ssid"].isNull()) strlcpy(cfg.wifi_ssid,b["wifi_ssid"]|"",sizeof(cfg.wifi_ssid));
    if(!b["wifi_pass"].isNull()){const char* p=b["wifi_pass"]|"";if(strcmp(p,"••••••••")!=0)strlcpy(cfg.wifi_pass,p,sizeof(cfg.wifi_pass));}
    if(!b["hostname"].isNull())  strlcpy(cfg.hostname,b["hostname"]|"relaycrtl",sizeof(cfg.hostname));
    cfg.mqtt_enabled=b["mqtt_enabled"]|false;
    if(!b["mqtt_broker"].isNull())       strlcpy(cfg.mqtt_broker,b["mqtt_broker"]|"",sizeof(cfg.mqtt_broker));
    if(!b["mqtt_port"].isNull())         cfg.mqtt_port=b["mqtt_port"]|1883;
    if(!b["mqtt_user"].isNull())         strlcpy(cfg.mqtt_user,b["mqtt_user"]|"",sizeof(cfg.mqtt_user));
    if(!b["mqtt_pass"].isNull()){const char* p=b["mqtt_pass"]|"";if(strcmp(p,"••••••••")!=0)strlcpy(cfg.mqtt_pass,p,sizeof(cfg.mqtt_pass));}
    if(!b["mqtt_prefix"].isNull())       strlcpy(cfg.mqtt_prefix,b["mqtt_prefix"]|"home/relay",sizeof(cfg.mqtt_prefix));
    if(!b["mqtt_group_topic"].isNull())  strlcpy(cfg.mqtt_group_topic,b["mqtt_group_topic"]|"",sizeof(cfg.mqtt_group_topic));
    if(!b["mqtt_state_interval"].isNull()) cfg.mqtt_state_interval=b["mqtt_state_interval"]|0;
    if(!b["gmt_offset"].isNull())        cfg.gmt_offset=b["gmt_offset"]|0;
    if(saveConfig()){req->send(200,"application/json","{\"ok\":true,\"reboot\":true}");delay(500);ESP.restart();}
    else req->send(500,"application/json","{\"error\":\"save failed\"}");
  });
  server.addHandler(cfgPost);

  // WLED HTTP API  GET|POST /win
  auto handleWin=[](AsyncWebServerRequest* req){
    if(req->hasParam("T")){int t=req->getParam("T")->value().toInt();if(t==0)for(int i=0;i<numRelays;i++)setRelayState(i,false);else if(t==1)for(int i=0;i<numRelays;i++)setRelayState(i,true);else if(t==2)for(int i=0;i<numRelays;i++)setRelayState(i,!relayRt[i].state);}
    if(req->hasParam("A")){bool on=req->getParam("A")->value().toInt()>0;for(int i=0;i<numRelays;i++)setRelayState(i,on);}
    if(req->hasParam("SS")&&req->hasParam("SV")){int id=req->getParam("SS")->value().toInt();int sv=req->getParam("SV")->value().toInt();if(id>=0&&id<numRelays)setRelayState(id,sv!=0);}
    if(req->hasParam("SM")){int id=req->getParam("SM")->value().toInt();for(int i=0;i<numRelays;i++)setRelayState(i,i==id);}
    if(req->hasParam("NL")){int nl=req->getParam("NL")->value().toInt();if(nl==0)for(int i=0;i<numRelays;i++)setRelayState(i,false);else for(int i=0;i<numRelays;i++)timerRelay(i,(uint32_t)nl*60);}
    if(req->hasParam("SB")){int sb=req->getParam("SB")->value().toInt();if(req->hasParam("SS")){int id=req->getParam("SS")->value().toInt();if(id>=0&&id<numRelays)setRelayState(id,sb>0);}else for(int i=0;i<numRelays;i++)setRelayState(i,sb>0);}
    if(req->hasParam("FX")&&req->getParam("FX")->value().toInt()==0) pattern.active=false;
    if(req->hasParam("RB")){flushNotifications();req->send(200,"text/xml",buildWledXml());delay(200);ESP.restart();return;}
    if(req->hasParam("R")&&req->getParam("R")->value()=="1"){flushNotifications();req->send(200,"text/xml",buildWledXml());delay(200);ESP.restart();return;}
    flushNotifications();
    req->send(200,"text/xml",buildWledXml());
  };
  server.on("/win",HTTP_GET, handleWin);
  server.on("/win",HTTP_POST,handleWin);

  // WLED JSON API
  server.on("/json",       HTTP_GET,[](AsyncWebServerRequest* req){req->send(200,"application/json",buildWledFull());});
  server.on("/json/state", HTTP_GET,[](AsyncWebServerRequest* req){req->send(200,"application/json",buildWledState());});
  server.on("/json/info",  HTTP_GET,[](AsyncWebServerRequest* req){req->send(200,"application/json",buildWledInfo());});
  server.on("/json/eff",   HTTP_GET,[](AsyncWebServerRequest* req){req->send(200,"application/json","[\"Solid\"]");});
  server.on("/json/pal",   HTTP_GET,[](AsyncWebServerRequest* req){req->send(200,"application/json","[\"Default\"]");});
  server.on("/json/si",    HTTP_GET,[](AsyncWebServerRequest* req){
    JsonDocument state; deserializeJson(state,buildWledState());
    JsonDocument info;  deserializeJson(info, buildWledInfo());
    JsonDocument doc; doc["state"]=state; doc["info"]=info;
    String out; serializeJson(doc,out); req->send(200,"application/json",out);
  });

  auto* jsonStatePost=new AsyncCallbackJsonWebHandler("/json/state",[](AsyncWebServerRequest* req,JsonVariant& json){
    JsonDocument doc; doc.set(json); bool retFull=doc["v"]|false;
    applyWledState(doc); flushNotifications();
    req->send(200,"application/json",retFull?buildWledFull():buildWledState());
  });
  server.addHandler(jsonStatePost);

  auto* jsonPost=new AsyncCallbackJsonWebHandler("/json",[](AsyncWebServerRequest* req,JsonVariant& json){
    JsonDocument doc; doc.set(json);
    if(!doc["state"].isNull()){JsonDocument sub;sub.set(doc["state"]);applyWledState(sub);}else applyWledState(doc);
    flushNotifications(); req->send(200,"application/json",buildWledFull());
  });
  server.addHandler(jsonPost);

  // ── Sensor API ─────────────────────────────────────────────

  server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest* req){
    JsonDocument doc; JsonArray arr = doc.to<JsonArray>();
    for (int i = 0; i < numSensors; i++) { JsonObject o = arr.add<JsonObject>(); sensorToJson(i, o); }
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  server.on("/api/sensor", HTTP_GET, [](AsyncWebServerRequest* req){
    if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
    int id = req->getParam("id")->value().toInt();
    if (id < 0 || id >= numSensors) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
    JsonDocument doc; JsonObject o = doc.to<JsonObject>(); sensorToJson(id, o);
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  auto* sensorPatch = new AsyncCallbackJsonWebHandler("/api/sensor", [](AsyncWebServerRequest* req, JsonVariant& json){
    if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
    int id = req->getParam("id")->value().toInt();
    if (id < 0 || id >= numSensors) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
    JsonObject body = json.as<JsonObject>(); bool needSave = false;
    if (!body["name"].isNull())         { strlcpy(sensorDefs[id].name, body["name"].as<const char*>(), sizeof(sensorDefs[id].name)); needSave = true; }
    if (!body["debounce_ms"].isNull())  { sensorDefs[id].debounce_ms  = body["debounce_ms"].as<uint16_t>(); needSave = true; }
    if (!body["trigger_relay"].isNull()){ sensorDefs[id].trigger_relay= body["trigger_relay"].as<int8_t>(); needSave = true; }
    if (!body["trigger_mode"].isNull()) { sensorDefs[id].trigger_mode = (TriggerMode)body["trigger_mode"].as<int>(); needSave = true; }
    if (needSave) saveSensors();
    JsonDocument doc; JsonObject o = doc.to<JsonObject>(); sensorToJson(id, o);
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });
  server.addHandler(sensorPatch);

  auto* sensorAdd = new AsyncCallbackJsonWebHandler("/api/sensors/add", [](AsyncWebServerRequest* req, JsonVariant& json){
    JsonObject body = json.as<JsonObject>();
    const char* name   = body["name"]          | "Sensor";
    uint8_t  pin       = body["pin"]            | 0;
    bool     activeLow = body["activeLow"]      | true;
    bool     pullup    = body["pullup"]         | true;
    uint16_t deb       = body["debounce_ms"]    | 50;
    int8_t   trel      = body["trigger_relay"]  | (int8_t)-1;
    TriggerMode tmode  = (TriggerMode)(int)(body["trigger_mode"] | 0);
    if (numSensors >= MAX_SENSORS) { req->send(507, "application/json", "{\"error\":\"max sensors\"}"); return; }
    if (pin > 39)                  { req->send(400, "application/json", "{\"error\":\"pin must be 0-39\"}"); return; }
    addSensor(name, pin, activeLow, pullup, deb, trel, tmode);
    saveSensors();
    JsonDocument doc; JsonObject o = doc.to<JsonObject>(); sensorToJson(numSensors - 1, o);
    String out; serializeJson(doc, out); req->send(201, "application/json", out);
  });
  server.addHandler(sensorAdd);

  server.on("/api/sensor/remove", HTTP_POST, [](AsyncWebServerRequest* req){
    if (!req->hasParam("id")) { req->send(400, "application/json", "{\"error\":\"missing id\"}"); return; }
    int id = req->getParam("id")->value().toInt();
    if (!removeSensor(id)) { req->send(404, "application/json", "{\"error\":\"invalid id\"}"); return; }
    saveSensors();
    sensorWsPending = true;
    req->send(200, "application/json", "{\"ok\":true}");
  });

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.serveStatic("/",LittleFS,"/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest* req){req->send(404,"text/plain","Not found");});
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32 Relay Controller ===");
  Serial.printf("[Heap] Free at boot: %u bytes\n", ESP.getFreeHeap());

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.printf("[I2C] SDA=%d SCL=%d\n", I2C_SDA, I2C_SCL);

  if (!LittleFS.begin(true)) Serial.println("[WARN] LittleFS failed");
  else                       Serial.println("[OK]  LittleFS mounted");

  configDefaults();
  if (loadConfig()) Serial.println("[OK]  config.json loaded");

  numRelays = 0;
  if (loadRelays()) Serial.printf("[OK]  relays.json loaded (%d relays)\n", numRelays);
  else              Serial.println("[INFO] No relays.json — add via web UI or configure.py");

  initRelayHardware();
  pattern.active = false;

  numSensors = 0;
  if (loadSensors()) Serial.printf("[OK]  sensors.json loaded (%d sensors)\n", numSensors);
  else               Serial.println("[INFO] No sensors.json — add via web UI");
  initSensorHardware();

  // WiFi
  WiFi.mode(WIFI_STA);
  if (strlen(cfg.wifi_ssid) > 0) {
    WiFi.begin(cfg.wifi_ssid, cfg.wifi_pass);
    Serial.printf("[WiFi] Connecting to '%s'", cfg.wifi_ssid);
    for (int i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) {
      delay(500); Serial.print("."); esp_task_wdt_reset();
    }
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] http://%s  |  http://%s.local\n",
      WiFi.localIP().toString().c_str(), cfg.hostname);
  } else {
    WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("\n[WiFi] AP mode → '%s'  http://192.168.4.1\n", AP_SSID);
  }

  if (MDNS.begin(cfg.hostname)) {
    MDNS.addService("http","tcp",80);
    Serial.printf("[mDNS] http://%s.local\n", cfg.hostname);
  }

  configTime(cfg.gmt_offset, 0, "pool.ntp.org", "time.nist.gov");

  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart(  []()                   { Serial.println("[OTA] Start"); });
  ArduinoOTA.onEnd(    []()                   { Serial.println("[OTA] Done"); });
  ArduinoOTA.onProgress([](unsigned int d, unsigned int t) { Serial.printf("[OTA] %u%%\r", d*100/t); });
  ArduinoOTA.onError(  [](ota_error_t e)      { Serial.printf("[OTA] Error[%u]\n", e); });
  ArduinoOTA.begin();
  Serial.println("[OK]  OTA ready");

  if (cfg.mqtt_enabled) mqttConnect();

  setupAPI();
  server.begin();
  Serial.printf("[OK]  HTTP server started — heap: %u bytes free\n", ESP.getFreeHeap());
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  ArduinoOTA.handle();
  ws.cleanupClients();

  unsigned long now = millis();

  // Timer / pulse expiry — collect all, notify once
  bool timerFired = false;
  for (int i = 0; i < numRelays; i++) {
    if (relayRt[i].timerEnd > 0 && now >= relayRt[i].timerEnd) {
      relayRt[i].state    = false;
      relayRt[i].timerEnd = 0;
      writeRelay(i, false);
      timerFired  = true;
      wsPending   = true;
      mqttPending = true;
    }
  }
  if (timerFired) {
    // Publish per-relay retained state for each expired timer
    for (int i = 0; i < numRelays; i++)
      if (!relayRt[i].state) mqttPublishRelayState(i);
  }

  tickPattern();   // marks dirty if step changed; flush happens below
  tickSensors();   // debounce + edge detection + automation; flush happens below

  if (now - lastScheduleMs >= 1000) {
    lastScheduleMs = now;
    checkSchedules(); // marks dirty if any relay triggered
  }

  flushNotifications(); // single WS + MQTT send per loop tick

  if (cfg.mqtt_enabled) {
    if (mqtt.connected()) {
      mqtt.loop();
      uint16_t iv = cfg.mqtt_state_interval;
      if (iv > 0 && externalPresent && (now - lastStateMs >= (unsigned long)iv * 1000UL))
        mqttPublishFullState();
      if (externalPresent && iv > 0 && (now - externalSeenMs > (unsigned long)iv * 3000UL)) {
        externalPresent = false;
        Serial.println("[MQTT] External presence timed out");
      }
    }
    else if (now - lastMqttRetryMs >= 30000) {
      lastMqttRetryMs = now;
      mqttConnect();
    }
  }
}
