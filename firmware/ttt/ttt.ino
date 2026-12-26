// Tic-tac-toe robot firmware - ESP32-S3-DevKitC-1 (FQBN esp32:esp32:esp32s3), docs/firmware-spec.md.
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// This file only maps pins, ADC, LEDC, the keypad scan, Wi-Fi, the web server and NVS. Every decision is made in
// ttt_logic.h (host-tested). Core 1 (loop): 5 ms control step + UART console. Core 0 (web task): access point + page.
#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_random.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "pins.h"
#include "ttt_logic.h"
#include "web_page.h"

static ttt::Robot robot;
static SemaphoreHandle_t robotLock;
static Preferences prefs;
static WebServer server(80);
static volatile bool apRestart = true;
static uint32_t nextUs;
static uint8_t rgbPinNow = 0;
static uint8_t lastRgb[3] = {1, 1, 1};

static const char* NVS_NS = "ttt";

// LEDC servo outputs for the host-tested ServoDriver / safeBoot (spec 4).
struct Hal {
  bool att[3] = {false, false, false};
  bool attached(int j) const { return att[j]; }
  void pinLow(int j) { pinMode(SERVO_PINS[j], OUTPUT); digitalWrite(SERVO_PINS[j], LOW); }
  void attach(int j) { att[j] = ledcAttach(SERVO_PINS[j], PWM_HZ, PWM_BITS); }
  void write(int j, uint32_t duty) { if (att[j]) ledcWrite(SERVO_PINS[j], duty); }
};
static Hal hal;
static ttt::ServoDriver<Hal> servos;

// One scan of the 3 x 4 keypad: drive one row LOW (the others high-impedance), read the three columns (pull-ups).
static uint16_t scanKeys() {
  uint16_t m = 0;
  for (int r = 0; r < 4; r++) {
    pinMode(KP_ROWS[r], OUTPUT);
    digitalWrite(KP_ROWS[r], LOW);
    delayMicroseconds(10);
    for (int c = 0; c < 3; c++)
      if (digitalRead(KP_COLS[c]) == LOW) m |= (uint16_t)(1u << (r * 3 + c));
    pinMode(KP_ROWS[r], INPUT);
  }
  return m;
}

static void writeRgb(uint8_t pin, const ttt::Outputs& o) {
  if (pin != rgbPinNow) {  // setting rgb_pin changed (v1.0 boards: 48)
    if (rgbPinNow) rgbLedWrite(rgbPinNow, 0, 0, 0);
    rgbPinNow = pin;
    memset(lastRgb, 1, 3);
  }
  uint8_t c[3] = {(uint8_t)(o.r / 4), (uint8_t)(o.g / 4), (uint8_t)(o.b / 4)};  // quarter brightness
  if (memcmp(c, lastRgb, 3)) { rgbLedWrite(pin, c[0], c[1], c[2]); memcpy(lastRgb, c, 3); }
}

static void loadStored() {
  prefs.begin(NVS_NS, true);
  ttt::Settings s;
  if (prefs.getBytes("set", &s, sizeof(s)) == sizeof(s)) robot.loadSettings(s);  // checked, ignored if invalid
  robot.loadWifi(prefs.getString("wifi", "").c_str());
  prefs.end();
}

// Runs only after a `set`, a calibration save or `wifi` (never in the normal control path).
static void saveStored(uint8_t bits, const ttt::Settings& s, const char* wifi) {
  prefs.begin(NVS_NS, false);
  if (bits & ttt::SAVE_SETTINGS) prefs.putBytes("set", &s, sizeof(s));
  if (bits & ttt::SAVE_WIFI) prefs.putString("wifi", wifi);
  prefs.end();
}

// ---- web (core 0)
static void appendEnc(String& q, const String& v) {
  for (size_t i = 0; i < v.length(); i++) {
    char c = v[i];
    if (c == '%' || c == '&' || c == '+' || c == '#' || c == '=' || c == ' ') {
      char b[4];
      snprintf(b, sizeof(b), "%%%02X", (unsigned char)c);
      q += b;
    } else {
      q += c;
    }
  }
}

static void apiRoute() {
  static char reply[1400];
  String q;
  for (int i = 0; i < server.args(); i++) {
    if (server.argName(i) == "plain") continue;
    if (q.length()) q += '&';
    q += server.argName(i);
    q += '=';
    appendEnc(q, server.arg(i));
  }
  String path = server.uri();
  xSemaphoreTake(robotLock, portMAX_DELAY);
  const char* j = robot.api(millis(), path.c_str(), q.c_str());
  strncpy(reply, j, sizeof(reply) - 1);
  reply[sizeof(reply) - 1] = 0;
  xSemaphoreGive(robotLock);
  server.send(200, "application/json", reply);
}

static void restartAp(bool& apOn) {
  char pass[64];
  xSemaphoreTake(robotLock, portMAX_DELAY);
  strncpy(pass, robot.wifiPassword(), sizeof(pass) - 1);
  pass[sizeof(pass) - 1] = 0;
  xSemaphoreGive(robotLock);
  if (apOn) { server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); apOn = false; }
  if (pass[0]) {  // no default password: the access point runs only after "wifi <password>" on the console
    uint64_t mac = ESP.getEfuseMac();
    char ssid[20];
    snprintf(ssid, sizeof(ssid), "TicTacToe-%02X%02X", (unsigned)((mac >> 32) & 0xff), (unsigned)((mac >> 40) & 0xff));
    WiFi.mode(WIFI_AP);
    if (WiFi.softAP(ssid, pass)) {
      server.begin();
      apOn = true;
      Serial.printf("wifi access point %s, page http://192.168.4.1/\n", ssid);  // never the password
    }
  } else {
    Serial.println("wifi off (set a password with: wifi <password>)");
  }
  memset(pass, 0, sizeof(pass));
}

static void webTask(void*) {
  static const char* const POSTS[] = {"/api/hello", "/api/stop", "/api/move", "/api/new", "/api/first",
                                      "/api/park", "/api/grid", "/api/square", "/api/centre", "/api/set",
                                      "/api/us", "/api/pen", "/api/jog", "/api/cal/start", "/api/cal/goto",
                                      "/api/cal/capture", "/api/cal/fit", "/api/cal/save", "/api/cal/end",
                                      "/api/cal/reset"};
  bool apOn = false;
  server.on("/", HTTP_GET, [] { server.send(200, "text/html", WEB_PAGE); });
  server.on("/api/state", HTTP_GET, apiRoute);
  for (size_t i = 0; i < sizeof(POSTS) / sizeof(POSTS[0]); i++) server.on(POSTS[i], HTTP_POST, apiRoute);
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  for (;;) {
    if (apRestart) { apRestart = false; restartAp(apOn); }
    if (apOn) server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---- setup / loop (core 1)
void setup() {
  // Safe state first (spec 4): servo signal pins LOW, no LEDC, no pulses until the servo rail reads >= 4.5 V for 1 s.
  for (int j = 0; j < 3; j++) { pinMode(SERVO_PINS[j], OUTPUT); digitalWrite(SERVO_PINS[j], LOW); }
  for (int r = 0; r < 4; r++) pinMode(KP_ROWS[r], INPUT);
  for (int c = 0; c < 3; c++) pinMode(KP_COLS[c], INPUT_PULLUP);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VSERVO, ADC_11db);

  robotLock = xSemaphoreCreateMutex();
  robot.begin(millis(), esp_random());
  loadStored();
  writeRgb(robot.settings().rgbPin, ttt::Outputs());
  Serial.println("tic-tac-toe robot " FW_VERSION " ready, type help");

  xTaskCreatePinnedToCore(webTask, "web", 6144, nullptr, 1, nullptr, 0);

  // Task watchdog on the loop task: 2 s, panic = reset (the robot then boots with no pulses until the rail is up).
  esp_task_wdt_config_t wdt = {.timeout_ms = 2000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(nullptr);
  nextUs = micros();
}

void loop() {
  uint32_t us = micros();
  if ((int32_t)(us - nextUs) < 0) return;
  nextUs += TICK_MS * 1000u;
  if ((uint32_t)(us - nextUs) > 20000u) nextUs = us + TICK_MS * 1000u;  // resync after a long stall

  ttt::Inputs in;
  in.keyMask = scanKeys();
  in.vservoPinMv = (uint16_t)analogReadMilliVolts(PIN_VSERVO);

  static char reply[640], event[400];
  static ttt::Settings set;
  static char wifi[64];
  reply[0] = event[0] = 0;

  xSemaphoreTake(robotLock, portMAX_DELAY);
  uint32_t now = millis();
  ttt::Outputs o = robot.tick(now, in);
  while (Serial.available() > 0) {
    robot.feed(now, (char)Serial.read());
    if (robot.reply()) {  // one reply per line; print it before the next line is parsed
      strncpy(reply, robot.reply(), sizeof(reply) - 1);
      robot.clearReply();
      xSemaphoreGive(robotLock);
      Serial.println(reply);
      reply[0] = 0;
      xSemaphoreTake(robotLock, portMAX_DELAY);
      o = robot.current(now);  // a command may have changed the pulses (e.g. stop: pen up at once)
    }
  }
  if (robot.event()) { strncpy(event, robot.event(), sizeof(event) - 1); robot.clearEvent(); }
  uint8_t bits = robot.takeSave();
  if (bits) {
    set = robot.settings();
    strncpy(wifi, robot.wifiPassword(), sizeof(wifi) - 1);
  }
  uint8_t rgbPin = robot.settings().rgbPin;
  xSemaphoreGive(robotLock);

  servos.update(hal, o.pulses, o.us);
  writeRgb(rgbPin, o);
  if (event[0]) Serial.println(event);
  if (bits) {
    saveStored(bits, set, wifi);
    memset(wifi, 0, sizeof(wifi));
    if (bits & ttt::SAVE_WIFI) apRestart = true;
  }
  esp_task_wdt_reset();
}
