#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <math.h>
#include <esp_system.h>
#include "config.h"

// Battery-side ESP32-C3, 3S. Companion to UPS Monitor v3.11.
static constexpr char HOST[] = "ups-battery-c3";
static constexpr uint8_t ADC_PINS[] = {0, 1, 3};
// Single-point calibration: BAT- to B1/B2/B3.
// Meter 4.05 / 8.12 / 12.20 V; previous C3 4.040 / 7.991 / 12.116 V.
static constexpr float DIVIDER_GAIN[3] = {7.8193069f, 7.9259167f, 7.8540773f};
static constexpr uint32_t REPORT_INTERVAL = 10000;
static constexpr uint32_t RETRY_INTERVAL = 60000;
static constexpr float CELL_MIN = 2.5f;
static constexpr float CELL_MAX = 4.30f;

WebServer web(80);
static bool servicesStarted = false;
static bool sampleReady = false;
static uint32_t lastRetry = 0;
static uint32_t lastSampleMs = 0;
static volatile uint8_t lastDisconnectReason = 0;

struct CellReadings {
  float v1 = 0, v2 = 0, v3 = 0;
  float cell1 = 0, cell2 = 0, cell3 = 0;
};
static CellReadings cachedCells;

static CellReadings readCells() {
  CellReadings result;
#if ENABLE_CELL_ADC
  float tap[3] = {};
  for (int i = 0; i < 3; ++i) {
    uint32_t sum = 0;
    for (int j = 0; j < 32; ++j) {
      sum += analogReadMilliVolts(ADC_PINS[i]);
      delay(2);
    }
    tap[i] = (sum / 32000.0f) * DIVIDER_GAIN[i];
  }
  result.v1 = tap[0];
  result.v2 = tap[1];
  result.v3 = tap[2];
  result.cell1 = tap[0];
  result.cell2 = tap[1] - tap[0];
  result.cell3 = tap[2] - tap[1];
#endif
  return result;
}

static bool valid3S() {
#if ENABLE_CELL_ADC
  if (!sampleReady) return false;
  const float c[] = {cachedCells.cell1, cachedCells.cell2, cachedCells.cell3};
  for (float v : c) {
    if (!isfinite(v) || v < CELL_MIN || v > CELL_MAX) return false;
  }
  return true;
#else
  return false;
#endif
}

static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    lastDisconnectReason = info.wifi_sta_disconnected.reason;
    Serial.printf("WiFi disconnected | reason: %u\n", (unsigned)lastDisconnectReason);
  } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    Serial.print("WiFi IP: ");
    Serial.println(WiFi.localIP());
  }
}

static void handleCellsApi() {
  const bool valid = valid3S();
  const uint32_t age = sampleReady ? (uint32_t)(millis() - lastSampleMs) : 0;
  const String mac = WiFi.macAddress();
  // JSON must remain valid even if a reading is non-finite.
  const float v1 = isfinite(cachedCells.v1) ? cachedCells.v1 : 0;
  const float v2 = isfinite(cachedCells.v2) ? cachedCells.v2 : 0;
  const float v3 = isfinite(cachedCells.v3) ? cachedCells.v3 : 0;
  char json[512];
  snprintf(json, sizeof(json),
    "{\"schema\":1,\"mac\":\"%s\",\"valid\":%s,\"count\":%d,"
    "\"ageMs\":%lu,\"taps\":[%.3f,%.3f,%.3f],"
    "\"rssi\":%d,\"uptimeMs\":%lu,\"lastDisconnectReason\":%u,\"resetReason\":%d}",
    mac.c_str(), valid ? "true" : "false", valid ? 3 : 0,
    (unsigned long)age, v1, v2, v3, (int)WiFi.RSSI(),
    (unsigned long)millis(), (unsigned)lastDisconnectReason, (int)esp_reset_reason());
  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Connection", "close");
  web.send(200, "application/json; charset=utf-8", json);
}

static void handleRoot() {
  char page[2200];
  const CellReadings c = cachedCells;
  const String ip = WiFi.localIP().toString();
  const String mac = WiFi.macAddress();
  const String gateway = WiFi.gatewayIP().toString();
  snprintf(page, sizeof(page),
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta http-equiv='refresh' content='5'>"
    "<meta name='viewport' content='width=device-width, initial-scale=1'>"
    "<style>body{background:#101827;color:#e5edf8;font-family:Arial,sans-serif;padding:20px;}"
    ".card{background:#1c2b40;border-radius:14px;padding:18px;margin:12px 0;}"
    ".value{font-size:28px;color:#62c7ff;}</style></head><body>"
    "<h1>UPS Battery Monitor C3</h1>"
    "<p>%s</p>"
    "<div class='card'>Cell 1<div class='value'>%.3f V</div></div>"
    "<div class='card'>Cell 2<div class='value'>%.3f V</div></div>"
    "<div class='card'>Cell 3<div class='value'>%.3f V</div></div>"
    "<div class='card'>Total<div class='value'>%.3f V</div></div>"
    "<div class='card'>V1: %.3f V<br>V2: %.3f V<br>V3: %.3f V</div>"
    "<div class='card'>IP: %s<br>MAC: %s<br>Gateway: %s<br>WiFi RSSI: %d dBm</div>"
    "</body></html>",
    valid3S() ? "3S: valid range" : "3S: readings unconfirmed",
    c.cell1, c.cell2, c.cell3, c.v3, c.v1, c.v2, c.v3,
    ip.c_str(), mac.c_str(), gateway.c_str(), WiFi.RSSI());
  web.sendHeader("Connection", "close");
  web.send(200, "text/html; charset=utf-8", page);
}

static void startServices() {
  ArduinoOTA.begin();
  web.begin();
  servicesStarted = true;
  Serial.print("OTA ready, IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("Web: http://");
  Serial.println(WiFi.localIP());
}

static void stopServices() {
  web.stop();
  ArduinoOTA.end();
  servicesStarted = false;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("C3 calibrated | reset reason: %d\n", (int)esp_reset_reason());
#if ENABLE_CELL_ADC
  analogReadResolution(12);
  for (uint8_t pin : ADC_PINS) {
    pinMode(pin, INPUT);
    analogSetPinAttenuation(pin, ADC_11db);
  }
#endif
  web.on("/", HTTP_GET, handleRoot);
  web.on("/api/cells", HTTP_GET, handleCellsApi);
  ArduinoOTA.setHostname(HOST);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { Serial.println("OTA start"); });
  ArduinoOTA.onEnd([]() { Serial.println("OTA complete"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error: %u\n", (unsigned)e); });
  WiFi.onEvent(onWiFiEvent);
  WiFi.setHostname(HOST);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastRetry = millis();
}

void loop() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!servicesStarted) startServices();
    ArduinoOTA.handle();
    web.handleClient();
  } else {
    if (servicesStarted) {
      stopServices();
      lastRetry = millis();
    }
    if ((uint32_t)(millis() - lastRetry) >= RETRY_INTERVAL) {
      lastRetry = millis();
      WiFi.reconnect();
    }
  }
  if (!sampleReady || (uint32_t)(millis() - lastSampleMs) >= REPORT_INTERVAL) {
    cachedCells = readCells();
    lastSampleMs = millis();
    sampleReady = true;
    Serial.printf("Cells: %.3f %.3f %.3f V | Total: %.3f V | 3S valid: %s\n",
      cachedCells.cell1, cachedCells.cell2, cachedCells.cell3, cachedCells.v3,
      valid3S() ? "yes" : "no");
    Serial.printf("WiFi status: %d | MAC: %s | IP: %s | RSSI: %d | uptime: %lu ms\n",
      (int)WiFi.status(), WiFi.macAddress().c_str(), WiFi.localIP().toString().c_str(),
      WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, (unsigned long)millis());
  }
  delay(5);
}
