#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdio.h>
#include <math.h>
#include "TestConfig.h"
#include "TelemetryUdp.h"
#include "TelemetryValues.h"
namespace {
WiFiUDP udp;
LocalOrigin origin;
uint32_t lastWifiTry = 0, lastSendMs = 0, lastGeneration = 0, sendFailures = 0;
bool started = false, sentAny = false;
void maintainWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!started) started = udp.begin(TestConfig::UDP_PORT) == 1;
        return;
    }
    if (started) { udp.stop(); started = false; }
    if (uint32_t(millis() - lastWifiTry) >= 5000) {
        lastWifiTry = millis(); WiFi.reconnect();
    }
}
}
void TelemetryUdp::begin() {
    WiFi.persistent(false); WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setAutoReconnect(true);
    WiFi.begin(TestConfig::WIFI_SSID, TestConfig::WIFI_PASSWORD); lastWifiTry = millis();
}
void TelemetryUdp::resetOrigin() { origin.valid = false; }
void TelemetryUdp::update(const RadioLink::Telemetry& t) {
    maintainWifi();
    if (!started || !t.generation) return;
    const uint32_t now = millis(), age = now - t.receivedMs;
    const bool fresh = t.valid && age < 1000;
    const bool newSample = !sentAny || t.generation != lastGeneration;
    if (!newSample && (fresh || uint32_t(now - lastSendMs) < 250)) return;
    if (uint32_t(now - lastSendMs) < 10) return;
    lastSendMs = now;
    TestProtocol::Snapshot s = t.sample;
    if (!fresh) s.flags = 0; // stale heartbeat displays NaN measurements, not stale live values
    double values[TELEMETRY_COLUMNS]; decodeValues(s, origin, values);
    values[62] = t.incomplete; values[63] = t.ok; values[64] = t.failed;
    values[65] = age; values[66] = sendFailures;
    char csv[1600]; size_t used = 0;
    csv[used++] = '/'; csv[used++] = '*';
    for (size_t i = 0; i < TELEMETRY_COLUMNS; ++i) {
        const char* separator = i ? "," : "";
        int count;
        if (!isfinite(values[i])) count = snprintf(csv + used, sizeof(csv) - used, "%snan", separator);
        else if (i == 4 || i == 5) count = snprintf(csv + used, sizeof(csv) - used, "%s%.7f", separator, values[i]);
        else if (floor(values[i]) == values[i]) count = snprintf(csv + used, sizeof(csv) - used, "%s%.0f", separator, values[i]);
        else count = snprintf(csv + used, sizeof(csv) - used, "%s%.4f", separator, values[i]);
        if (count < 0 || size_t(count) >= sizeof(csv) - used) { ++sendFailures; return; }
        used += size_t(count);
    }
    if (used + 4 >= sizeof(csv)) { ++sendFailures; return; }
    csv[used++] = '*'; csv[used++] = '/'; csv[used++] = '\n'; csv[used] = 0;
    if (TestConfig::ECHO_CSV_USB) Serial.print(csv);
    if (!udp.beginPacket(TestConfig::COMPUTER_IP, TestConfig::UDP_PORT)) { ++sendFailures; return; }
    const size_t written = udp.write(reinterpret_cast<const uint8_t*>(csv), used);
    const bool ok = udp.endPacket() == 1 && written == used;
    if (ok) { sentAny = true; lastGeneration = t.generation; } else ++sendFailures;
}
