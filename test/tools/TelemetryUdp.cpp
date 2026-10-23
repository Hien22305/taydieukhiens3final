#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    // Giữ đúng mạng/IP PC đang dùng ở file test cũ.
    const char* ssid = "Trung 2.4G";
    const char* pass = "trung1234";
    const char* computerIp = "192.168.1.5";

    constexpr uint16_t UDP_PORT = 8080;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 3000UL;

    WiFiUDP udp;

    uint32_t lastWifiRetryMs = 0;
    uint32_t lastSentSequence = 0;
    bool haveSentSequence = false;
    bool udpStarted = false;

    void startWifi()
    {
        WiFi.begin(ssid, pass);
        lastWifiRetryMs = millis();
    }

    void ensureWifi()
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            if (!udpStarted)
            {
                udpStarted = udp.begin(UDP_PORT) == 1;
            }
            return;
        }

        if (udpStarted)
        {
            udp.stop();
            udpStarted = false;
        }

        haveSentSequence = false;

        const uint32_t nowMs = millis();
        if (static_cast<uint32_t>(nowMs - lastWifiRetryMs) >= WIFI_RETRY_INTERVAL_MS)
        {
            startWifi();
        }
    }
}

void TelemetryUdp::begin()
{
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    startWifi();
}

bool TelemetryUdp::isConnected()
{
    return WiFi.status() == WL_CONNECTED;
}

void TelemetryUdp::update(const RadioLink::Telemetry& telemetry)
{
    ensureWifi();

    if (!udpStarted || !telemetry.valid)
    {
        return;
    }

    // Chỉ gửi mỗi BMP sample mới. RF24 có thể request nhanh hơn ODR BMP.
    if (haveSentSequence && telemetry.sequence == lastSentSequence)
    {
        return;
    }

    if (!udp.beginPacket(computerIp, UDP_PORT))
    {
        return;
    }

    // Serial Studio / UDP CSV:
    // timestamp_us,sequence,baro_cm,mtf_cm,pressure_hpa,
    // temperature_c,ground_pressure_hpa,mtf_quality,mtf_age_ms,mtf_fresh
    udp.print("/*");
    udp.print(telemetry.timestampUs);
    udp.print(',');
    udp.print(telemetry.sequence);
    udp.print(',');
    udp.print(telemetry.baroHeightCm, 2);
    udp.print(',');
    udp.print(telemetry.mtfHeightCm, 2);
    udp.print(',');
    udp.print(telemetry.pressureHpa, 4);
    udp.print(',');
    udp.print(telemetry.temperatureC, 2);
    udp.print(',');
    udp.print(telemetry.groundPressureHpa, 4);
    udp.print(',');
    udp.print(telemetry.mtfQuality);
    udp.print(',');
    udp.print(telemetry.mtfAgeMs);
    udp.print(',');
    udp.print(telemetry.mtfFresh ? 1 : 0);
    udp.println("*/");
    udp.endPacket();

    lastSentSequence = telemetry.sequence;
    haveSentSequence = true;
}
