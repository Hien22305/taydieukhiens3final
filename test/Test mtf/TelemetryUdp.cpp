#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    // Giữ đúng mạng/IP PC đang dùng ở test cũ.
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
        WiFi.begin(
            ssid,
            pass
        );

        lastWifiRetryMs = millis();
    }

    void ensureWifi()
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            if (!udpStarted)
            {
                udpStarted =
                    udp.begin(UDP_PORT) == 1;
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

        if (
            static_cast<uint32_t>(
                nowMs - lastWifiRetryMs
            ) >= WIFI_RETRY_INTERVAL_MS
        )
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

void TelemetryUdp::update(
    const RadioLink::Telemetry& telemetry
)
{
    ensureWifi();

    if (
        !udpStarted ||
        !telemetry.valid
    )
    {
        return;
    }

    // Mỗi snapshot 50 Hz mới chỉ gửi 1 UDP packet.
    if (
        haveSentSequence &&
        telemetry.sequence == lastSentSequence
    )
    {
        return;
    }

    if (
        !udp.beginPacket(
            computerIp,
            UDP_PORT
        )
    )
    {
        return;
    }

    // CSV columns:
    // timestamp_us,
    // sequence,
    // mtf_height_cm,
    // mtf_distance_mm,
    // flow_x_at_1m,
    // flow_y_at_1m,
    // range_quality,
    // flow_quality,
    // range_age_ms,
    // flow_age_ms,
    // flow_timestamp_us,
    // flow_sequence,
    // range_fresh,
    // flow_fresh
    //
    // Bọc /* */ để giữ tương thích với cách nhận UDP test cũ.
    udp.print("/*");

    udp.print(telemetry.timestampUs);
    udp.print(',');

    udp.print(telemetry.sequence);
    udp.print(',');

    udp.print(
        telemetry.mtfHeightCm,
        2
    );
    udp.print(',');

    udp.print(
        telemetry.mtfDistanceMm
    );
    udp.print(',');

    udp.print(
        telemetry.flowXAt1m
    );
    udp.print(',');

    udp.print(
        telemetry.flowYAt1m
    );
    udp.print(',');

    udp.print(
        telemetry.rangeQuality
    );
    udp.print(',');

    udp.print(
        telemetry.flowQuality
    );
    udp.print(',');

    udp.print(
        telemetry.rangeAgeMs
    );
    udp.print(',');

    udp.print(
        telemetry.flowAgeMs,
        1
    );
    udp.print(',');

    udp.print(
        telemetry.flowTimestampUs
    );
    udp.print(',');

    udp.print(
        telemetry.flowSequence
    );
    udp.print(',');

    udp.print(
        telemetry.rangeFresh ? 1 : 0
    );
    udp.print(',');

    udp.print(
        telemetry.flowFresh ? 1 : 0
    );

    udp.println("*/");
    udp.endPacket();

    lastSentSequence = telemetry.sequence;
    haveSentSequence = true;
}
