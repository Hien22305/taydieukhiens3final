#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    // Keep the same network/IP used by the previous characterization tests.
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

    // One UDP packet for each new 50 Hz telemetry sequence.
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
    // 1  timestamp_us
    // 2  sequence
    // 3  mtf_height_cm
    // 4  mtf_distance_mm
    // 5  flow_x_at_1m
    // 6  flow_y_at_1m
    // 7  flow_quality
    // 8  flow_age_ms
    // 9  flow_timestamp_us
    // 10 imu_age_ms
    // 11 imu_timestamp_us
    // 12 gyro_roll_dps
    // 13 gyro_pitch_dps
    // 14 range_fresh
    // 15 flow_fresh
    // 16 imu_healthy
    //
    // Keep the /* */ wrapper for Serial Studio compatibility.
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
        telemetry.flowQuality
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
        telemetry.imuAgeMs,
        1
    );
    udp.print(',');

    udp.print(
        telemetry.imuTimestampUs
    );
    udp.print(',');

    udp.print(
        telemetry.gyroRollDps,
        1
    );
    udp.print(',');

    udp.print(
        telemetry.gyroPitchDps,
        1
    );
    udp.print(',');

    udp.print(
        telemetry.rangeFresh ? 1 : 0
    );
    udp.print(',');

    udp.print(
        telemetry.flowFresh ? 1 : 0
    );
    udp.print(',');

    udp.print(
        telemetry.imuHealthy ? 1 : 0
    );

    udp.println("*/");
    udp.endPacket();

    lastSentSequence = telemetry.sequence;
    haveSentSequence = true;
}
