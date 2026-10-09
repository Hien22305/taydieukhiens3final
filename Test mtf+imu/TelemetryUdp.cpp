#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    const char* ssid = "Trung 2.4G";
    const char* pass = "trung1234";
    const char* computerIp = "192.168.1.8";

    // const char* ssid = "Dinh Hien";
    // const char* pass = "dinhhien";
    // const char* computerIp = "192.168.60.107";

    constexpr uint16_t UDP_PORT = 8080;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 3000UL;

    WiFiUDP udp;

    uint32_t lastWifiRetryMs = 0;
    uint32_t lastSentTimestampUs = 0;
    bool haveSentTimestamp = false;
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
                udpStarted = udp.begin(UDP_PORT) == 1;
            }
            return;
        }

        if (udpStarted)
        {
            udp.stop();
            udpStarted = false;
        }

        haveSentTimestamp = false;

        const uint32_t nowMs = millis();
        if (
            static_cast<uint32_t>(nowMs - lastWifiRetryMs) >=
            WIFI_RETRY_INTERVAL_MS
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

    if (!udpStarted || !telemetry.valid)
    {
        return;
    }

    // One UDP packet for each new 100 Hz telemetry snapshot.
    // The nRF24 packet uses timestamp_us as the sample identity.
    if (
        haveSentTimestamp &&
        telemetry.timestampUs == lastSentTimestampUs
    )
    {
        return;
    }

    if (!udp.beginPacket(computerIp, UDP_PORT))
    {
        return;
    }

    // CSV columns (19 fields):
    //  1  timestamp_us
    //  2  esp_rx_sequence
    //  3  mtf_height_cm
    //  4  flow_x_at_1m
    //  5  flow_y_at_1m
    //  6  flow_quality
    //  7  flow_age_ms
    //  8  gyro_roll_dps
    //  9  gyro_pitch_dps
    // 10  roll_deg
    // 11  pitch_deg
    // 12  yaw_deg
    // 13  position_x_cm
    // 14  position_y_cm
    // 15  position_valid
    // 16  mtf_velocity_x_cm_s
    // 17  mtf_velocity_y_cm_s
    // 18  kalman_velocity_x_cm_s
    // 19  kalman_velocity_y_cm_s
    //
    // Keep the /* */ wrapper for Serial Studio compatibility.
    udp.print("/*");

    udp.print(telemetry.timestampUs);                    udp.print(',');
    udp.print(telemetry.sequence);                       udp.print(',');
    udp.print(telemetry.mtfHeightCm, 1);                 udp.print(',');
    udp.print(telemetry.flowXAt1m);                      udp.print(',');
    udp.print(telemetry.flowYAt1m);                      udp.print(',');
    udp.print(telemetry.flowQuality);                    udp.print(',');
    udp.print(telemetry.flowAgeMs, 0);                   udp.print(',');
    udp.print(telemetry.gyroRollDps, 1);                 udp.print(',');
    udp.print(telemetry.gyroPitchDps, 1);                udp.print(',');
    udp.print(telemetry.rollDeg, 1);                     udp.print(',');
    udp.print(telemetry.pitchDeg, 1);                    udp.print(',');
    udp.print(telemetry.gyroYawDps, 1);                 udp.print(',');
    udp.print(telemetry.positionXCm, 1);                 udp.print(',');
    udp.print(telemetry.positionYCm, 1);                 udp.print(',');
    udp.print(telemetry.positionValid ? 1 : 0);          udp.print(',');
    udp.print(telemetry.mtfVelocityXCms, 1);             udp.print(',');
    udp.print(telemetry.mtfVelocityYCms, 1);             udp.print(',');
    udp.print(telemetry.kalmanVelocityXCms, 1);          udp.print(',');
    udp.print(telemetry.kalmanVelocityYCms, 1);

    udp.println("*/");
    udp.endPacket();

    lastSentTimestampUs = telemetry.timestampUs;
    haveSentTimestamp = true;
}
