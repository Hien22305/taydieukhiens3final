#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    // const char* ssid = "Trung 2.4G";
    // const char* pass = "trung1234";
    // const char* computer_ip = "192.168.1.8";

    const char* ssid = "Hihi";
    const char* pass = "hien22055";
    const char* computer_ip = "172.20.10.7";

    // const char* ssid = "Dinh Hien";
    // const char* pass = "dinhhien";
    // const char* computer_ip = "192.168.60.107";

    // const char* ssid = "DINH HIEN";
    // const char* pass = "dinhhien";
    // const char* computer_ip = "192.168.1.3";

    unsigned int localPort = 8080;
    WiFiUDP udp;

    constexpr uint32_t UDP_SEND_INTERVAL_MS = 10;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 3000;

    uint32_t lastUdpSendMs = 0;
    uint32_t lastWifiRetryMs = 0;
    uint8_t lastSentTuneSequence = 0;
    bool haveSentTuneSequence = false;
    bool udpStarted = false;

    void beginWifiConnection()
    {
        WiFi.begin(ssid, pass);
        lastWifiRetryMs = millis();
    }

    void ensureWifiConnected()
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            if (!udpStarted)
            {
                udpStarted = udp.begin(localPort) == 1;
            }
            return;
        }

        if (udpStarted)
        {
            udp.stop();
        }

        udpStarted = false;
        haveSentTuneSequence = false;

        const uint32_t now = millis();
        if (now - lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS)
        {
            beginWifiConnection();
        }
    }
}

void TelemetryUdp::begin()
{
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    beginWifiConnection();
}

bool TelemetryUdp::isConnected()
{
    return WiFi.status() == WL_CONNECTED;
}

void TelemetryUdp::update(const RadioState& radioState)
{
    ensureWifiConnected();

    if (!udpStarted || !radioState.tuneTelemetryValid)
    {
        return;
    }

    const uint32_t now = millis();
    if (now - lastUdpSendMs < UDP_SEND_INTERVAL_MS)
    {
        return;
    }

    if (
        haveSentTuneSequence &&
        radioState.tuneTelemetrySequence == lastSentTuneSequence
    )
    {
        return;
    }

    if (!udp.beginPacket(computer_ip, localPort))
    {
        return;
    }

    lastUdpSendMs = now;
    lastSentTuneSequence = radioState.tuneTelemetrySequence;
    haveSentTuneSequence = true;

    // =========================================================
    // UDP - DEBUG POSITION HOLD (19 BIẾN)
    //
    //  1 Height (cm)
    //  2 Raw Flow X @1m (cm/s)
    //  3 Raw Flow Y @1m (cm/s)
    //  4 V_MTF X (cm/s)
    //  5 V_MTF Y (cm/s)
    //  6 Fused Velocity X (cm/s)
    //  7 Fused Velocity Y (cm/s)
    //  8 Current Position X (cm)
    //  9 Current Position Y (cm)
    // 10 Target Position X (cm)
    // 11 Target Position Y (cm)
    // 12 Target Velocity X (cm/s)
    // 13 Target Velocity Y (cm/s)
    // 14 Pitch Command (deg)
    // 15 Roll Command (deg)
    // 16 Actual Pitch (deg)
    // 17 Actual Roll (deg)
    // 18 Flow Quality (0..255)
    // 19 Tune Sequence
    // =========================================================
    udp.print("/*");

    udp.print(radioState.droneHeightCm, 1);                    udp.print(",");
    udp.print(static_cast<float>(radioState.droneRawFlowVelXAt1m) * 0.1f, 1); udp.print(",");
    udp.print(static_cast<float>(radioState.droneRawFlowVelYAt1m) * 0.1f, 1); udp.print(",");

    udp.print(radioState.droneVelocityRawXCms, 1);              udp.print(",");
    udp.print(radioState.droneVelocityRawYCms, 1);              udp.print(",");

    udp.print(radioState.droneVelocityXCms, 1);                 udp.print(",");
    udp.print(radioState.droneVelocityYCms, 1);                 udp.print(",");

    udp.print(radioState.dronePositionXCm, 1);                  udp.print(",");
    udp.print(radioState.dronePositionYCm, 1);                  udp.print(",");

    udp.print(radioState.droneTargetPositionXCm, 1);            udp.print(",");
    udp.print(radioState.droneTargetPositionYCm, 1);            udp.print(",");

    udp.print(radioState.droneTargetVelocityXCms, 1);           udp.print(",");
    udp.print(radioState.droneTargetVelocityYCms, 1);           udp.print(",");

    udp.print(radioState.dronePitchCommandDeg, 2);               udp.print(",");
    udp.print(radioState.droneRollCommandDeg, 2);                udp.print(",");

    udp.print(radioState.droneActualPitchDeg, 2);                udp.print(",");
    udp.print(radioState.droneActualRollDeg, 2);                 udp.print(",");

    udp.print(radioState.droneFlowQuality);                      udp.print(",");

    udp.print(radioState.tuneTelemetrySequence);
    udp.println("*/");

    udp.endPacket();
}
