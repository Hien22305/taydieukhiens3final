#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"

namespace
{
    const char* ssid = "Trung 2.4G";
    const char* pass = "trung1234";
    const char* computer_ip = "192.168.1.5";

    // const char* ssid = "Hihi";
    // const char* pass = "hien22055";
    // const char* computer_ip = "172.20.10.7";

    // const char* ssid = "Dinh Hien";
    // const char* pass = "dinhhien";
    // const char* computer_ip = "192.168.60.103";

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
    // UDP - DEBUG POSITION HOLD (20 BIẾN)
    //
    //  1 Height (cm)
    //  2 Raw Flow X @1m (cm/s)
    //  3 Raw Flow Y @1m (cm/s)
    //  4 Fused Velocity X (cm/s)
    //  5 Fused Velocity Y (cm/s)
    //  6 Position Error X (cm)
    //  7 Position Error Y (cm)
    //  8 Pitch Command (deg)
    //  9 Roll Command (deg)
    // 10 Actual Pitch (deg)
    // 11 Actual Roll (deg)
    // 12 Gyro Pitch (deg/s)
    // 13 Gyro Roll (deg/s)
    // 14 Motor 1 (0..255)
    // 15 Motor 2 (0..255)
    // 16 Motor 3 (0..255)
    // 17 Motor 4 (0..255)
    // 18 Flow Quality (0..255)
    // 19 Range Quality (0..255)
    // 20 Status Flags (bit field)
    // =========================================================
    udp.print("/*");

    udp.print(radioState.droneHeightCm, 1);              udp.print(",");
    udp.print(static_cast<float>(radioState.droneRawFlowVelXAt1m) * 0.1f, 1); udp.print(",");
    udp.print(static_cast<float>(radioState.droneRawFlowVelYAt1m) * 0.1f, 1); udp.print(",");
    udp.print(radioState.droneVelocityXCms, 1);           udp.print(",");
    udp.print(radioState.droneVelocityYCms, 1);           udp.print(",");
    udp.print(radioState.dronePositionErrorXCm, 1);       udp.print(",");
    udp.print(radioState.dronePositionErrorYCm, 1);       udp.print(",");
    udp.print(radioState.dronePitchCommandDeg, 2);        udp.print(",");
    udp.print(radioState.droneRollCommandDeg, 2);         udp.print(",");
    udp.print(radioState.droneActualPitchDeg, 2);         udp.print(",");
    udp.print(radioState.droneActualRollDeg, 2);          udp.print(",");
    udp.print(radioState.droneGyroPitchDps, 1);           udp.print(",");
    udp.print(radioState.droneGyroRollDps, 1);            udp.print(",");
    udp.print(radioState.droneMotor1);                    udp.print(",");
    udp.print(radioState.droneMotor2);                    udp.print(",");
    udp.print(radioState.droneMotor3);                    udp.print(",");
    udp.print(radioState.droneMotor4);                    udp.print(",");
    udp.print(radioState.droneFlowQuality);               udp.print(",");
    udp.print(radioState.droneRangeQuality);              udp.print(",");
    udp.print(radioState.droneStatusFlags);
    udp.println("*/");

    udp.endPacket();
}
