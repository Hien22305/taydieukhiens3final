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

    lastUdpSendMs = now;
    lastSentTuneSequence = radioState.tuneTelemetrySequence;
    haveSentTuneSequence = true;

    if (!udp.beginPacket(computer_ip, localPort))
    {
        return;
    }

    // =========================================================
    // UDP V8 - DEBUG ĐỘ CAO Z KALMAN (10 BIẾN)
    // 1: Laser Cm
    // 2: Kalman Z Cm
    // 3: Target Z Cm
    // 4: Kalman Vz (cm/s)
    // 5: Target Vz (cm/s)
    // 6: IMU Accel Z (cm/s^2)
    // 7: Base Throttle (us)
    // 8: Hover Throttle (us)
    // 9: PID Correction (us)
    // 10: PID Integral (us)
    // =========================================================
    udp.print("/*");
    udp.print(radioState.droneLaserFilteredCm, 1); udp.print(",");
    udp.print(radioState.droneAltitudeEstimateCm, 1); udp.print(",");
    udp.print(radioState.droneTargetAltitudeCm, 1); udp.print(",");

    udp.print(radioState.droneVerticalVelocityCms, 1); udp.print(",");
    udp.print(radioState.droneTargetVelocitySmoothedCms, 1); udp.print(",");

    udp.print(radioState.droneVerticalAccelerationCms2, 1); udp.print(",");

    udp.print(radioState.droneBaseThrottleUs, 0); udp.print(",");
    udp.print(radioState.droneHoverThrottleUs, 0); udp.print(",");
    udp.print(radioState.droneAltitudeCorrectionUs, 1); udp.print(",");
    udp.print(radioState.droneVelocityIntegralUs, 1);udp.print(",");
    udp.print(radioState.droneBaroAltitudeCm, 1);
    udp.println("*/");

    udp.endPacket();
}
