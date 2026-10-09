#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"
#include <math.h>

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
    // const char* computer_ip = "192.168.60.103";

    // const char* ssid = "DINH HIEN";
    // const char* pass = "dinhhien";
    // const char* computer_ip = "192.168.1.3";

    unsigned int localPort = 8080;
    WiFiUDP udp;

    constexpr uint32_t UDP_SEND_INTERVAL_MS = 20;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 3000;

    uint32_t lastUdpSendMs = 0;
    uint32_t lastWifiRetryMs = 0;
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

void TelemetryUdp::update(const RadioState& r)
{
    ensureWifiConnected();
    const uint32_t now = millis();
    if (!udpStarted || uint32_t(now - lastUdpSendMs) < UDP_SEND_INTERVAL_MS) return;
    if (!udp.beginPacket(computer_ip, localPort)) return;
    lastUdpSendMs = now;
    using namespace RcProtocol;
    const bool ui = r.telemetryValid && uint32_t(now-r.lastTelemetryTimeMs) <= 1000;
    const bool tune = r.tuneTelemetryValid && uint32_t(now-r.lastTuneTelemetryTimeMs) <= 1000;
    const bool gps = r.gpsTelemetryValid && uint32_t(now-r.lastGpsTelemetryTimeMs) <= 1000;
    const bool mag = r.magTelemetryValid && uint32_t(now-r.lastMagTelemetryTimeMs) <= 1000;
    const auto& g = r.gpsTelemetry;
    const auto& m = r.magTelemetry;
    const uint16_t gf = gps ? g.flags : 0;
    const uint16_t uf = ui ? r.gpsUiFlags : 0;
    const uint32_t magAge = mag ? uint32_t(m.sampleAgeMs) + uint32_t(now-r.lastMagTelemetryTimeMs) : 65535;
    const bool magGood = mag && (m.flags & MAG_HEALTHY) && !(m.flags & MAG_OVERFLOW) && magAge < 200;
    bool first = true;
    const auto out = [&](double value, uint8_t digits = 3) {
        if (!first) udp.print(',');
        first = false;
        if (!isfinite(value)) udp.print("nan");
        else udp.print(value, digits);
    };
    udp.print("/*");
    // 1..19 = exact Position Hold tuning stream.
    // 1 Height (cm)
    // 2-3 Raw Flow X/Y @1m (cm/s)
    // 4-5 V_MTF X/Y (cm/s)
    // 6-7 Fused Velocity X/Y (cm/s)
    // 8-9 Current Position X/Y (cm)
    // 10-11 Target Position X/Y (cm)
    // 12-13 Target Velocity X/Y (cm/s)
    // 14-15 Pitch/Roll command (deg)
    // 16-17 Actual Pitch/Roll (deg)
    // 18 Flow Quality
    // 19 Tune Sequence
    out(tune ? r.droneHeightCm : NAN, 1);
    out(tune ? r.droneRawFlowVelXAt1m * 0.1 : NAN, 1);
    out(tune ? r.droneRawFlowVelYAt1m * 0.1 : NAN, 1);
    out(tune ? r.droneVelocityRawXCms : NAN, 1);
    out(tune ? r.droneVelocityRawYCms : NAN, 1);
    out(tune ? r.droneVelocityXCms : NAN, 1);
    out(tune ? r.droneVelocityYCms : NAN, 1);
    out(tune ? r.dronePositionXCm : NAN, 1);
    out(tune ? r.dronePositionYCm : NAN, 1);
    out(tune ? r.droneTargetPositionXCm : NAN, 1);
    out(tune ? r.droneTargetPositionYCm : NAN, 1);
    out(tune ? r.droneTargetVelocityXCms : NAN, 1);
    out(tune ? r.droneTargetVelocityYCms : NAN, 1);
    out(tune ? r.dronePitchCommandDeg : NAN, 2);
    out(tune ? r.droneRollCommandDeg : NAN, 2);
    out(tune ? r.droneActualPitchDeg : NAN, 2);
    out(tune ? r.droneActualRollDeg : NAN, 2);
    out(tune ? r.droneFlowQuality : NAN, 0);
    out(r.tuneTelemetrySequence, 0);
    // 20..54 = GPS + MAG + freshness diagnostics retained from GPS build.
    // Absent values stay nan, never a fake 0,0 fix.
    out((gf & GPS_POSITION) ? g.latE7 * 1e-7 : NAN, 7);
    out((gf & GPS_POSITION) ? g.lonE7 * 1e-7 : NAN, 7);
    out((gf & GPS_ALTITUDE) ? g.altitudeMm * 0.001 : NAN);
    out((gf & GPS_SPEED) ? g.speedMmS * 0.001 : NAN);
    out((gf & GPS_COURSE) ? g.courseE5 * 1e-5 : NAN, 2);
    out((uf & GPS_VIEW) ? r.gpsSatellitesView : NAN, 0);
    out((uf & GPS_USED) ? r.gpsSatellitesUsed : NAN, 0);
    out((gf & GPS_FIX) ? 1 : 0, 0);
    out((uf & GPS_LINK) ? r.gpsFixType : NAN, 0);
    out((gf & GPS_HDOP) ? g.hdop100 * 0.01 : NAN, 2);
    out(gf, 0);
    out(gps ? fmin(65535.0, double(g.positionAgeMs) + uint32_t(now-r.lastGpsTelemetryTimeMs)) : 65535, 0);
    out(gps ? g.sampleSequence : NAN, 0); out((gf & GPS_LINK) ? 1 : 0, 0);
    // 34..45 MAG and GPS diagnostic counters. Raw MAG axes are NOT heading.
    out(magGood ? m.x : NAN, 0); out(magGood ? m.y : NAN, 0); out(magGood ? m.z : NAN, 0);
    out(fmin(65535.0, double(magAge)), 0); out(mag ? double(m.sampleSequence) : NAN, 0);
    out(magGood ? 1 : 0, 0); out(mag && (m.flags & MAG_OVERFLOW) ? 1 : 0, 0);
    out(mag ? m.errors : NAN, 0); out(mag ? m.status : NAN, 0);
    out(mag ? double(m.gpsFrames) : NAN, 0); out(mag ? double(m.gpsErrors) : NAN, 0);
    out(mag ? double(m.gpsBytes) : NAN, 0);
    // 46..54 separate telemetry freshness from sensor validity.
    out(ui, 0); out(tune, 0); out(gps, 0); out(mag, 0); out(now, 0);
    out(ui ? uint32_t(now-r.lastTelemetryTimeMs) : 65535, 0);
    out(tune ? uint32_t(now-r.lastTuneTelemetryTimeMs) : 65535, 0);
    out(gps ? uint32_t(now-r.lastGpsTelemetryTimeMs) : 65535, 0);
    out(mag ? uint32_t(now-r.lastMagTelemetryTimeMs) : 65535, 0);
    udp.println("*/");
    udp.endPacket();
}
