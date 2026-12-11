#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"
#include "TelemetryNetworkConfig.h"
#include <math.h>
#include <Preferences.h>
#include <string.h>
#include <atomic>

namespace
{
    using TelemetryUdp::WifiState;
    WiFiUDP udp;
    constexpr uint32_t UDP_SEND_INTERVAL_MS = 20;
    // This file is the controller-side tune profile selector. Set false for
    // the existing POS 120-field output, paired with the FC RadioLink profile.
    constexpr bool WIND_TUNE_OUTPUT = true;
    constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 5000;
    constexpr uint32_t WIFI_DRIVER_TRANSITION_TIMEOUT_MS = 2000;
    const uint16_t localPort = TelemetryNetworkConfig::UDP_PORT;

    enum class WifiPhase : uint8_t { Idle, Stopping, Starting, Connecting };
    WifiPhase wifiPhase = WifiPhase::Idle;
    uint32_t phaseStartedMs = 0;
    // WiFi callbacks run on Arduino's event task. Only these flags cross tasks;
    // the connection state machine and all driver calls stay in loop().
    std::atomic<bool> stationStopped{true};
    std::atomic<bool> stationStarted{false};
    int8_t selectedProfile = -1;
    WifiState connectionState = WifiState::Off;
    bool connectedBefore = false;
    bool udpStarted = false;
    bool forceUdpSend = true;
    uint32_t attemptStartedMs = 0;
    uint32_t retryStartedMs = 0;
    uint32_t lastUdpSendMs = 0;
    uint32_t connectionSerial = 0;

    char computerAddresses[TelemetryNetworkConfig::NETWORK_COUNT][16] = {};

    // Strict dotted IPv4, normalized without leading zeroes. No DNS lookup here.
    bool normalizeComputerAddress(const char* text, char* normalized)
    {
        if (text == nullptr || *text == '\0') return false;
        unsigned octets[4] = {};
        const char* cursor = text;
        for (uint8_t i = 0; i < 4; ++i)
        {
            uint8_t digits = 0;
            while (*cursor >= '0' && *cursor <= '9')
            {
                if (++digits > 3) return false;
                octets[i] = octets[i] * 10 + unsigned(*cursor++ - '0');
                if (octets[i] > 255) return false;
            }
            if (digits == 0) return false;
            if (i < 3) { if (*cursor != '.') return false; ++cursor; }
            else if (*cursor != '\0') return false;
        }
        // A PC destination must be unicast, not unspecified/loopback/multicast.
        if (octets[0] == 0 || octets[0] == 127 || octets[0] >= 224) return false;
        snprintf(normalized, 16, "%u.%u.%u.%u", octets[0], octets[1], octets[2], octets[3]);
        return true;
    }

    void loadComputerAddresses()
    {
        for (uint8_t i = 0; i < TelemetryNetworkConfig::NETWORK_COUNT; ++i)
            snprintf(computerAddresses[i], sizeof(computerAddresses[i]), "%s",
                     TelemetryNetworkConfig::networks[i].computerIp);
        Preferences settings;
        if (!settings.begin("wifi-pc", true)) return;
        for (uint8_t i = 0; i < TelemetryNetworkConfig::NETWORK_COUNT; ++i)
        {
            char key[12], normalized[16];
            snprintf(key, sizeof(key), "pc%u", unsigned(i));
            const String saved = settings.getString(key, computerAddresses[i]);
            if (normalizeComputerAddress(saved.c_str(), normalized))
                snprintf(computerAddresses[i], sizeof(computerAddresses[i]), "%s", normalized);
        }
        settings.end();
    }

    void stopUdp()
    {
        if (udpStarted) udp.stop();
        udpStarted = false;
        forceUdpSend = true;
    }

    bool stationConnected()
    {
        // Do not accept a previous profile's stale connection during a switch.
        return selectedProfile >= 0 && WiFi.status() == WL_CONNECTED &&
            WiFi.SSID() == TelemetryNetworkConfig::networks[selectedProfile].ssid &&
            static_cast<uint32_t>(WiFi.localIP()) != 0;
    }

    void failWifiConnection()
    {
        stopUdp();
        wifiPhase = WifiPhase::Idle;
        connectionState = WifiState::Failed;
        // Best-effort cancellation. The next attempt checks mode(OFF) again.
        WiFi.mode(WIFI_OFF);
        retryStartedMs = millis();
    }

    void beginWifiConnection()
    {
        stopUdp();
        connectionState = connectedBefore ? WifiState::Reconnecting : WifiState::Connecting;
        wifiPhase = WifiPhase::Stopping;
        phaseStartedMs = millis();
        // STA_STOP clears the previous attempt's asynchronous status. Do not
        // start a new station until that event has been processed by Arduino.
        if (!WiFi.mode(WIFI_OFF)) failWifiConnection();
    }

    void ensureWifiConnected()
    {
        // No WiFi.begin(), retries, or UDP setup before a touchscreen selection.
        if (selectedProfile < 0) return;
        const uint32_t now = millis();
        if (connectionState == WifiState::Failed)
        {
            if (uint32_t(now - retryStartedMs) >= WIFI_RETRY_INTERVAL_MS)
                beginWifiConnection();
            return;
        }
        if (wifiPhase == WifiPhase::Stopping)
        {
            if (!stationStopped.load() || WiFi.status() != WL_NO_SHIELD)
            {
                if (uint32_t(now - phaseStartedMs) >= WIFI_DRIVER_TRANSITION_TIMEOUT_MS)
                    failWifiConnection();
                return;
            }
            stationStopped.store(false);
            stationStarted.store(false);
            if (!WiFi.mode(WIFI_STA))
            {
                // A failed start may not generate STA_STOP at all.
                if (WiFi.getMode() == WIFI_OFF) stationStopped.store(true);
                failWifiConnection();
                return;
            }
            WiFi.setAutoReconnect(false);
            wifiPhase = WifiPhase::Starting;
            phaseStartedMs = millis();
            return;
        }
        if (wifiPhase == WifiPhase::Starting)
        {
            // STA_START sets WL_DISCONNECTED. Waiting here also prevents a
            // late STA_STOP from overwriting the new connection's status.
            if (!stationStarted.load() || WiFi.status() != WL_DISCONNECTED)
            {
                if (uint32_t(now - phaseStartedMs) >= WIFI_DRIVER_TRANSITION_TIMEOUT_MS)
                    failWifiConnection();
                return;
            }
            if (!WiFi.setSleep(false)) { failWifiConnection(); return; }
            const auto& profile = TelemetryNetworkConfig::networks[selectedProfile];
            attemptStartedMs = millis();
            wifiPhase = WifiPhase::Connecting;
            if (WiFi.begin(profile.ssid, profile.password) == WL_CONNECT_FAILED)
                failWifiConnection();
            return;
        }
        if (stationConnected())
        {
            wifiPhase = WifiPhase::Idle;
            if (connectionState != WifiState::Connected)
            {
                connectionState = WifiState::Connected;
                connectedBefore = true;
                ++connectionSerial;
                forceUdpSend = true;
            }
            if (!udpStarted) udpStarted = udp.begin(localPort) == 1;
            return;
        }
        stopUdp();
        if (connectionState == WifiState::Connected)
        {
            // Only retry the network explicitly selected during this boot.
            beginWifiConnection();
            return;
        }
        // Polling errors do not identify an attempt; Arduino can also retry
        // its first failure internally. Give this attempt its full deadline
        // instead of cancelling it because an earlier error is still visible.
        if (wifiPhase == WifiPhase::Connecting &&
            uint32_t(now - attemptStartedMs) >= WIFI_CONNECT_TIMEOUT_MS)
            failWifiConnection();
    }
}

void TelemetryUdp::begin()
{
    stopUdp();
    selectedProfile = -1;
    connectionState = WifiState::Off;
    wifiPhase = WifiPhase::Idle;
    phaseStartedMs = 0;
    connectedBefore = false;
    connectionSerial = 0;
    lastUdpSendMs = 0;
    static bool eventsRegistered = false;
    if (!eventsRegistered)
    {
        WiFi.onEvent([](WiFiEvent_t event)
        {
            if (event == ARDUINO_EVENT_WIFI_STA_START)
                stationStarted.store(true);
            else if (event == ARDUINO_EVENT_WIFI_STA_STOP)
            {
                stationStarted.store(false);
                stationStopped.store(true);
            }
        });
        eventsRegistered = true;
    }
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    // Turn the radio off, including any credentials left by an older firmware.
    // Do not erase flash: tuning Preferences and saved profiles remain untouched.
    WiFi.mode(WIFI_OFF);
    loadComputerAddresses();
}

bool TelemetryUdp::connectNetwork(uint8_t index)
{
    if (index >= networkCount()) return false;
    if (selectedProfile == static_cast<int8_t>(index) && isConnected()) return true;
    if (selectedProfile != static_cast<int8_t>(index)) connectedBefore = false;
    selectedProfile = static_cast<int8_t>(index);
    beginWifiConnection();
    return true;
}

uint8_t TelemetryUdp::networkCount() { return TelemetryNetworkConfig::NETWORK_COUNT; }
const char* TelemetryUdp::networkName(uint8_t index)
{
    return index < networkCount() ? TelemetryNetworkConfig::networks[index].ssid : "";
}
const char* TelemetryUdp::computerAddress(uint8_t index)
{
    return index < networkCount() ? computerAddresses[index] : "";
}
TelemetryUdp::ComputerAddressResult TelemetryUdp::saveComputerAddress(uint8_t index, const char* address)
{
    if (index >= networkCount()) return ComputerAddressResult::InvalidNetwork;
    char normalized[16];
    if (!normalizeComputerAddress(address, normalized)) return ComputerAddressResult::InvalidAddress;
    if (strcmp(computerAddresses[index], normalized) == 0) return ComputerAddressResult::Unchanged;
    Preferences settings;
    if (!settings.begin("wifi-pc", false)) return ComputerAddressResult::StorageError;
    char key[12];
    snprintf(key, sizeof(key), "pc%u", unsigned(index));
    const size_t written = settings.putString(key, normalized);
    settings.end();
    if (written != strlen(normalized)) return ComputerAddressResult::StorageError;
    snprintf(computerAddresses[index], sizeof(computerAddresses[index]), "%s", normalized);
    if (selectedProfile == static_cast<int8_t>(index)) forceUdpSend = true;
    return ComputerAddressResult::Saved;
}

int8_t TelemetryUdp::selectedNetwork() { return selectedProfile; }
TelemetryUdp::WifiState TelemetryUdp::wifiState()
{
    // Reflect physical link loss immediately, even before the next update().
    if (connectionState == WifiState::Connected && !stationConnected())
        return WifiState::Reconnecting;
    return connectionState;
}
bool TelemetryUdp::isConnected()
{
    return connectionState == WifiState::Connected && stationConnected();
}
String TelemetryUdp::localAddress()
{
    return isConnected() ? WiFi.localIP().toString() : String("--");
}
uint32_t TelemetryUdp::connectionGeneration() { return connectionSerial; }

void TelemetryUdp::update(RadioState& r){
    ensureWifiConnected();const uint32_t now=millis();
    static uint32_t rateMs=0,rateCount=0;
    static float exchangeHz=0;static bool rateValid=false;
    const uint32_t exchanges=r.txOkCount+r.txFailCount;
    if(!rateMs){rateMs=now;rateCount=exchanges;}
    if(uint32_t(now-rateMs)>=1000U){
        exchangeHz=float(uint32_t(exchanges-rateCount))*1000.0f/uint32_t(now-rateMs);
        rateCount=exchanges;rateMs=now;rateValid=true;
    }
    if(!isConnected()||!udpStarted||uint32_t(now-lastUdpSendMs)<UDP_SEND_INTERVAL_MS)return;
    using namespace RcProtocol;
    if(WIND_TUNE_OUTPUT){
        const auto& f=r.windFast;const auto& d=r.windDiag;
        const bool fast=r.windFastValid&&uint32_t(now-r.windFastLocalMs)<WindTune::FRESH_MS;
        const bool diag=r.windDiagValid&&uint32_t(now-r.windDiagLocalMs)<WindTune::DIAG_FRESH_MS;
        static bool sentWind=false,lastWindValid=false;
        static uint32_t lastWindSample=0,lastWindHeartbeat=0;
        // Emit at each new complete fast frame; slow diagnostics piggyback.
        // No rows are manufactured merely because a sensor age increased.
        if(!forceUdpSend&&sentWind&&fast==lastWindValid&&(!fast||f.sampleUs==lastWindSample)&&
           uint32_t(now-lastWindHeartbeat)<1000U)return;
        char frame[768];size_t used=2;frame[0]='/';frame[1]='*';bool overflow=false,first=true;
        unsigned fields=0;
        const auto out=[&](double v,uint8_t precision=3){
            ++fields;if(overflow)return;
            const int n=isfinite(v)?snprintf(frame+used,sizeof(frame)-used,"%s%.*f",first?"":",",precision,v):
                snprintf(frame+used,sizeof(frame)-used,"%snan",first?"":",");
            if(n<0||size_t(n)>=sizeof(frame)-used){overflow=true;return;}
            used+=size_t(n);first=false;
        };
        const auto si=[](int16_t x,double scale)->double{return x==INT16_MIN?NAN:x*scale;};
        const auto ui=[](uint16_t x,double scale)->double{return x==UINT16_MAX?NAN:x*scale;};
        out(fast?double(f.sampleUs):NAN,0);out(fast?f.baroHeightM:NAN,4);
        out(fast?double(f.sequence):NAN,0);out(fast?double(f.flags):NAN,0);
        for(auto v:f.groundVelocityBodyMmS)out(fast?si(v,.001):NAN);
        for(auto v:f.specificForceMmSS)out(fast?si(v,.001):NAN);
        out(fast?ui(f.rangeVerticalMm,.001):NAN);
        out(fast?ui(f.baroAge100Us,.1):NAN,1);out(fast?ui(f.rangeAge100Us,.1):NAN,1);
        out(fast?ui(f.velocityAge100Us,.1):NAN,1);
        for(auto v:f.accelBiasMmSS)out(fast?si(v,.001):NAN);
        for(auto v:f.windWorldMmS)out(fast?si(v,.001):NAN);
        for(auto v:f.eulerCd)out(fast?si(v,.01):NAN,2);
        out(fast?ui(f.gyroNormMilliRadS,.001):NAN);out(fast?ui(f.airDensityMilliKgM3,.001):NAN);
        out(diag?double(d.sampleUs):NAN,0);
        for(float v:d.windVariance)out(diag?v:NAN,6);
        for(auto v:d.innovationMmSS)out(diag?si(v,.001):NAN);
        for(auto v:d.testRatioMilli)out(diag?ui(v,.001):NAN);
        out(diag?ui(d.sAccMmS,.001):NAN);out(diag?ui(d.maxUpdateUs,1):NAN,0);
        out(diag?ui(d.imuWindowUs,1):NAN,0);out(diag?double(d.session):NAN,0);
        if(overflow||fields!=WindTune::FIELD_COUNT||used+3>sizeof(frame))return;
        frame[used++]='*';frame[used++]='/';frame[used++]='\n';
        if(!udp.beginPacket(computerAddress(static_cast<uint8_t>(selectedProfile)),localPort))return;
        const bool complete=udp.write(reinterpret_cast<const uint8_t*>(frame),used)==used;
        if(udp.endPacket()==1&&complete){forceUdpSend=false;lastUdpSendMs=now;
            sentWind=true;lastWindValid=fast;lastWindSample=f.sampleUs;lastWindHeartbeat=now;}
        return;
    }
    const bool fast=r.posFusionFastValid&&uint32_t(now-r.posFusionFastLocalMs)<400;
    const bool gps=r.posFusionGpsValid&&uint32_t(now-r.posFusionGpsLocalMs)<1600;
    const bool diag=r.posFusionDiagValid&&uint32_t(now-r.posFusionDiagLocalMs)<1200;
    const bool applied=r.posFusionAppliedValid&&uint32_t(now-r.posFusionAppliedLocalMs)<5000;
    const auto& f=r.posFusionFast;const auto& g=r.posFusionGps;const auto& d=r.posFusionDiag;const auto& t=r.posFusionApplied;
    const auto& c=r.posGpsCoordinates;
    const auto& w=r.posWaitDebug;
    const bool dbg=r.posWaitDebugValid&&uint32_t(now-r.posWaitDebugLocalMs)<PosWaitDebug::FRESH_MS&&
        (!fast||w.session==f.session);
    const bool event=dbg&&w.eventSequence;
    const bool gpsDiagnostics=r.posGpsCoordinatesValid&&c.reserved[0]==1&&
        uint32_t(now-r.posGpsDiagnosticsLocalMs)<1600;
    const bool coordinates=gps&&r.posGpsCoordinatesValid&&uint32_t(now-r.posGpsCoordinatesLocalMs)<1600&&
        c.gps.sequence==g.sequence&&c.gps.sampleMs==g.sampleMs&&(!fast||c.session==f.session);
    static bool sent=false;static uint32_t lastFast=0,lastGps=0,lastDiag=0,lastRevision=0,lastHeartbeat=0;
    static uint32_t lastGpsDiagnostic=0;
    static uint32_t lastDebugSequence=0;
    static uint8_t lastValid=0;
    const uint8_t valid=(fast?1:0)|(gps?2:0)|(diag?4:0)|(applied?8:0)|(dbg?16:0);
    if(!forceUdpSend&&sent&&valid==lastValid&&(!gpsDiagnostics||c.fcMs==lastGpsDiagnostic)&&(!fast||f.fcMs==lastFast)&&(!gps||g.sequence==lastGps)&&
       (!diag||d.fcMs==lastDiag)&&(!dbg||w.sequence==lastDebugSequence)&&(!applied||t.revision==lastRevision)&&uint32_t(now-lastHeartbeat)<1000)return;
    char frame[1400];size_t used=2;frame[0]='/';frame[1]='*';bool overflow=false;
    bool first=true;
    const auto out=[&](double v,uint8_t precision=3){
        if(overflow)return;
        const int n=isfinite(v)?snprintf(frame+used,sizeof(frame)-used,"%s%.*f",first?"":",",precision,v):
            snprintf(frame+used,sizeof(frame)-used,"%snan",first?"":",");
        if(n<0||size_t(n)>=sizeof(frame)-used){overflow=true;return;}
        used+=size_t(n);first=false;
    };
    const auto i16=[](int16_t x,double scale)->double{return x==INT16_MIN?NAN:x*scale;};
    const auto i8=[](int8_t x,double scale)->double{return x==INT8_MIN?NAN:x*scale;};
    const auto u8=[](uint8_t x,double scale)->double{return x==255?NAN:x*scale;};
    const auto u16=[](uint16_t x,double scale)->double{return x==UINT16_MAX?NAN:x*scale;};
    const auto i32=[](int32_t x,double scale)->double{return x==INT32_MIN?NAN:x*scale;};
    out(fast?double(f.fcMs):NAN,0);out(gps?double(g.sampleMs):NAN,0);out(gps?double(g.sequence):NAN,0);
    out(fast?double(f.flags):NAN,0);out(fast?double(f.phaseReasons&4095U):NAN,0);
    out(fast?double(f.phaseReasons>>13):NAN,0);out(fast?double((f.phaseReasons>>12)&1):NAN,0);
    out(fast?double((f.flags&2048U)!=0):NAN,0); // 1..8 clocks, flags, phase, requested/active
    out(fast?i16(f.altitudeCm,.01):NAN);out(fast?i16(f.verticalVelocityCms10,.001):NAN);
    for(auto v:f.positionCm)out(fast?i16(v,.01):NAN);
    for(auto v:f.velocityCms10)out(fast?i16(v,.001):NAN);
    for(auto v:f.targetPositionCm)out(fast?i16(v,.01):NAN);
    for(auto v:f.targetVelocityCms10)out(fast?i16(v,.001):NAN); // 9..18 SI, actual PID speed setpoint
    for(auto v:f.commandedHalfDeg)out(fast?i8(v,.5):NAN,2);
    for(auto v:f.actualHalfDeg)out(fast?i8(v,.5):NAN,2);
    out(fast?i16(f.yawRateDps10,.1):NAN,2);out(fast?u16(f.headingCd,.01):NAN,2); // 19..24
    for(auto v:f.mtfVelocityCms)out(fast?i16(v,.01):NAN);
    for(auto v:g.positionCm)out(gps?i32(v,.01):NAN);
    for(auto v:g.velocityCms10)out(gps?i16(v,.001):NAN);
    out(gps?u16(g.hAccCm,.01):NAN);out(gps?u16(g.sAccCms10,.001):NAN);
    out(gps?double(g.fixType):NAN,0);out(gps?double(g.satellites):NAN,0); // 25..34 raw observations in same XY frame
    out(fast?double(f.flowQuality):NAN,0);out(fast?u8(f.flowAge10Ms,10):NAN,0);
    out(fast?u8(f.gpsAge10Ms,10):NAN,0);out(diag?u8(d.positionSigmaDm,.1):NAN);
    out(fast?u8(f.velocitySigmaCms,.01):NAN);
    out(diag?u8(d.gpsPosRatio100,.01):NAN);out(diag?u8(d.gpsVelRatio100,.01):NAN);out(diag?u8(d.flowRatio100,.01):NAN);
    for(auto v:d.accelBiasCms2)out(diag?i16(v,.01):NAN);
    for(auto v:d.imuAccelCms2)out(diag?i16(v,.01):NAN);
    out(diag?u16(d.trackingVelocityCms,.01):NAN);out(diag?u16(d.trackingPositionCm,.01):NAN);
    out(diag?u16(d.headingAgeMs,1):NAN,0);out(diag?u8(d.gpsPositionAge10Ms,10):NAN,0); // 35..50
    out(fast?double(f.session):NAN,0);out(fast?double(uint32_t(now-r.posFusionFastLocalMs)):NAN,0);
    out(gps?double(uint32_t(now-r.posFusionGpsLocalMs)):NAN,0);
    out(diag?double(uint32_t(now-r.posFusionDiagLocalMs)):NAN,0);
    out(diag?double(d.maxUpdateUs):NAN,0);out(diag?double(d.dropped):NAN,0);
    out(coordinates?double(c.latE7)*1e-7:NAN,7);out(coordinates?double(c.lonE7)*1e-7:NAN,7);
    out(coordinates?i32(c.northCm,.01):NAN);out(coordinates?i32(c.eastCm,.01):NAN);
    out(gpsDiagnostics?double(c.gpsEpochIntervalMs):NAN,0);out(gpsDiagnostics?double(c.waitEventWord):NAN,0);
    out(applied?double(t.revision):NAN,0);out(applied?double(uint32_t(now-r.posFusionAppliedLocalMs)):NAN,0);
    for(auto v:f.pilotVelocityCms)out(fast?i8(v,.01):NAN);
    out(gps?double(g.accepted):NAN,0);out(diag?double(d.flowAcquireCount):NAN,0); // 51..68
#define POS_WAIT_FIELD(name,units,value,precision) out(value,precision);
#include "PosWaitUdpFields.inc"
#undef POS_WAIT_FIELD
    if(overflow||used+3>sizeof(frame))return;
    frame[used++]='*';frame[used++]='/';frame[used++]='\n';
    if(!udp.beginPacket(computerAddress(static_cast<uint8_t>(selectedProfile)),localPort))return;
    const bool complete=udp.write(reinterpret_cast<const uint8_t*>(frame),used)==used;
    if(udp.endPacket()==1&&complete){forceUdpSend=false;lastUdpSendMs=lastHeartbeat=now;sent=true;lastValid=valid;
        lastDebugSequence=dbg?w.sequence:0;
        lastGpsDiagnostic=gpsDiagnostics?c.fcMs:0;lastFast=fast?f.fcMs:0;lastGps=gps?g.sequence:0;lastDiag=diag?d.fcMs:0;lastRevision=applied?t.revision:0;}
}
