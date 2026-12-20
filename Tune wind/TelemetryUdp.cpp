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

bool TelemetryUdp::turnOff()
{
    stopUdp();
    selectedProfile=-1;
    connectedBefore=false;
    wifiPhase=WifiPhase::Idle;
    const bool off=WiFi.mode(WIFI_OFF);
    connectionState=off ? WifiState::Off : WifiState::Failed;
    return off;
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

// Wind tune v1 (33 fields): fast frame + piggybacked slow diagnostics.
void TelemetryUdp::update(RadioState& r){
    ensureWifiConnected();const uint32_t now=millis();
    if(!isConnected()||!udpStarted||uint32_t(now-lastUdpSendMs)<UDP_SEND_INTERVAL_MS)return;
    const auto& f=r.windFast;const auto& d=r.windDiag;
    const bool fast=r.windFastValid&&uint32_t(now-r.windFastLocalMs)<WindTune::FRESH_MS;
    const bool diag=r.windDiagValid&&uint32_t(now-r.windDiagLocalMs)<WindTune::DIAG_FRESH_MS;
    static bool sentWind=false,lastWindValid=false;
    static uint32_t lastWindSample=0,lastWindHeartbeat=0;
    // Emit at each new complete fast frame; slow diagnostics piggyback.
    // No rows are manufactured merely because a sensor age increased.
    if(!forceUdpSend&&sentWind&&fast==lastWindValid&&(!fast||f.sampleUs==lastWindSample)&&
       uint32_t(now-lastWindHeartbeat)<1000U)return;
    lastUdpSendMs=now; // Bound failed send attempts too.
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
    if(udp.endPacket()==1&&complete){forceUdpSend=false;
        sentWind=true;lastWindValid=fast;lastWindSample=f.sampleUs;lastWindHeartbeat=now;}
}
