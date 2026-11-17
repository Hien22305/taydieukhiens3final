#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"
#include "TelemetryNetworkConfig.h"
#include <math.h>
#include <Preferences.h>
#include <string.h>

namespace
{
    using TelemetryUdp::WifiState;
    WiFiUDP udp;
    constexpr uint32_t UDP_SEND_INTERVAL_MS = 20;
    constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 5000;
    const uint16_t localPort = TelemetryNetworkConfig::UDP_PORT;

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

    void beginWifiConnection()
    {
        stopUdp();
        WiFi.disconnect(false, false);
        connectionState = connectedBefore ? WifiState::Reconnecting : WifiState::Connecting;
        attemptStartedMs = millis();
        const auto& profile = TelemetryNetworkConfig::networks[selectedProfile];
        WiFi.begin(profile.ssid, profile.password);
    }

    void ensureWifiConnected()
    {
        // No WiFi.begin(), retries, or UDP setup before a touchscreen selection.
        if (selectedProfile < 0) return;
        const uint32_t now = millis();
        if (stationConnected())
        {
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
        if (connectionState == WifiState::Failed)
        {
            if (uint32_t(now - retryStartedMs) >= WIFI_RETRY_INTERVAL_MS)
                beginWifiConnection();
            return;
        }
        const wl_status_t status = WiFi.status();
        if (status == WL_CONNECT_FAILED || status == WL_NO_SSID_AVAIL ||
            uint32_t(now - attemptStartedMs) >= WIFI_CONNECT_TIMEOUT_MS)
        {
            connectionState = WifiState::Failed;
            retryStartedMs = now;
            WiFi.disconnect(false, false);
        }
    }
}

void TelemetryUdp::begin()
{
    stopUdp();
    selectedProfile = -1;
    connectionState = WifiState::Off;
    connectedBefore = false;
    connectionSerial = 0;
    lastUdpSendMs = 0;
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
    if (selectedProfile == static_cast<int8_t>(index) &&
        (isConnected() || connectionState == WifiState::Connecting ||
         connectionState == WifiState::Reconnecting)) return true;
    selectedProfile = static_cast<int8_t>(index);
    connectedBefore = false;
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.setSleep(false);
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


// Barometer survey v1. No duplicated samples and no mixed-event fields.
void TelemetryUdp::update(RadioState& r){
    ensureWifiConnected();const uint32_t now=millis();
    if(!isConnected()||!udpStarted||!r.baroSurveyValid||uint32_t(now-r.baroSurveyLocalMs)>=RcProtocol::BARO_SURVEY_TTL_MS)return;
    const auto& p=r.baroSurvey;static uint32_t lastSequence=0;static bool have=false;
    if(have&&p.sequence==lastSequence)return;
    auto v=[](int16_t n)->double{return n==INT16_MIN?NAN:double(n);};
    const bool laser=p.flags&2U,att=p.flags&8U,xy=p.flags&16U;
    const double values[]={double(p.sequence),double(p.captureUs),double(p.baroUs),double(p.imuUs),double(p.rangeMs),p.pressureHpa,p.groundHpa,v(p.temperatureCd)/100,4433000.0*(1.0-pow(double(p.pressureHpa)/p.groundHpa,0.19029495718363465)),laser?p.rangeMm*.1:NAN,laser?p.rangeMm*.1*cos(v(p.rollCd)*.0001745329252)*cos(v(p.pitchCd)*.0001745329252):NAN,double(p.rangeQuality),double(p.flags),double(p.phase),v(p.rollCd)/100,v(p.pitchCd)/100,v(p.yawCd)/100,v(p.gyroDps10[0])/10,v(p.gyroDps10[1])/10,v(p.gyroDps10[2])/10,att?v(p.accelerationCms2[0]):NAN,att?v(p.accelerationCms2[1]):NAN,att?v(p.accelerationCms2[2]):NAN,xy?v(p.velocityCms[0]):NAN,xy?v(p.velocityCms[1]):NAN,v(p.zCm)/1,v(p.vzCms)/1,v(p.targetCm)/1,v(p.commandCms)/1,double(p.throttleUs),double(p.hoverUs),p.xyAgeMs==65535?NAN:double(p.xyAgeMs),double(uint32_t(p.captureUs-p.rangeMs*1000U)/1000U)};
    char frame[1200];size_t used=2;frame[0]='/';frame[1]='*';
    for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);++i){
        int n=isfinite(values[i])?snprintf(frame+used,sizeof(frame)-used,"%s%.6f",i?",":"",values[i]):snprintf(frame+used,sizeof(frame)-used,"%snan",i?",":"");
        if(n<0||size_t(n)>=sizeof(frame)-used)return;
        used+=size_t(n);
    }
    if(used+3>=sizeof(frame))return;
    frame[used++]='*';frame[used++]='/';frame[used++]='\n';
    if(!udp.beginPacket(computerAddress(uint8_t(selectedProfile)),localPort))return;
    const bool complete=udp.write(reinterpret_cast<const uint8_t*>(frame),used)==used;
    if(udp.endPacket()==1&&complete){have=true;lastSequence=p.sequence;lastUdpSendMs=now;forceUdpSend=false;}
}
