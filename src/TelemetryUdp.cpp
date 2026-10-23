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


// ALT11 + marked PFD2 extension; no changes to the RC radio decoder.
// Fields 1..11 retain their order. Missing/stale values stay NaN.
void TelemetryUdp::update(RadioState& r){
    ensureWifiConnected();const uint32_t now=millis();
    if(!isConnected()||!udpStarted||!r.altTuneValid||uint32_t(now-r.altTuneLocalMs)>=500||
       uint32_t(now-lastUdpSendMs)<UDP_SEND_INTERVAL_MS)return;
    static uint32_t lastCapture=0;static bool haveSent=false;
    const auto& p=r.altTune;
    if(haveSent&&p.fcMs==lastCapture&&!forceUdpSend)return;
    const auto& d=r.posFusionDiag;
    const int32_t captureDelta=int32_t(p.fcMs-d.fcMs);
    const bool diag=r.posFusionDiagValid&&d.flowBlendPercent==0xA8&&
        uint32_t(now-r.posFusionDiagLocalMs)<350&&captureDelta>=-500&&captureDelta<=500;
    double values[RcProtocol::ALT_UDP_FIELD_COUNT];for(double& v:values)v=NAN;
    const double scales[11]={.1,.1,.1,.1,.1,1,1,1,.1,.1,.1};
    for(uint8_t i=0;i<11;++i)
        if(p.values[i]!=INT16_MIN)values[i]=p.values[i]*scales[i];
    if(diag){
        if(d.accelBiasCms2[0]!=INT16_MIN)values[11]=d.accelBiasCms2[0]*.1;
        if(d.accelBiasCms2[1]!=INT16_MIN)values[12]=d.accelBiasCms2[1]*.1;
        if(d.imuAccelCms2[0]!=INT16_MIN)values[13]=d.imuAccelCms2[0]*.1;
        if(d.imuAccelCms2[1]!=INT16_MIN)values[14]=d.imuAccelCms2[1]*.1;
        // Explicit signed decoding of the legacy uint16 slots (0x8000 = missing).
        if(d.trackingPositionCm!=0x8000)values[15]=
            (d.trackingPositionCm<0x8000?int32_t(d.trackingPositionCm):int32_t(d.trackingPositionCm)-65536)*.1;
        if(d.trackingVelocityCms!=0x8000)values[16]=
            (d.trackingVelocityCms<0x8000?int32_t(d.trackingVelocityCms):int32_t(d.trackingVelocityCms)-65536)*.1;
        if(d.gpsPosRatio100!=255)values[17]=d.gpsPosRatio100*.01;
        if(d.gpsVelRatio100!=255)values[18]=d.gpsVelRatio100;
        values[19]=d.flowAcquireCount;
        if(d.headingAgeMs!=UINT16_MAX)values[20]=d.headingAgeMs;
        if(d.dropped!=UINT16_MAX)values[21]=d.dropped;
        values[22]=(d.flowRatio100&1)?1:0;
        values[23]=(d.flowRatio100&2)?1:0;
        values[24]=(d.flowRatio100&4)?1:0;
        values[25]=(d.flowRatio100&8)?1:0;
        values[26]=(d.flowRatio100&16)?1:0;
        values[27]=d.positionSigmaDm;values[28]=d.maxUpdateUs;
        values[34]=d.fcMs;values[35]=uint32_t(now-r.posFusionDiagLocalMs);
    }
    values[29]=(p.flags&1)?1:0;values[30]=(p.flags&2)?1:0;
    values[31]=(p.flags&4)?1:0;values[32]=(p.flags&8)?1:0;
    values[33]=p.fcMs;values[36]=diag?1:0;
    // Append fields 38..48; keep legacy fields 1..37 byte-for-byte in order.
    // 38 GPS MSL cm, 39 GPS Vz cm/s, 40 vAcc cm, 41 sAcc cm/s,
    // 42 accepted mask, 43 Z accepted, 44 Vz accepted, 45 GPS sequence,
    // 46 epoch age ms (includes RC receive age), 47 world AccZ before LPF cm/s2,
    // 48 GPS diagnostic available. No GPS datum is invented here.
    const auto& g=r.posFusionGps;
    const int32_t gpsDelta=int32_t(p.fcMs-g.sampleMs);
    const bool gpsDiag=r.posFusionGpsValid&&g.hAccCm==RcProtocol::ALT_GPS_DIAG_MARKER&&
        uint32_t(now-r.posFusionGpsLocalMs)<600&&gpsDelta>=-500&&gpsDelta<=500;
    if(gpsDiag){
        if(g.positionCm[0]!=INT32_MIN)values[37]=g.positionCm[0];
        if(g.velocityCms10[0]!=INT16_MIN)values[38]=g.velocityCms10[0]*.1;
        if(g.positionCm[1]!=INT32_MIN)values[39]=g.positionCm[1];
        if(g.sAccCms10!=UINT16_MAX)values[40]=g.sAccCms10*.1;
        values[41]=g.accepted;values[42]=(g.accepted&1)?1:0;values[43]=(g.accepted&2)?1:0;
        values[44]=g.sequence;values[45]=uint32_t(now-r.posFusionGpsLocalMs);
        if(g.velocityCms10[1]!=INT16_MIN)values[46]=g.velocityCms10[1]*.1;
    }
    values[47]=gpsDiag?1:0;
    char frame[1400];size_t used=2;frame[0]='/';frame[1]='*';
    for(uint8_t i=0;i<RcProtocol::ALT_UDP_FIELD_COUNT;++i){
        const int digits=i==17?2:((i<18||i==38||i==40||i==46)?1:0);
        const int n=isfinite(values[i])?
            snprintf(frame+used,sizeof(frame)-used,"%s%.*f",i?",":"",digits,values[i]):
            snprintf(frame+used,sizeof(frame)-used,"%snan",i?",":"");
        if(n<0||size_t(n)>=sizeof(frame)-used)return;
        used+=size_t(n);
    }
    if(used+4>sizeof(frame))return;
    frame[used++]='*';frame[used++]='/';frame[used++]='\n';
    if(!udp.beginPacket(computerAddress(uint8_t(selectedProfile)),localPort))return;
    const bool complete=udp.write(reinterpret_cast<const uint8_t*>(frame),used)==used;
    const int sent=udp.endPacket();
    if(complete&&sent==1){haveSent=true;lastCapture=p.fcMs;forceUdpSend=false;lastUdpSendMs=now;}
}
