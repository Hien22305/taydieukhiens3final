#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "TelemetryUdp.h"
#include "TelemetryNetworkConfig.h"
#include <math.h>
#include <Preferences.h>
#include <string.h>
#include <stdio.h>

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


namespace {
    constexpr uint8_t RAW_UDP_COLUMNS=45;
    uint32_t rawUdpSequence=0,rawUdpFailures=0,rawHeartbeatMs=0;
    bool rawHaveOrigin=false;
    uint32_t rawOriginSession=0;
    double rawOriginLat=0,rawOriginLon=0;

    void sendGpsRaw(RadioState& r,uint32_t now) {
        const bool have=r.rawGpsCount!=0;
        if(!have&&!forceUdpSend&&uint32_t(now-rawHeartbeatMs)<1000U)return;
        const RadioState::RawGpsRecord* record=have?&r.rawGpsQueue[r.rawGpsHead]:nullptr;
        double v[RAW_UDP_COLUMNS];for(auto& x:v)x=NAN;
        v[0]=have?1:0;v[1]=double(rawUdpSequence+1U);
        if(record){
            const auto& g=record->data;
            v[2]=g.session;v[3]=g.captureSequence;v[4]=g.gpsSequence;
            v[5]=g.epochMs;v[6]=g.receivedMs;v[7]=g.receivedUs;
            // Preserve integer NAV-PVT precision and bad-fix observations.
            // Validity is separate; zero accuracy never means perfect accuracy.
            v[8]=g.latE7*1e-7;v[9]=g.lonE7*1e-7;v[10]=g.altitudeMslMm*.001;
            if(!rawHaveOrigin||rawOriginSession!=g.session){rawHaveOrigin=false;rawOriginSession=g.session;}
            if((g.validity&RcProtocol::RAW_POSITION)&&g.fixType>=3){
                if(!rawHaveOrigin){rawOriginLat=v[8];rawOriginLon=v[9];rawHaveOrigin=true;}
                const double rad=3.14159265358979323846/180.0;
                double dl=v[9]-rawOriginLon;if(dl>180)dl-=360;else if(dl< -180)dl+=360;
                v[11]=(v[8]-rawOriginLat)*rad*6378137.0;
                v[12]=dl*rad*6378137.0*cos(rawOriginLat*rad);
            }
            v[13]=g.velNorthMmS*.001;v[14]=g.velEastMmS*.001;v[15]=g.velDownMmS*.001;
            v[16]=g.speedMmS*.001;v[17]=g.courseE5*.00001;
            v[18]=g.hAccMm*.001;v[19]=g.vAccMm*.001;v[20]=g.sAccMmS*.001;
            v[21]=(g.validity&RcProtocol::RAW_HDOP)?g.hdop100*.01:NAN;
            v[22]=(g.validity&RcProtocol::RAW_PDOP)?g.pdop100*.01:NAN;
            v[23]=g.fixType;v[24]=g.satellites;v[25]=g.validity;v[26]=g.protocol;v[27]=g.intervalMs;
            v[28]=g.checksumErrors;v[29]=g.uartBytes;v[30]=g.queueDropped;v[31]=g.queueDepth;v[32]=g.queuePeak;
            v[33]=record->assemblyMs;v[34]=uint32_t(now-record->receivedMs);
        }
        v[35]=r.rawGpsCompleted;v[36]=r.rawGpsGaps;v[37]=r.rawGpsIncomplete;
        v[38]=r.rawGpsMalformed;v[39]=r.rawGpsDuplicates;v[40]=r.rawGpsQueueDropped;
        v[41]=rawUdpFailures;v[42]=r.rawGpsCount;
        v[43]=r.rawGpsSeen?double(uint32_t(now-r.rawGpsReceivedMs)):NAN;
        v[44]=r.linkQualityPercent;
        char frame[1200];size_t used=0;
        frame[used++]='/';frame[used++]='*';
        for(uint8_t i=0;i<RAW_UDP_COLUMNS;++i){
            const bool fractional=(i>=8&&i<=22);
            const uint8_t precision=(i==8||i==9)?7:(i==17?5:(fractional?4:0));
            const int n=isfinite(v[i])?snprintf(frame+used,sizeof(frame)-used,"%s%.*f",i?",":"",int(precision),v[i]):
                snprintf(frame+used,sizeof(frame)-used,"%snan",i?",":"");
            if(n<0||size_t(n)>=sizeof(frame)-used){++rawUdpFailures;return;}
            used+=size_t(n);
        }
        if(used+4>=sizeof(frame)){++rawUdpFailures;return;}
        frame[used++]='*';frame[used++]='/';frame[used++]='\n';frame[used]=0;
        // One short datagram per complete epoch. No delays, flushes or waiting
        // for PC acknowledgement; successful local send does not prove PC receipt.
        lastUdpSendMs=now;rawHeartbeatMs=now;
        if(!udp.beginPacket(TelemetryUdp::computerAddress(uint8_t(selectedProfile)),localPort)){
            ++rawUdpFailures;return;
        }
        const size_t written=udp.write(reinterpret_cast<const uint8_t*>(frame),used);
        const int result=udp.endPacket();
        if(result!=1||written!=used){++rawUdpFailures;return;}
        ++rawUdpSequence;forceUdpSend=false;
        if(have){r.rawGpsHead=(r.rawGpsHead+1)%RadioState::RAW_GPS_QUEUE_SIZE;--r.rawGpsCount;}
    }
}

void TelemetryUdp::update(RadioState& r){
    ensureWifiConnected();const uint32_t now=millis();
    if(!isConnected()||!udpStarted||uint32_t(now-lastUdpSendMs)<UDP_SEND_INTERVAL_MS)return;
    if(RcProtocol::GPS_RAW_TUNE_ENABLED){sendGpsRaw(r,now);return;}
    using namespace RcProtocol;
    const bool fast=r.posFusionFastValid&&uint32_t(now-r.posFusionFastLocalMs)<400;
    const bool gps=r.posFusionGpsValid&&uint32_t(now-r.posFusionGpsLocalMs)<1600;
    const bool diag=r.posFusionDiagValid&&uint32_t(now-r.posFusionDiagLocalMs)<3500;
    const bool applied=r.posFusionAppliedValid&&uint32_t(now-r.posFusionAppliedLocalMs)<5000;
    const auto& f=r.posFusionFast;const auto& g=r.posFusionGps;const auto& d=r.posFusionDiag;const auto& t=r.posFusionApplied;
    static bool sent=false;static uint32_t lastFast=0,lastGps=0,lastDiag=0,lastRevision=0,lastHeartbeat=0;
    static uint8_t lastValid=0;
    const uint8_t valid=(fast?1:0)|(gps?2:0)|(diag?4:0)|(applied?8:0);
    if(!forceUdpSend&&sent&&valid==lastValid&&(!fast||f.fcMs==lastFast)&&(!gps||g.sequence==lastGps)&&
       (!diag||d.fcMs==lastDiag)&&(!applied||t.revision==lastRevision)&&uint32_t(now-lastHeartbeat)<1000)return;
    if(!udp.beginPacket(computerAddress(static_cast<uint8_t>(selectedProfile)),localPort))return;
    bool first=true;
    const auto out=[&](double v,uint8_t precision=3){if(!first)udp.print(',');first=false;
        if(isfinite(v))udp.print(v,precision);else udp.print("nan");};
    const auto i16=[](int16_t x,double scale)->double{return x==INT16_MIN?NAN:x*scale;};
    const auto i8=[](int8_t x,double scale)->double{return x==INT8_MIN?NAN:x*scale;};
    const auto u8=[](uint8_t x,double scale)->double{return x==255?NAN:x*scale;};
    const auto u16=[](uint16_t x,double scale)->double{return x==UINT16_MAX?NAN:x*scale;};
    const auto i32=[](int32_t x,double scale)->double{return x==INT32_MIN?NAN:x*scale;};
    udp.print("/*");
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
    out(diag?u16(d.headingAgeMs,1):NAN,0);out(diag?double(d.flowBlendPercent):NAN,0); // 35..50
    out(fast?double(f.session):NAN,0);out(fast?double(uint32_t(now-r.posFusionFastLocalMs)):NAN,0);
    out(gps?double(uint32_t(now-r.posFusionGpsLocalMs)):NAN,0);
    out(diag?double(uint32_t(now-r.posFusionDiagLocalMs)):NAN,0);
    out(diag?double(d.maxUpdateUs):NAN,0);out(diag?double(d.dropped):NAN,0);
    out(applied?t.Kp_Pos_XY:NAN,5);out(applied?t.Kp_Vel_XY:NAN,5);out(applied?t.Kp_Pilot_Vel_XY:NAN,5);
    out(applied?t.Ki_Vel_XY:NAN,5);out(applied?t.Kd_Vel_XY:NAN,5);out(applied?t.K_BRAKE_XY:NAN,5);
    out(applied?double(t.revision):NAN,0);out(applied?double(uint32_t(now-r.posFusionAppliedLocalMs)):NAN,0);
    for(auto v:f.pilotVelocityCms)out(fast?i8(v,.01):NAN);
    out(gps?double(g.accepted):NAN,0);out(diag?double(d.flowAcquireCount):NAN,0); // 51..68
    udp.println("*/");
    if(udp.endPacket()==1){forceUdpSend=false;lastUdpSendMs=lastHeartbeat=now;sent=true;lastValid=valid;
        lastFast=fast?f.fcMs:0;lastGps=gps?g.sequence:0;lastDiag=diag?d.fcMs:0;lastRevision=applied?t.revision:0;}
}
