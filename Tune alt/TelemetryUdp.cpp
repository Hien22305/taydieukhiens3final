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

// ALT11 + marked PFD2/PGR2 height-health revision 5 + atomic AFD2.
// Fields 1..11 retain their order. Missing/stale values stay NaN.
void TelemetryUdp::update(RadioState& r){
    static_assert(RcProtocol::ALT_UDP_FIELD_COUNT==82,"ALT JSON requires 82 fields");
    constexpr uint8_t ALT_HEALTH_REVISION=5;
    ensureWifiConnected();const uint32_t now=millis();
    if(!isConnected()||!udpStarted||!r.altTuneValid||uint32_t(now-r.altTuneLocalMs)>=500||
       uint32_t(now-lastUdpSendMs)<UDP_SEND_INTERVAL_MS)return;
    static uint32_t lastCapture=0,lastFusionSequence=0,lastDiagCapture=0,lastHealthCapture=0,lastGpsCapture=0;
    static uint8_t lastAvailability=0;static bool haveSent=false;
    const auto& p=r.altTune;
    const auto& f=r.altitudeFusionDebug;
    const int32_t fusionDelta=int32_t(p.fcMs-f.captureMs);
    const bool fusion=r.altitudeFusionDebugValid&&
        uint32_t(now-r.altitudeFusionCaptureLocalMs)<RcProtocol::ALT_FUSION_DEBUG_FRESH_MS&&
        fusionDelta>=-500&&fusionDelta<=500;
    // Do not lose a completed fusion just because ALT11 has not changed yet.
    const bool newFusion=fusion&&f.sequence!=lastFusionSequence;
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
    // Reuse the existing PGR2 packet, not additional ACKs or protocol headers.
    // 38 last accepted BARO HEIGHT age (bias-only does not refresh),
    // 39 accepted range age, 40 sigma Z cm, 41 sigma Vz cm/s,
    // 42 height-invalid mask, 43 accepted ANY height age,
    // 44 original RC vertical command %, 45 health FC capture ms,
    // 46 health receive age ms, 47 existing world AccZ before LPF,
    // 48 height diagnostic available. All source ages are AT field 45 capture.
    // Revision check prevents old GPS ALT payloads being decoded as health.
    const auto& g=r.posFusionGps;
    const int32_t healthDelta=int32_t(p.fcMs-g.sampleMs);
    const bool health=r.posFusionGpsValid&&g.hAccCm==RcProtocol::ALT_GPS_DIAG_MARKER&&
        g.fixType==ALT_HEALTH_REVISION&&
        uint32_t(now-r.posFusionGpsLocalMs)<600&&healthDelta>=-500&&healthDelta<=500;
    RcProtocol::AltGpsVerticalSnapshot gps{};
    const bool gpsSnapshot=r.horizontalValid&&
        uint32_t(now-r.horizontalCaptureLocalMs)<800U&&RcProtocol::altitudeGpsVertical(r.horizontal,gps);
    const uint8_t availability=(diag?1:0)|(health?2:0)|(fusion?4:0)|(gpsSnapshot?8:0);
    // A new diagnostic/health packet must not wait for another ALT11 anchor.
    // Emit at the existing 20 ms limit; unchanged rows remain suppressed.
    if(haveSent&&p.fcMs==lastCapture&&!newFusion&&!forceUdpSend&&
       availability==lastAvailability&&(!diag||d.fcMs==lastDiagCapture)&&
       (!health||g.sampleMs==lastHealthCapture)&&(!gpsSnapshot||gps.fcMs==lastGpsCapture))return;
    if(health){
        if(g.sequence!=UINT32_MAX)values[37]=g.sequence;
        if(g.sAccCms10!=UINT16_MAX)values[38]=g.sAccCms10;
        const uint32_t packedSigma=uint32_t(g.positionCm[0]);
        const uint16_t sigmaZ=uint16_t(packedSigma),sigmaVz=uint16_t(packedSigma>>16);
        if(sigmaZ!=UINT16_MAX)values[39]=sigmaZ*.1;
        if(sigmaVz!=UINT16_MAX)values[40]=sigmaVz*.1;
        values[41]=g.satellites;
        if(g.positionCm[1]!=INT32_MIN)values[42]=g.positionCm[1];
        if(g.velocityCms10[0]!=INT16_MIN)values[43]=g.velocityCms10[0];
        values[44]=g.sampleMs;values[45]=uint32_t(now-r.posFusionGpsLocalMs);
        if(g.velocityCms10[1]!=INT16_MIN)values[46]=g.velocityCms10[1]*.1;
    }
    values[47]=health?1:0;
    // Fields 49..67 are ONE fusion event, not current-time controller states.
    if(fusion){
        for(unsigned i=0;i<3;++i){values[48+i]=f.before[i]*100.0;values[51+i]=f.after[i]*100.0;}
        for(unsigned i=0;i<2;++i)values[54+i]=f.delayedOutput[i]*100.0;
        for(unsigned i=0;i<3;++i){values[56+i]=f.gain[i];values[59+i]=f.variance[i];}
        if(f.predictionValid){values[62]=f.accelerationZ*100.0;values[63]=f.accelBiasZ*100.0;}
        values[64]=f.sampleUs;values[65]=f.coreUs;values[66]=f.sequence;
        // These existing event-specific fields must agree with the core/gains.
        // Their timestamp is now field 65, not the live PFD2 capture in field 35.
        values[13]=f.measurementM*100.0;values[14]=f.innovationM*100.0;
        values[17]=fmin(2.54,double(f.testRatio));values[18]=f.status;
        // Field 21 is the last PROCESSED baro age, including rejections.
        // Field 38 is the last ACCEPTED baro height age. Exact AFD2 event
        // alignment uses the new sample/core timestamps and sequence instead.
        values[28]=f.intervalMs;
    }
    // Fields 68..73 are the frozen motion/source snapshot assembled within
    // 60 ms after this fusion event capture, not the delayed core epoch.
    if(fusion){
        if(f.rollCd!=INT16_MIN)values[67]=f.rollCd*.01;
        if(f.pitchCd!=INT16_MIN)values[68]=f.pitchCd*.01;
        if(f.yawRateDps10!=INT16_MIN)values[69]=f.yawRateDps10*.1;
        if(f.horizontalSpeedCms!=UINT16_MAX)values[70]=f.horizontalSpeedCms*.01;
        values[71]=f.posState;values[72]=f.zSourceFlags;
    }
    // Fields 74..76 share field 66's delayed core epoch and field 67's event.
    // A missing/legacy extension stays NaN, never a false zero-height estimate.
    if(fusion){
        float z,vz;uint32_t ageMs;
        if(RcProtocol::altitudeImuPrediction(f,z,vz,ageMs)){
            values[73]=z*100.0;values[74]=vz*100.0;values[75]=ageMs*.001;
        }
    }
    // 77..82: GPS Z cm, climb-positive Vz cm/s, FC NAV-PVT receive ms,
    // validity flags, vAcc cm, sAcc cm/s. This is an independent GPS epoch,
    // NOT field 65/66's delayed barometer fusion event. Never hold stale Z/Vz.
    if(gpsSnapshot){
        uint16_t flags=gps.flags;
        const uint64_t sourceAge=uint64_t(uint32_t(gps.fcMs-gps.sampleMs))+
            uint32_t(now-r.horizontalCaptureLocalMs);
        if(sourceAge>=RcProtocol::ALT_GPS_SAMPLE_FRESH_MS)
            flags&=uint16_t(~(RcProtocol::ALT_GPS_FRESH|RcProtocol::ALT_GPS_Z_VALID|RcProtocol::ALT_GPS_VZ_VALID));
        if((flags&(RcProtocol::ALT_GPS_FRESH|RcProtocol::ALT_GPS_Z_VALID))==
            (RcProtocol::ALT_GPS_FRESH|RcProtocol::ALT_GPS_Z_VALID))values[76]=gps.zM*100.0;
        if((flags&(RcProtocol::ALT_GPS_FRESH|RcProtocol::ALT_GPS_VZ_VALID))==
            (RcProtocol::ALT_GPS_FRESH|RcProtocol::ALT_GPS_VZ_VALID))values[77]=gps.vzMps*100.0;
        if(flags&RcProtocol::ALT_GPS_COMPLETE)values[78]=gps.sampleMs;
        values[79]=flags;
        if(flags&RcProtocol::ALT_GPS_ACCURACY){values[80]=gps.vAccMm*.1;values[81]=gps.sAccMmS*.1;}
    }
    char frame[1400];size_t used=2;frame[0]='/';frame[1]='*';
    for(uint8_t i=0;i<RcProtocol::ALT_UDP_FIELD_COUNT;++i){
        const int digits=(i==76||i==77)?3:(i==80||i==81)?1:(i==73||i==74)?3:i==75?1:(i>=67&&i<=70)?2:(fusion&&(i==13||i==14))?3:(i>=56&&i<=61)?8:((i>=48&&i<=55)||(i>=62&&i<=63))?3:
            i==17?2:((i<18||i==39||i==40||i==46)?1:0);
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
    if(complete&&sent==1){haveSent=true;lastCapture=p.fcMs;lastFusionSequence=fusion?f.sequence:0;
        lastDiagCapture=diag?d.fcMs:0;lastHealthCapture=health?g.sampleMs:0;lastGpsCapture=gpsSnapshot?gps.fcMs:0;
        lastAvailability=availability;forceUdpSend=false;lastUdpSendMs=now;}
}
