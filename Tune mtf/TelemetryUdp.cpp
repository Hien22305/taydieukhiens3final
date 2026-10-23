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

namespace {
    bool haveSentDebugSnapshot=false;
    uint16_t lastSentDebugSnapshotId=0;
    uint32_t lastSentDebugCaptureMs=0,lastSentDebugFlowSequence=0;
}
void TelemetryUdp::update(RadioState& r)
{
    ensureWifiConnected();
    const uint32_t now = millis();
    if (!isConnected() || !udpStarted || uint32_t(now - lastUdpSendMs) < UDP_SEND_INTERVAL_MS) return;
    using namespace RcProtocol;
    // Log each complete immutable snapshot once, rather than 50 repeated or
    // all-NaN rows per second while waiting for the next seven-part transfer.
    // Availability is deliberately separate from the 300 ms Fresh flag.
    if (!TelemetryStatus::positionDebugAvailable(r,now)) return;
    const auto& d=r.positionDebugTelemetry;
    if (haveSentDebugSnapshot && r.positionDebugSnapshotId==lastSentDebugSnapshotId &&
        d.capturedMs==lastSentDebugCaptureMs && d.flowSequence==lastSentDebugFlowSequence)
        return;
    if (!udp.beginPacket(computerAddress(uint8_t(selectedProfile)), localPort)) return;
    lastUdpSendMs = now;
    const bool ui=TelemetryStatus::uiFresh(r,now);
    const bool tune=true, debug=true;
    const bool debugFresh=TelemetryStatus::positionDebugFresh(r,now);
    const auto& p=d.tune;
    bool first=true;
    const auto out=[&](double value,uint8_t digits=3) {
        if (!first) udp.print(',');
        first=false;
        if (!isfinite(value)) udp.print("nan");else udp.print(value,digits);
    };
    const auto pos16=[&](int16_t v,double scale,uint8_t digits=1) {
        out(tune && v!=POS_INVALID_I16 ? v*scale : NAN,digits);
    };
    const auto pos8=[&](int8_t v,double scale,uint8_t digits=1) {
        out(tune && v!=POS_INVALID_I8 ? v*scale : NAN,digits);
    };
    const auto debug16=[&](int16_t value,double scale) -> double {
        return debug && value!=POS_INVALID_I16 ? value*scale : NAN;
    };
    const auto debugNumber=[&](double value) -> double { return debug ? value : NAN; };
    const auto debugFlag=[&](uint16_t mask) -> double {
        return debug ? ((d.flags & mask) ? 1 : 0) : NAN;
    };
    const auto debugAgeValue=[&](uint16_t age) -> double {
        return debug && age!=65535U ? double(age) : NAN;
    };
    udp.print("/*");
    // 1..19 exactly match drone_position_hold_position_v7.
    pos16(p.heightCm10,0.1);                                             // 1 cm MTF
    pos16(p.rawFlowXAt1mCms10,0.1);pos16(p.rawFlowYAt1mCms10,0.1);         // 2..3
    // Complete debug rows retain 0.1 cm/s measurement resolution and do not
    // silently clip the sensor measurement to int8's 127 cm/s range.
    if (debug) {
        out(debug16(d.measuredVXCms10,0.1),1);out(debug16(d.measuredVYCms10,0.1),1);
    } else { pos8(p.mtfVelocityXCms,1);pos8(p.mtfVelocityYCms,1); }                  // 4..5
    pos16(p.velocityXCms10,0.1);pos16(p.velocityYCms10,0.1);               // 6..7
    pos16(p.positionXCm10,0.1);pos16(p.positionYCm10,0.1);                 // 8..9
    pos16(p.targetPositionXCm10,0.1);pos16(p.targetPositionYCm10,0.1);     // 10..11
    pos8(p.targetVelocityXCms,1);pos8(p.targetVelocityYCms,1);            // 12..13
    pos8(p.commandedPitchDeg05,0.5,2);pos8(p.commandedRollDeg05,0.5,2);   // 14..15
    pos8(p.actualPitchDeg05,0.5,2);pos8(p.actualRollDeg05,0.5,2);          // 16..17
    out(tune ? p.flowQuality : NAN,0);out(tune ? p.sequence : NAN,0);    // 18..19
    // 20..80 POS estimator/control debug. No GPS/MAG fields in this profile.
    out(debug16(d.flowHeightCm10,0.1),1); // 20: Flow Height Used
    out(debug16(d.verticalVelocityCms10,0.1),1); // 21: Vertical Velocity
    out(debug16(d.targetSmoothVXCms10,0.1),1); // 22: Smoothed Target X
    out(debug16(d.targetSmoothVYCms10,0.1),1); // 23: Smoothed Target Y
    out(debug16(d.imuAccXCms2,1),0); // 24: IMU Acc X Before Bias
    out(debug16(d.imuAccYCms2,1),0); // 25: IMU Acc Y Before Bias
    out(debug16(d.biasXCms2,1),0); // 26: Accel Bias X Before Fusion
    out(debug16(d.biasYCms2,1),0); // 27: Accel Bias Y Before Fusion
    out(debug16(d.predictedVXCms10,0.1),1); // 28: Predicted Velocity X
    out(debug16(d.predictedVYCms10,0.1),1); // 29: Predicted Velocity Y
    out(debug16(d.innovationXCms10,0.1),1); // 30: Innovation X
    out(debug16(d.innovationYCms10,0.1),1); // 31: Innovation Y
    out(debugNumber(d.measurementVariance),3); // 32: Measurement R
    out(debugNumber(d.innovationVarianceX),3); // 33: Innovation Variance X
    out(debugNumber(d.innovationVarianceY),3); // 34: Innovation Variance Y
    out(debug16(d.deltaVXCms10,0.1),1); // 35: Velocity Correction X
    out(debug16(d.deltaVYCms10,0.1),1); // 36: Velocity Correction Y
    out(debug16(d.deltaPositionXCm10,0.1),1); // 37: Position Correction X
    out(debug16(d.deltaPositionYCm10,0.1),1); // 38: Position Correction Y
    out(debug16(d.gyroCompXAt1mCms10,0.1),1); // 39: Gyro Compensation X at 1m
    out(debug16(d.gyroCompYAt1mCms10,0.1),1); // 40: Gyro Compensation Y at 1m
    out(debug16(d.gyroRollDps10,0.1),1); // 41: Gyro Roll
    out(debug16(d.gyroPitchDps10,0.1),1); // 42: Gyro Pitch
    out(debug16(d.gyroYawDps10,0.1),1); // 43: Gyro Yaw
    out(debugNumber(d.phase),0); // 44: POS Phase
    out(debugNumber(d.fusionStatus),0); // 45: Fusion Status
    out(debugFlag(PDBG_ACCEPT_X),0); // 46: Fusion Accepted X
    out(debugFlag(PDBG_ACCEPT_Y),0); // 47: Fusion Accepted Y
    out(debugFlag(PDBG_REQUESTED),0); // 48: POS Requested
    out(debugFlag(PDBG_ACTIVE),0); // 49: POS Active
    out(debugFlag(PDBG_ESTIMATE),0); // 50: Estimator Ready
    out(debugFlag(PDBG_LASER_HEALTHY),0); // 51: Laser Healthy
    out(debugNumber(d.rangeQuality),0); // 52: Range Quality
    out(debugAgeValue(d.flowAgeMs),0); // 53: Flow Age at Capture
    out(debugAgeValue(d.rangeAgeMs),0); // 54: Range Age at Capture
    out(debugAgeValue(d.fusionAgeMs),0); // 55: Last Fusion Age at Capture
    out(debugNumber(d.flowSequence),0); // 56: Flow Sample Sequence
    out(debugNumber(d.capturedMs),0); // 57: FC Capture Time
    out(debugNumber(d.flowSampleUs),0); // 58: Flow Sample Time
    out(debugNumber(d.imuSampleUs),0); // 59: IMU Sample Time
    out(debugNumber(d.processUs),0); // 60: Flow Process Time
    out(debugNumber(r.positionDebugSnapshotId),0); // 61: Debug Snapshot ID
    out(debug ? double(TelemetryStatus::positionDebugAge(r,now)) : NAN,0); // 62: Debug Source Age
    out(debugFresh ? 1 : 0,0); // 63: Debug Fresh (late log rows remain explicitly stale)
    out(debugFlag(PDBG_IMU_VALID),0); // 64: IMU Valid
    out(debugFlag(PDBG_ALT_VALID),0); // 65: Altitude Valid
    out(debugFlag(PDBG_ARMED),0); // 66: Armed
    out(debugFlag(PDBG_TUNING_RECEIVED),0); // 67: Tuning Received
    out(debugNumber(d.tuningRevision),0); // 68: Tuning Revision
    out(debugNumber(d.kpPos),5); // 69: Actual Kp Pos
    out(debugNumber(d.kpVel),5); // 70: Actual Kp Vel
    out(debugNumber(d.kpPilot),5); // 71: Actual Kp Pilot
    out(debugNumber(d.kiVel),5); // 72: Actual Ki Vel
    out(debugNumber(d.kdVel),5); // 73: Actual Kd Vel
    out(debugNumber(d.brake),5); // 74: Actual Brake
    out(debugNumber(d.flags),0); // 75: Debug Flags
    out(ui ? 1 : 0,0); // 76: UI Fresh
    out(TelemetryStatus::imuFresh(r,now) ? 1 : 0,0); // 77: IMU Telemetry Fresh
    out(double(now),0); // 78: Controller Time
    out(debugFlag(PDBG_HAS_FLOW),0); // 79: Processed Flow Sample
    out(debugFlag(PDBG_ATTEMPTED),0); // 80: Fusion Attempted
    udp.println("*/");
    if (udp.endPacket()==1) {
        haveSentDebugSnapshot=true;
        lastSentDebugSnapshotId=r.positionDebugSnapshotId;
        lastSentDebugCaptureMs=d.capturedMs;
        lastSentDebugFlowSequence=d.flowSequence;
    }
}
