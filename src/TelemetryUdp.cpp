#include <Arduino.h>
#include <WiFi.h>

#include "TelemetryUdp.h"
#include "TelemetryNetworkConfig.h"
#include <atomic>

namespace
{
    using TelemetryUdp::WifiState;
    constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
    constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 5000;
    constexpr uint32_t WIFI_DRIVER_TRANSITION_TIMEOUT_MS = 2000;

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
    uint32_t attemptStartedMs = 0;
    uint32_t retryStartedMs = 0;
    uint32_t connectionSerial = 0;

    bool stationConnected()
    {
        // Do not accept a previous profile's stale connection during a switch.
        return selectedProfile >= 0 && WiFi.status() == WL_CONNECTED &&
            WiFi.SSID() == TelemetryNetworkConfig::networks[selectedProfile].ssid &&
            static_cast<uint32_t>(WiFi.localIP()) != 0;
    }

    void failWifiConnection()
    {
        wifiPhase = WifiPhase::Idle;
        connectionState = WifiState::Failed;
        // Best-effort cancellation. The next attempt checks mode(OFF) again.
        WiFi.mode(WIFI_OFF);
        retryStartedMs = millis();
    }

    void beginWifiConnection()
    {
        connectionState = connectedBefore ? WifiState::Reconnecting : WifiState::Connecting;
        wifiPhase = WifiPhase::Stopping;
        phaseStartedMs = millis();
        // STA_STOP clears the previous attempt's asynchronous status. Do not
        // start a new station until that event has been processed by Arduino.
        if (!WiFi.mode(WIFI_OFF)) failWifiConnection();
    }

    void ensureWifiConnected()
    {
        // No WiFi.begin() or retries before a touchscreen selection.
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
            // Keep enough range for 1 wall while reducing near-field RF and 3.3V peak spikes.
            WiFi.setTxPower(WIFI_POWER_13dBm);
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
            }
            return;
        }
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
    selectedProfile = -1;
    connectionState = WifiState::Off;
    wifiPhase = WifiPhase::Idle;
    phaseStartedMs = 0;
    connectedBefore = false;
    connectionSerial = 0;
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
}

bool TelemetryUdp::turnOff()
{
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

void TelemetryUdp::update(bool allowed)
{
    if (!allowed) {
        if (selectedProfile >= 0 || connectionState != WifiState::Off) turnOff();
        return;
    }
    ensureWifiConnected();
}
