#pragma once

#include "ControllerState.h"

namespace TelemetryUdp
{
    enum class WifiState : uint8_t
    {
        Off,
        Connecting,
        Connected,
        Failed,
        Reconnecting
    };

    // Reset to OFF without attempting any network.
    void begin();
    bool turnOff();
    void update(bool allowed);

    // Request only; connection progress is handled by update(), without a wait loop.
    // Selection lives in RAM and is forgotten on reset/power-off.
    // Selecting an offline profile again restarts the pending attempt.
    bool connectNetwork(uint8_t index);
    uint8_t networkCount();
    const char* networkName(uint8_t index);
    int8_t selectedNetwork(); // -1 means no selection this boot
    WifiState wifiState();
    bool isConnected();
    String localAddress();
    uint32_t connectionGeneration(); // changes after each successful (re)connection
}
