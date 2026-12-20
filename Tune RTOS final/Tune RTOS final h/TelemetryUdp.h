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

    // Reset to OFF, without attempting any network. main.cpp stays unchanged.
    void begin();
    bool turnOff();
    void update(RadioState& radio);

    // Request only; connection progress is handled by update(), without a wait loop.
    // Selection lives in RAM and is forgotten on reset/power-off.
    // Selecting an offline profile again restarts the pending attempt.
    bool connectNetwork(uint8_t index);
    uint8_t networkCount();
    const char* networkName(uint8_t index);
    const char* computerAddress(uint8_t index);
    enum class ComputerAddressResult : uint8_t
    {
        Saved,
        Unchanged,
        InvalidNetwork,
        InvalidAddress,
        StorageError
    };
    // Save only the PC destination for this profile, never the Wi-Fi selection.
    ComputerAddressResult saveComputerAddress(uint8_t index, const char* address);
    int8_t selectedNetwork(); // -1 means no selection this boot
    WifiState wifiState();
    bool isConnected();
    String localAddress();
    uint32_t connectionGeneration(); // changes after each successful (re)connection
}
