#pragma once

#include <stdint.h>

namespace TelemetryNetworkConfig
{
    struct NetworkProfile
    {
        const char* ssid;
        const char* password;
    };

    // Saved profiles only. No profile is selected automatically at boot.
    static const NetworkProfile networks[] = {
        {"Trung 2.4G", "trung1234"},
        {"Hihi", "hien22055"},
        {"Dinh Hien", "dinhhien"},
        {"DINH HIEN", "dinhhien"}
    };
    constexpr uint8_t NETWORK_COUNT = sizeof(networks) / sizeof(networks[0]);
}
