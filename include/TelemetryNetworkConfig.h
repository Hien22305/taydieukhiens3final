#pragma once

#include <stdint.h>

namespace TelemetryNetworkConfig
{
    struct NetworkProfile
    {
        const char* ssid;
        const char* password;
        const char* computerIp;
    };

    // Saved profiles only. No profile is selected automatically at boot.
    // Keep the computer IP paired with its own Wi-Fi network.
    static const NetworkProfile networks[] = {
        {"Trung 2.4G", "trung1234", "192.168.1.6"},
        {"Hihi", "hien22055", "172.20.10.7"},
        {"Dinh Hien", "dinhhien", "192.168.60.103"},
        {"DINH HIEN", "dinhhien", "192.168.1.3"}
    };
    constexpr uint8_t NETWORK_COUNT = sizeof(networks) / sizeof(networks[0]);
    constexpr uint16_t UDP_PORT = 8080;
}
