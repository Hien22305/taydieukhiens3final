#pragma once
#include <stdint.h>

// --- AppConfig.h ---

#include <Arduino.h>

namespace AppConfig
{
    constexpr uint8_t ADC_AVERAGE_SAMPLES = 8;
    constexpr uint16_t ADC_SAMPLE_DELAY_US = 10;
    constexpr uint32_t RADIO_SEND_INTERVAL_MS = 5; // 200 Hz RC transmit target
    // Channel 76 (2476 MHz): inside 2.4 GHz PA+LNA/antenna resonance, above Wi-Fi Ch 11.
    constexpr uint8_t RADIO_CHANNEL = 76;

    // Pipe addresses are shared in RcProtocol.h.

    constexpr int16_t MAX_VERTICAL_VELOCITY_CMS = 200;
    constexpr int16_t MAX_ROLL_ANGLE_CD = 1500;
    constexpr int16_t MAX_PITCH_ANGLE_CD = 1500;
    constexpr int16_t MAX_YAW_RATE_DPS10 = 1200;

    constexpr int8_t VERTICAL_VELOCITY_DIRECTION = 1;
    constexpr int8_t ROLL_DIRECTION = 1;
    constexpr int8_t PITCH_DIRECTION = 1;
    constexpr int8_t YAW_DIRECTION = 1;

    constexpr uint32_t DEBUG_INTERVAL_MS = 500;
}

// --- Pins.h ---

#include <Arduino.h>

namespace Pins
{
    constexpr uint8_t GIMBAL1_X = 5;
    constexpr uint8_t GIMBAL1_Y = 4;

    constexpr uint8_t GIMBAL2_X = 1;
    constexpr uint8_t GIMBAL2_Y = 2;

    constexpr uint8_t NRF_CE   = 14;
    constexpr uint8_t NRF_CSN  = 15;
    constexpr uint8_t NRF_SCK  = 18;
    constexpr uint8_t NRF_MOSI = 17;
    constexpr uint8_t NRF_MISO = 16;

    constexpr uint8_t TFT_CS   = 10;
    constexpr uint8_t TFT_RST  = 7;
    constexpr uint8_t TFT_DC   = 8;
    constexpr uint8_t TFT_MOSI = 11;
    constexpr uint8_t TFT_SCK  = 12;
    constexpr uint8_t TFT_MISO = 13;

    constexpr uint8_t TOUCH_CS = 6;
    constexpr uint8_t BATTERY_ADC = 3;

    constexpr uint8_t BUTTON_ARM  = 39;
    constexpr uint8_t BUTTON_MODE = 40;
}

// --- TelemetryNetworkConfig.h ---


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
