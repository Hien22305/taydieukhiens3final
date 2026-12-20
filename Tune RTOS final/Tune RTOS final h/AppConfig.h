#pragma once

#include <Arduino.h>

namespace AppConfig
{
    constexpr uint8_t ADC_AVERAGE_SAMPLES = 8;
    constexpr uint16_t ADC_SAMPLE_DELAY_US = 10;
    constexpr uint32_t RADIO_SEND_INTERVAL_MS = 5; // 200 Hz RC transmit target
    constexpr uint8_t RADIO_CHANNEL = 115; // 2515 MHz, outside 2.4 GHz Wi-Fi band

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
