#pragma once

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
