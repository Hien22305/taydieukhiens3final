#pragma once

#include <Arduino.h>

namespace RadioLink
{
    struct Telemetry
    {
        bool valid = false;

        uint32_t timestampUs = 0;
        uint32_t sequence = 0;

        uint16_t mtfDistanceMm = 0;
        float mtfHeightCm = 0.0f;

        int32_t flowXAt1m = 0;
        int32_t flowYAt1m = 0;

        uint8_t flowQuality = 0;

        uint16_t flowAge100us = 65535U;
        float flowAgeMs = 6553.5f;
        uint32_t flowTimestampUs = 0;

        uint16_t imuAge100us = 65535U;
        float imuAgeMs = 6553.5f;
        uint32_t imuTimestampUs = 0;

        float gyroRollDps = 0.0f;
        float gyroPitchDps = 0.0f;

        bool rangeFresh = false;
        bool flowFresh = false;
        bool imuHealthy = false;
    };

    bool begin();
    void update(Telemetry& telemetry);
}
