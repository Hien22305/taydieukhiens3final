#pragma once

#include <Arduino.h>

namespace RadioLink
{
    struct Telemetry
    {
        bool valid = false;

        uint32_t timestampUs = 0;
        // Local ESP-side receive sequence; not transmitted over nRF24.
        uint32_t sequence = 0;

        // MTF directly from the test packet.
        float mtfHeightCm = 0.0f;
        int32_t flowXAt1m = 0;
        int32_t flowYAt1m = 0;
        uint8_t flowQuality = 0;

        uint16_t flowAge100us = 65535U;
        float flowAgeMs = 255.0f;
        uint32_t flowTimestampUs = 0;

        // ICM20602 directly from the test packet.
        float gyroRollDps = 0.0f;
        float gyroPitchDps = 0.0f;
        float gyroYawDps = 0.0f;

        float rollDeg = 0.0f;
        float pitchDeg = 0.0f;

        // PositionController / Kalman.
        float mtfVelocityXCms = 0.0f;
        float mtfVelocityYCms = 0.0f;
        float kalmanVelocityXCms = 0.0f;
        float kalmanVelocityYCms = 0.0f;

        float positionXCm = 0.0f;
        float positionYCm = 0.0f;
        bool positionValid = false;

        bool rangeHealthy = false;
        bool rangeFresh = false;
        bool flowHealthy = false;
        bool flowFresh = false;
        bool imuHealthy = false;

        // Compatibility fields for existing UI/debug code.
        uint16_t mtfDistanceMm = 0;
    };

    bool begin();
    void update(Telemetry& telemetry);
}
