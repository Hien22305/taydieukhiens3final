#pragma once

#include <Arduino.h>

namespace RcProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    // ACK tách thành hai loại:
    // UI   -> TFT: pin, dòng, độ cao và góc.
    // TUNE -> ESP32: debug Position Hold để phát UDP sang Serial Studio.
    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x55495432UL; // "UIT2": UI v2 includes measured VZ
    constexpr uint32_t TUNE_TELEMETRY_MAGIC = 0x54554E45UL; // "TUNE"

    constexpr uint16_t CONTROL_FLAG_ARM_ENABLE = 1U << 0;
    constexpr uint16_t CONTROL_FLAG_POSITION_HOLD = 1U << 1;

    constexpr float RATE_KP_SCALE = 1000.0f;
    constexpr float RATE_KI_SCALE = 100.0f;
    constexpr float RATE_KD_SCALE = 100000.0f;
    constexpr float ANGLE_KP_SCALE = 1000.0f;

    struct RcPacket
    {
        uint32_t magic;
        int16_t throttleCommand;
        int16_t yawRateDps10;
        int16_t pitchAngleCd;
        int16_t rollAngleCd;
        int16_t rollMountOffsetCd;
        int16_t pitchMountOffsetCd;
        uint16_t controlFlags;
        uint16_t reserved;
        uint32_t sequence;
    };

    struct PidConfigPacket
    {
        uint32_t magic;
        uint32_t revision;

        int16_t rollRateKp;
        int16_t rollRateKi;
        int16_t rollRateKd;
        int16_t rollAngleKp;

        int16_t pitchRateKp;
        int16_t pitchRateKi;
        int16_t pitchRateKd;
        int16_t pitchAngleKp;

        int16_t yawRateKp;
        int16_t yawRateKi;

        uint16_t flags;
        uint16_t reserved;
    };

    // ACK dành cho giao diện tay điều khiển.
    struct UiTelemetryPacket
    {
         uint32_t magic;

        uint16_t batteryMillivolts;
        uint16_t currentMilliamps;

        // 1 count = 0.1 cm
        int16_t altitudeEstimateCm10;

        // 1 count = 0.01 degree
        int16_t yawAngleCd;

        // Estimated vertical velocity: 0.1 cm/s/count, positive up.
        int16_t verticalVelocityCms10;

        uint8_t sequence;
    };

    // ACK dành riêng cho tune Position Hold.
    // Phải khớp 1:1 với TuneTelemetryPacket bên drone: 32 byte.
    struct TuneTelemetryPacket
    {
        uint32_t magic;

        // 1: MTF height, 0.1 cm/count.
        int16_t heightCm10;

        // 2-3: RAW MTF flow @1m, 0.1 cm/s/count.
        int16_t rawFlowXAt1mCms10;
        int16_t rawFlowYAt1mCms10;

        // 4-5: Fused horizontal velocity, 0.1 cm/s/count.
        int16_t velocityXCms10;
        int16_t velocityYCms10;

        // 6-7: Current estimator position, 0.1 cm/count.
        int16_t positionXCm10;
        int16_t positionYCm10;

        // 8-9: Target position, 0.1 cm/count.
        int16_t targetPositionXCm10;
        int16_t targetPositionYCm10;

        // 10-11: Target velocity, 1 cm/s/count.
        int8_t targetVelocityXCms;
        int8_t targetVelocityYCms;

        // 12-13: Position Controller command, 0.5 degree/count.
        int8_t commandedPitchDeg05;
        int8_t commandedRollDeg05;

        // 14-15: Actual IMU pitch/roll, 0.5 degree/count.
        int8_t actualPitchDeg05;
        int8_t actualRollDeg05;

        // 16-17: MTF quality.
        uint8_t flowQuality;
        uint8_t rangeQuality;

        // 18-19: status + sequence.
        uint8_t statusFlags;
        uint8_t sequence;
    };
    static_assert(sizeof(RcPacket) == 24, "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32, "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 16, "UiTelemetryPacket size must be 16 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32, "TuneTelemetryPacket size must be 32 bytes");
}
