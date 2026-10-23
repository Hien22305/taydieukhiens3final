#pragma once

#include <Arduino.h>

namespace RcProtocol
{
    constexpr uint32_t PACKET_MAGIC = 0x44524F4EUL;
    constexpr uint32_t PID_CONFIG_MAGIC = 0x50494443UL; // "PIDC"

    constexpr uint32_t UI_TELEMETRY_MAGIC   = 0x5549544DUL; // "UITM"
    constexpr uint32_t TUNE_TELEMETRY_MAGIC = 0x54554E45UL; // "TUNE" (legacy ID)

    constexpr uint16_t CONTROL_FLAG_ARM_ENABLE = 1U << 0;
    constexpr uint16_t CONTROL_FLAG_POSITION_HOLD = 1U << 1;

    // Controller -> STM32 test firmware: request one telemetry snapshot.
    // Must match RadioProtocol::TestRequestPacket byte-for-byte.
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"

    constexpr float RATE_KP_SCALE = 1000.0f;
    constexpr float RATE_KI_SCALE = 100.0f;
    constexpr float RATE_KD_SCALE = 100000.0f;
    constexpr float ANGLE_KP_SCALE = 1000.0f;

    #pragma pack(push, 1)
    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };
    #pragma pack(pop)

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

    struct UiTelemetryPacket
    {
        uint32_t magic;
        uint16_t batteryMillivolts;
        uint16_t currentMilliamps;
        int16_t altitudeEstimateCm10;
        int16_t yawAngleCd;
        uint8_t sequence;
    };

    // Must match STM32 RadioProtocol::TuneTelemetryPacket byte-for-byte.
    // Exactly 32 bytes.
    #pragma pack(push, 1)
    struct TuneTelemetryPacket
    {
        uint32_t timestampUs;
        uint16_t heightCm10;

        int8_t rawFlowXAt1mCms;
        int8_t rawFlowYAt1mCms;
        uint8_t flowQuality;
        uint8_t flowAgeMs;

        int16_t gyroRollDpsX10;
        int16_t gyroPitchDpsX10;

        int16_t rollDegX10;
        int16_t pitchDegX10;
        int16_t gyroYawDpsX10;

        int16_t positionXCm10;
        int16_t positionYCm10;

        int16_t mtfVelocityXCms10;
        int16_t mtfVelocityYCms10;

        int16_t kalmanVelocityXCms10;
        int16_t kalmanVelocityYCms10;
    };
    #pragma pack(pop)

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket size must be 8 bytes");

    static_assert(sizeof(RcPacket) == 24,
                  "RcPacket size must be 24 bytes");
    static_assert(sizeof(PidConfigPacket) == 32,
                  "PidConfigPacket size must be 32 bytes");
    static_assert(sizeof(UiTelemetryPacket) == 16,
                  "UiTelemetryPacket size must be 16 bytes");
    static_assert(sizeof(TuneTelemetryPacket) == 32,
                  "TuneTelemetryPacket size must be 32 bytes");
}
