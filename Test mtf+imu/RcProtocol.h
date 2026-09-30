#pragma once

#include <Arduino.h>

namespace RcProtocol
{
    // Controller -> drone: request one telemetry snapshot.
    constexpr uint32_t TEST_REQUEST_MAGIC = 0x42545251UL; // "BTRQ"

    // Must match RadioProtocol::ROTATION_TELEMETRY_MAGIC on drone.
    constexpr uint32_t ROTATION_TELEMETRY_MAGIC = 0x52544D54UL; // "RTMT"

    struct TestRequestPacket
    {
        uint32_t magic;
        uint32_t sequence;
    };

    // Must match the drone packet byte-for-byte.
    // Exactly 32 bytes.
    struct RotationTelemetryPacket
    {
        uint32_t magic;
        uint32_t timestampUs;
        uint32_t sequence;

        int32_t flowXAt1m;
        int32_t flowYAt1m;

        uint16_t mtfDistanceMm;
        uint16_t flowAge100us;
        uint16_t imuAge100us;

        int16_t gyroRollDpsX10;
        int16_t gyroPitchDpsX10;

        uint8_t flowQuality;
        uint8_t flags;
    };

    static_assert(sizeof(TestRequestPacket) == 8,
                  "TestRequestPacket must be 8 bytes");

    static_assert(sizeof(RotationTelemetryPacket) == 32,
                  "RotationTelemetryPacket must be 32 bytes");
}
