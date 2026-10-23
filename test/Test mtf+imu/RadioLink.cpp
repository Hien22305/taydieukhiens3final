#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RcProtocol.h"
#include "RadioLink.h"

namespace
{
    SPIClass nrfSpi(HSPI);
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    bool radioReady = false;
    uint32_t lastRequestMs = 0;
    uint32_t requestSequence = 0;
    uint32_t telemetrySequence = 0;

    constexpr uint32_t REQUEST_INTERVAL_MS = 10UL; // 100 Hz

    bool decodeTelemetry(
        const RcProtocol::TuneTelemetryPacket& packet,
        RadioLink::Telemetry& telemetry
    )
    {
        telemetry.timestampUs = packet.timestampUs;
        telemetry.sequence = telemetrySequence++;

        telemetry.mtfHeightCm =
            static_cast<float>(packet.heightCm10) * 0.1f;
        telemetry.mtfDistanceMm =
            static_cast<uint16_t>(
                constrain(
                    lroundf(telemetry.mtfHeightCm * 10.0f),
                    0L,
                    65535L
                )
            );

        telemetry.flowXAt1m =
            static_cast<int32_t>(packet.rawFlowXAt1mCms);
        telemetry.flowYAt1m =
            static_cast<int32_t>(packet.rawFlowYAt1mCms);
        telemetry.flowQuality = packet.flowQuality;

        telemetry.flowAge100us =
            packet.flowAgeMs == 255U
                ? 65535U
                : static_cast<uint16_t>(packet.flowAgeMs) * 10U;
        telemetry.flowAgeMs =
            static_cast<float>(packet.flowAgeMs);
        telemetry.flowTimestampUs =
            packet.flowAgeMs == 255U
                ? 0U
                : packet.timestampUs -
                    static_cast<uint32_t>(packet.flowAgeMs) * 1000UL;

        telemetry.gyroRollDps =
            static_cast<float>(packet.gyroRollDpsX10) * 0.1f;
        telemetry.gyroPitchDps =
            static_cast<float>(packet.gyroPitchDpsX10) * 0.1f;
        telemetry.gyroYawDps =
            static_cast<float>(packet.gyroYawDpsX10) * 0.1f;

        telemetry.rollDeg =
            static_cast<float>(packet.rollDegX10) * 0.1f;
        telemetry.pitchDeg =
            static_cast<float>(packet.pitchDegX10) * 0.1f;

        telemetry.mtfVelocityXCms =
            static_cast<float>(packet.mtfVelocityXCms10) * 0.1f;
        telemetry.mtfVelocityYCms =
            static_cast<float>(packet.mtfVelocityYCms10) * 0.1f;
        telemetry.kalmanVelocityXCms =
            static_cast<float>(packet.kalmanVelocityXCms10) * 0.1f;
        telemetry.kalmanVelocityYCms =
            static_cast<float>(packet.kalmanVelocityYCms10) * 0.1f;

        telemetry.positionValid =
            packet.positionXCm10 != INT16_MIN &&
            packet.positionYCm10 != INT16_MIN;

        if (telemetry.positionValid)
        {
            telemetry.positionXCm =
                static_cast<float>(packet.positionXCm10) * 0.1f;
            telemetry.positionYCm =
                static_cast<float>(packet.positionYCm10) * 0.1f;
        }
        else
        {
            telemetry.positionXCm = 0.0f;
            telemetry.positionYCm = 0.0f;
        }

        // The optimized packet intentionally omits the old health-bit field.
        // Reconstruct only the useful local validity information needed by UI.
        telemetry.rangeHealthy = telemetry.mtfHeightCm > 0.0f;
        telemetry.rangeFresh = telemetry.rangeHealthy;
        telemetry.flowHealthy = telemetry.flowQuality > 0U;
        telemetry.flowFresh =
            packet.flowAgeMs < 255U;
        telemetry.imuHealthy = true;

        telemetry.valid = true;
        return true;
    }

    void readAckPayloads(
        RadioLink::Telemetry& telemetry
    )
    {
        while (radio.isAckPayloadAvailable())
        {
            const uint8_t payloadSize =
                radio.getDynamicPayloadSize();

            if (
                payloadSize ==
                sizeof(RcProtocol::TuneTelemetryPacket)
            )
            {
                RcProtocol::TuneTelemetryPacket packet {};

                radio.read(
                    &packet,
                    sizeof(packet)
                );

                decodeTelemetry(
                    packet,
                    telemetry
                );
            }
            else
            {
                uint8_t dump[32] {};

                const uint8_t dumpSize =
                    min(
                        payloadSize,
                        static_cast<uint8_t>(sizeof(dump))
                    );

                radio.read(
                    dump,
                    dumpSize
                );
            }
        }
    }
}

bool RadioLink::begin()
{
    nrfSpi.begin(
        Pins::NRF_SCK,
        Pins::NRF_MISO,
        Pins::NRF_MOSI,
        Pins::NRF_CSN
    );

    if (!radio.begin(&nrfSpi))
    {
        radioReady = false;
        return false;
    }

    radio.setChannel(AppConfig::RADIO_CHANNEL);
    radio.setDataRate(RF24_1MBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(3, 5);

    radio.openWritingPipe(
        AppConfig::RADIO_ADDRESS
    );

    radio.stopListening();

    radioReady = true;
    lastRequestMs = millis();
    requestSequence = 0;

    return true;
}

void RadioLink::update(Telemetry& telemetry)
{
    if (!radioReady)
    {
        return;
    }

    const uint32_t nowMs = millis();

    if (
        static_cast<uint32_t>(
            nowMs - lastRequestMs
        ) < REQUEST_INTERVAL_MS
    )
    {
        return;
    }

    lastRequestMs = nowMs;

    RcProtocol::TestRequestPacket request {};

    request.magic =
        RcProtocol::TEST_REQUEST_MAGIC;

    request.sequence =
        requestSequence++;

    if (
        radio.write(
            &request,
            sizeof(request)
        )
    )
    {
        readAckPayloads(telemetry);
    }
}
