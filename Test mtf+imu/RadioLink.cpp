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

    constexpr uint32_t REQUEST_INTERVAL_MS = 20UL; // 50 Hz

    uint32_t decodeAgeTimestamp(
        uint32_t timestampUs,
        uint16_t age100us
    )
    {
        const uint32_t ageUs =
            static_cast<uint32_t>(age100us) * 100UL;

        return timestampUs - ageUs;
    }

    bool decodeTelemetry(
        const RcProtocol::RotationTelemetryPacket& packet,
        RadioLink::Telemetry& telemetry
    )
    {
        if (
            packet.magic !=
            RcProtocol::ROTATION_TELEMETRY_MAGIC
        )
        {
            return false;
        }

        telemetry.timestampUs =
            packet.timestampUs;

        telemetry.sequence =
            packet.sequence;

        telemetry.mtfDistanceMm =
            packet.mtfDistanceMm;

        telemetry.mtfHeightCm =
            static_cast<float>(packet.mtfDistanceMm) * 0.1f;

        telemetry.flowXAt1m =
            packet.flowXAt1m;

        telemetry.flowYAt1m =
            packet.flowYAt1m;

        telemetry.flowQuality =
            packet.flowQuality;

        telemetry.flowAge100us =
            packet.flowAge100us;

        telemetry.flowAgeMs =
            static_cast<float>(packet.flowAge100us) * 0.1f;

        if (packet.flowAge100us == 65535U)
        {
            telemetry.flowTimestampUs = 0;
        }
        else
        {
            telemetry.flowTimestampUs =
                decodeAgeTimestamp(
                    packet.timestampUs,
                    packet.flowAge100us
                );
        }

        telemetry.imuAge100us =
            packet.imuAge100us;

        telemetry.imuAgeMs =
            static_cast<float>(packet.imuAge100us) * 0.1f;

        if (packet.imuAge100us == 65535U)
        {
            telemetry.imuTimestampUs = 0;
        }
        else
        {
            telemetry.imuTimestampUs =
                decodeAgeTimestamp(
                    packet.timestampUs,
                    packet.imuAge100us
                );
        }

        telemetry.gyroRollDps =
            static_cast<float>(packet.gyroRollDpsX10) * 0.1f;

        telemetry.gyroPitchDps =
            static_cast<float>(packet.gyroPitchDpsX10) * 0.1f;

        telemetry.rangeFresh =
            (packet.flags & 0x01U) != 0U;

        telemetry.flowFresh =
            (packet.flags & 0x02U) != 0U;

        telemetry.imuHealthy =
            (packet.flags & 0x04U) != 0U;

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
                sizeof(RcProtocol::RotationTelemetryPacket)
            )
            {
                RcProtocol::RotationTelemetryPacket packet {};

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
