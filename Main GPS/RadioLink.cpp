#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RcProtocol.h"
#include "RadioLink.h"

namespace
{
    SPIClass nrfSpi(HSPI);
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    RcProtocol::RcPacket txPacket {};

    constexpr uint8_t MAX_RETRY_COUNT = 5;
    constexpr uint32_t QUALITY_WINDOW_MS = 1000;
    constexpr uint32_t LINK_LOST_TIMEOUT_MS = 300;
    constexpr uint32_t PID_RESEND_INTERVAL_MS = 200;

    uint32_t windowPacketCount = 0;
    uint32_t windowSuccessCount = 0;
    uint32_t windowRetrySum = 0;
    uint32_t lastQualityUpdateMs = 0;
    uint32_t lastSuccessfulAckMs = 0;
    uint32_t lastPidSendMs = 0;
    uint32_t lastPositionSendMs = 0;
    constexpr uint32_t POSITION_RESEND_INTERVAL_MS = 200;
    // Resend while disarmed even after ACK: a FC reboot loses runtime gains.
    constexpr uint32_t POSITION_REFRESH_INTERVAL_MS = 2000;

    float filteredQuality = 0.0f;
    bool qualityFilterInitialized = false;

    int16_t toScaled(float value, float scale, float minimum, float maximum)
    {
        if (!isfinite(value)) value = minimum;
        value = constrain(value, minimum, maximum);
        const long scaled = lroundf(value * scale);
        return static_cast<int16_t>(constrain(scaled, -32768L, 32767L));
    }

    int16_t offsetDegToCd(float offsetDeg)
    {
        return toScaled(offsetDeg, 100.0f, -15.0f, 15.0f);
    }

    uint8_t qualityToBars(uint8_t quality)
    {
        if (quality >= 80) return 4;
        if (quality >= 60) return 3;
        if (quality >= 35) return 2;
        if (quality >= 10) return 1;
        return 0;
    }

    void resetQualityWindow(uint32_t now)
    {
        windowPacketCount = 0;
        windowSuccessCount = 0;
        windowRetrySum = 0;
        lastQualityUpdateMs = now;
    }

    void updateLinkQuality(uint32_t now, RadioState& state)
    {
        if (lastSuccessfulAckMs == 0 || now - lastSuccessfulAckMs > LINK_LOST_TIMEOUT_MS)
        {
            state.linkActive = false;
            state.linkQualityPercent = 0;
            state.signalBars = 0;
            filteredQuality = 0.0f;
            qualityFilterInitialized = false;
            lastSuccessfulAckMs = 0;
            resetQualityWindow(now);
            return;
        }

        state.linkActive = true;
        if (now - lastQualityUpdateMs < QUALITY_WINDOW_MS) return;
        if (windowPacketCount == 0)
        {
            resetQualityWindow(now);
            return;
        }

        const float successPercent =
            static_cast<float>(windowSuccessCount) /
            static_cast<float>(windowPacketCount) * 100.0f;

        const float averageRetry =
            static_cast<float>(windowRetrySum) /
            static_cast<float>(windowPacketCount);

        float retryQuality = 100.0f *
            (1.0f - averageRetry / static_cast<float>(MAX_RETRY_COUNT));
        retryQuality = constrain(retryQuality, 0.0f, 100.0f);

        const float rawQuality = constrain(
            successPercent * 0.60f + retryQuality * 0.40f,
            0.0f,
            100.0f
        );

        if (!qualityFilterInitialized)
        {
            filteredQuality = rawQuality;
            qualityFilterInitialized = true;
        }
        else
        {
            filteredQuality = filteredQuality * 0.75f + rawQuality * 0.25f;
        }

        state.linkQualityPercent = static_cast<uint8_t>(
            constrain(lroundf(filteredQuality), 0L, 100L)
        );
        state.signalBars = qualityToBars(state.linkQualityPercent);
        resetQualityWindow(now);
    }

    void clearTelemetry(RadioState& state)
    {
        state.telemetryValid = false;
        state.tuneTelemetryValid = false;
        state.gpsTelemetryValid = state.magTelemetryValid = false;
        state.gpsTelemetry = RcProtocol::GpsTelemetryPacket{};
        state.magTelemetry = RcProtocol::MagTelemetryPacket{};
        state.lastGpsTelemetryTimeMs = state.lastMagTelemetryTimeMs = 0;
        state.gpsUiFlags = 0;
        state.gpsSatellitesUsed = state.gpsSatellitesView = state.gpsFixType = 0;

        state.droneRawFlowVelXAt1m = 0;
        state.droneRawFlowVelYAt1m = 0;
        state.droneHeightCm = 0.0f;
        state.droneVelocityRawXCms = 0.0f;
        state.droneVelocityRawYCms = 0.0f;
        state.droneImuAccelXCms2 = 0.0f;
        state.droneImuAccelYCms2 = 0.0f;
        state.droneVelocityXCms = 0.0f;
        state.droneVelocityYCms = 0.0f;
        state.dronePositionXCm = 0.0f;
        state.dronePositionYCm = 0.0f;
        state.droneTargetPositionXCm = 0.0f;
        state.droneTargetPositionYCm = 0.0f;
        state.dronePositionErrorXCm = 0.0f;
        state.dronePositionErrorYCm = 0.0f;
        state.droneTargetVelocityXCms = 0.0f;
        state.droneTargetVelocityYCms = 0.0f;
        state.droneVelocityErrorXCms = 0.0f;
        state.droneVelocityErrorYCms = 0.0f;
        state.dronePitchCommandDeg = 0.0f;
        state.droneRollCommandDeg = 0.0f;
        state.dronePositionPhase = 0;
        state.dronePositionRequested = false;
        state.dronePositionActive = false;
        state.droneFlowFresh = false;
        state.droneYawPaused = false;
        state.droneArmed = false;
        state.dronePidRevision = 0;
        state.dronePositionRevision = 0;
        state.telemetrySequence = 0;
        state.tuneTelemetrySequence = 0;
        state.droneFlowSequence = 0;
        state.lastTelemetryTimeMs = 0;
        state.lastTuneTelemetryTimeMs = 0;

        state.droneBatteryMillivolts = 0;
        state.droneCurrentMilliamps = 0;
        state.dronePitchAngleCd = 0;
        state.droneRollAngleCd = 0;
        state.droneYawRateDps10 = 0;
        state.dronePitchDeg = 0.0f;
        state.droneRollDeg = 0.0f;
        state.droneYawRateDps = 0.0f;
        state.droneYawDeg = 0.0f;
        state.droneRawFlowX = 0;
        state.droneRawFlowY = 0;
        state.droneCorrectedFlowX = 0;
        state.droneCorrectedFlowY = 0;
        state.droneFlowQuality = 0;
        state.droneRangeQuality = 0;
        state.droneFlowDtMs = 0;

        state.droneActualPitchDeg = 0.0f;
        state.droneActualRollDeg = 0.0f;
        state.droneGyroPitchDps = 0.0f;
        state.droneGyroRollDps = 0.0f;
        state.droneMotor1 = 0;
        state.droneMotor2 = 0;
        state.droneMotor3 = 0;
        state.droneMotor4 = 0;
        state.droneStatusFlags = 0;

        state.droneLaserFilteredCm = 0.0f;
        state.droneAltitudeEstimateCm = 0.0f;
        state.droneTargetAltitudeCm = 0.0f;
        state.droneVerticalVelocityCms = 0.0f;
        state.droneTargetVelocitySmoothedCms = 0.0f;
        state.droneVerticalAccelerationCms2 = 0.0f;
        state.droneVelocityIntegralUs = 0.0f;
        state.droneAltitudeCorrectionUs = 0.0f;
        state.droneBaseThrottleUs = 0.0f;
        state.droneAltitudeHold = false;
        state.droneLaserHealthy = false;
        state.droneFlipFault = false;
        state.droneAltitudeDegraded = false;
    }

    bool decodeUiTelemetry(
    const RcProtocol::UiTelemetryPacket& telemetry,
    uint32_t now,
    RadioState& state
    )
    {
        if (telemetry.magic != RcProtocol::UI_TELEMETRY_MAGIC)
        {
            return false;
        }

        state.droneBatteryMillivolts =
            telemetry.batteryMillivolts;

        state.droneCurrentMilliamps =
            telemetry.currentMilliamps;

        state.droneAltitudeEstimateCm =
            static_cast<float>(
                telemetry.altitudeEstimateCm10
            ) * 0.1f;

        state.droneYawDeg =
            static_cast<float>(
                telemetry.yawAngleCd
            ) * 0.01f;

        state.droneVerticalVelocityCms =
            static_cast<float>(telemetry.verticalVelocityCms10) * 0.1f;

        state.gpsSatellitesUsed = telemetry.gpsSatellitesUsed;
        state.gpsSatellitesView = telemetry.gpsSatellitesView;
        state.gpsFixType = telemetry.gpsFixType;
        state.gpsUiFlags = telemetry.gpsFlags;
        state.telemetrySequence =
            telemetry.sequence;

        state.lastTelemetryTimeMs =
            now;

        state.telemetryValid = true;

        return true;
    }

    bool decodeTuneTelemetry(
        const RcProtocol::TuneTelemetryPacket& telemetry,
        uint32_t now,
        RadioState& state
    )
    {
        if (telemetry.magic != RcProtocol::TUNE_TELEMETRY_MAGIC)
        {
            return false;
        }

        // 1: MTF height, 0.1 cm/count.
        state.droneHeightCm =
            static_cast<float>(telemetry.heightCm10) * 0.1f;

        // 2-3: RAW MTF flow directly from drone, 0.1 cm/s/count.
        state.droneRawFlowVelXAt1m = telemetry.rawFlowXAt1mCms10;
        state.droneRawFlowVelYAt1m = telemetry.rawFlowYAt1mCms10;

        // Alias cũ để UI/code cũ vẫn compile.
        state.droneRawFlowX = telemetry.rawFlowXAt1mCms10;
        state.droneRawFlowY = telemetry.rawFlowYAt1mCms10;

        // 4-5: Fused horizontal velocity, 0.1 cm/s/count.
        state.droneVelocityXCms =
            static_cast<float>(telemetry.velocityXCms10) * 0.1f;
        state.droneVelocityYCms =
            static_cast<float>(telemetry.velocityYCms10) * 0.1f;

        // 6-7: Current estimator position, 0.1 cm/count.
        state.dronePositionXCm =
            static_cast<float>(telemetry.positionXCm10) * 0.1f;
        state.dronePositionYCm =
            static_cast<float>(telemetry.positionYCm10) * 0.1f;

        // 8-9: Target position, 0.1 cm/count.
        state.droneTargetPositionXCm =
            static_cast<float>(telemetry.targetPositionXCm10) * 0.1f;
        state.droneTargetPositionYCm =
            static_cast<float>(telemetry.targetPositionYCm10) * 0.1f;

        // Tự tính lại position error = target - current để các UI cũ vẫn dùng được.
        state.dronePositionErrorXCm =
            state.droneTargetPositionXCm - state.dronePositionXCm;
        state.dronePositionErrorYCm =
            state.droneTargetPositionYCm - state.dronePositionYCm;

        // 10-11: Target velocity, 1 cm/s/count.
        state.droneTargetVelocityXCms =
            static_cast<float>(telemetry.targetVelocityXCms);
        state.droneTargetVelocityYCms =
            static_cast<float>(telemetry.targetVelocityYCms);

        // Velocity error is still useful for tuning, derive locally.
        state.droneVelocityErrorXCms =
            state.droneTargetVelocityXCms - state.droneVelocityXCms;
        state.droneVelocityErrorYCms =
            state.droneTargetVelocityYCms - state.droneVelocityYCms;

        // 12-13: Position command, 0.5 degree/count.
        state.dronePitchCommandDeg =
            static_cast<float>(telemetry.commandedPitchDeg05) * 0.5f;
        state.droneRollCommandDeg =
            static_cast<float>(telemetry.commandedRollDeg05) * 0.5f;

        // 14-15: Actual IMU attitude, 0.5 degree/count.
        state.droneActualPitchDeg =
            static_cast<float>(telemetry.actualPitchDeg05) * 0.5f;
        state.droneActualRollDeg =
            static_cast<float>(telemetry.actualRollDeg05) * 0.5f;

        // Đồng bộ alias cũ đang dùng trong UI.
        state.dronePitchDeg = state.droneActualPitchDeg;
        state.droneRollDeg = state.droneActualRollDeg;

        // 16-17: Sensor quality.
        state.droneFlowQuality = telemetry.flowQuality;
        state.droneRangeQuality = telemetry.rangeQuality;

        // 18: Status flags.
        state.droneStatusFlags = telemetry.statusFlags;
        state.droneLaserHealthy =
            (telemetry.statusFlags & 0x04U) != 0;
        state.droneAltitudeHold =
            (telemetry.statusFlags & 0x02U) != 0;
        state.dronePositionActive =
            (telemetry.statusFlags & 0x20U) != 0;
        state.droneFlowFresh =
            (telemetry.statusFlags & 0x10U) != 0;
        state.droneYawPaused =
            (telemetry.statusFlags & 0x40U) != 0;
        state.droneArmed =
            (telemetry.statusFlags & 0x80U) != 0;

        // Các field không còn nằm trong gói TUNE mới.
        state.droneVelocityRawXCms = 0.0f;
        state.droneVelocityRawYCms = 0.0f;
        state.droneCorrectedFlowX = 0;
        state.droneCorrectedFlowY = 0;
        state.droneImuAccelXCms2 = 0.0f;
        state.droneImuAccelYCms2 = 0.0f;
        state.droneGyroPitchDps = 0.0f;
        state.droneGyroRollDps = 0.0f;
        state.droneMotor1 = 0;
        state.droneMotor2 = 0;
        state.droneMotor3 = 0;
        state.droneMotor4 = 0;

        state.tuneTelemetrySequence = telemetry.sequence;
        state.lastTuneTelemetryTimeMs = now;
        state.tuneTelemetryValid = true;

        return true;
    }

    bool readTelemetry(uint32_t now, RadioState& state,
                       const PositionTuningState& tuning)
    {
        if (!radio.available()) return false;

        const uint8_t payloadSize = radio.getDynamicPayloadSize();
        
        // Chấp nhận mọi gói tin <= 32 byte.
        // UI = 20 bytes; Tune, GPS and MAG = 32 bytes each.
        if (payloadSize == 0 || payloadSize > 32U)
        {
            uint8_t dump[32] {};
            radio.read(
                dump,
                min(payloadSize, static_cast<uint8_t>(sizeof(dump)))
            );
            return false;
        }

        uint8_t raw[32] {};
        radio.read(raw, payloadSize); // Chỉ đọc đúng số byte nhận được

        uint32_t magic = 0;
        memcpy(&magic, raw, sizeof(magic));
        if (magic == RcProtocol::POSITION_CONFIG_ACK_MAGIC &&
            payloadSize == sizeof(RcProtocol::PositionConfigAckPacket))
        {
            RcProtocol::PositionConfigAckPacket ack {};
            memcpy(&ack, raw, sizeof(ack));
            // ACK must match both current revision and all requested values.
            if (ack.revision == tuning.positionRevision &&
                ack.Kp_Pos_XY == tuning.Kp_Pos_XY &&
                ack.Kp_Vel_XY == tuning.Kp_Vel_XY &&
                ack.Kp_Pilot_Vel_XY == tuning.Kp_Pilot_Vel_XY &&
                ack.Ki_Vel_XY == tuning.Ki_Vel_XY &&
                ack.Kd_Vel_XY == tuning.Kd_Vel_XY &&
                ack.K_BRAKE_XY == tuning.K_BRAKE_XY)
                state.dronePositionRevision = ack.revision;
            return true;
        }

        if (magic == RcProtocol::GPS_TELEMETRY_MAGIC && payloadSize == sizeof(RcProtocol::GpsTelemetryPacket)) {
            memcpy(&state.gpsTelemetry, raw, sizeof(state.gpsTelemetry));
            state.lastGpsTelemetryTimeMs = now; state.gpsTelemetryValid = true;
            return true;
        }
        if (magic == RcProtocol::MAG_TELEMETRY_MAGIC && payloadSize == sizeof(RcProtocol::MagTelemetryPacket)) {
            memcpy(&state.magTelemetry, raw, sizeof(state.magTelemetry));
            state.lastMagTelemetryTimeMs = now; state.magTelemetryValid = true;
            return true;
        }
        if (magic == RcProtocol::UI_TELEMETRY_MAGIC &&
            payloadSize == sizeof(RcProtocol::UiTelemetryPacket))
        {
            RcProtocol::UiTelemetryPacket telemetry {};
            // Copy an toàn đúng kích thước struct
            memcpy(&telemetry, raw, min(static_cast<uint8_t>(sizeof(telemetry)), payloadSize));
            return decodeUiTelemetry(telemetry, now, state);
        }

        if (magic == RcProtocol::TUNE_TELEMETRY_MAGIC &&
            payloadSize == sizeof(RcProtocol::TuneTelemetryPacket))
        {
            RcProtocol::TuneTelemetryPacket telemetry {};
            // Copy an toàn theo kích thước struct 32 byte
            memcpy(&telemetry, raw, min(static_cast<uint8_t>(sizeof(telemetry)), payloadSize));
            return decodeTuneTelemetry(telemetry, now, state);
        }

        return false;
    }

    bool sendPidConfig(const ImuTuningState& tuning)
    {
        RcProtocol::PidConfigPacket packet {};
        packet.magic = RcProtocol::PID_CONFIG_MAGIC;
        packet.revision = tuning.pidRevision;

        packet.rollRateKp = toScaled(tuning.rollRateKp, RcProtocol::RATE_KP_SCALE, 0.0f, 10.0f);
        packet.rollRateKi = toScaled(tuning.rollRateKi, RcProtocol::RATE_KI_SCALE, 0.0f, 100.0f);
        packet.rollRateKd = toScaled(tuning.rollRateKd, RcProtocol::RATE_KD_SCALE, 0.0f, 0.20f);
        packet.rollAngleKp = toScaled(tuning.rollAngleKp, RcProtocol::ANGLE_KP_SCALE, 0.0f, 15.0f);

        packet.pitchRateKp = toScaled(tuning.pitchRateKp, RcProtocol::RATE_KP_SCALE, 0.0f, 10.0f);
        packet.pitchRateKi = toScaled(tuning.pitchRateKi, RcProtocol::RATE_KI_SCALE, 0.0f, 100.0f);
        packet.pitchRateKd = toScaled(tuning.pitchRateKd, RcProtocol::RATE_KD_SCALE, 0.0f, 0.20f);
        packet.pitchAngleKp = toScaled(tuning.pitchAngleKp, RcProtocol::ANGLE_KP_SCALE, 0.0f, 15.0f);

        packet.yawRateKp = toScaled(tuning.yawRateKp, RcProtocol::RATE_KP_SCALE, 0.0f, 10.0f);
        packet.yawRateKi = toScaled(tuning.yawRateKi, RcProtocol::RATE_KI_SCALE, 0.0f, 100.0f);

        return radio.write(&packet, sizeof(packet));
    }

    bool sendPositionConfig(const PositionTuningState& tuning)
    {
        RcProtocol::PositionConfigPacket p {};
        p.magic = RcProtocol::POSITION_CONFIG_MAGIC;
        p.revision = tuning.positionRevision;
        p.Kp_Pos_XY = tuning.Kp_Pos_XY;
        p.Kp_Vel_XY = tuning.Kp_Vel_XY;
        p.Kp_Pilot_Vel_XY = tuning.Kp_Pilot_Vel_XY;
        p.Ki_Vel_XY = tuning.Ki_Vel_XY;
        p.Kd_Vel_XY = tuning.Kd_Vel_XY;
        p.K_BRAKE_XY = tuning.K_BRAKE_XY;
        return radio.write(&p, sizeof(p));
    }

    bool sendRcPacket(
        const ControlCommand& command,
        const ImuTuningState& tuning,
        const ControllerInputState& inputs,
        RadioState& state
    )
    {
        txPacket.magic = RcProtocol::PACKET_MAGIC;
        txPacket.throttleCommand = command.throttleCommand;
        txPacket.yawRateDps10 = command.yawRateDps10;
        txPacket.pitchAngleCd = command.pitchAngleCd;
        txPacket.rollAngleCd = command.rollAngleCd;
        txPacket.rollMountOffsetCd = offsetDegToCd(tuning.rollMountOffsetDeg);
        txPacket.pitchMountOffsetCd = offsetDegToCd(tuning.pitchMountOffsetDeg);
        txPacket.controlFlags = 0;
        if (inputs.armEnabled)
        {
            txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_ARM_ENABLE;
        }

        if (inputs.flightMode == FlightMode::PositionHold)
        {
            txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_POSITION_HOLD;
        }

        txPacket.reserved = 0;
        txPacket.sequence = state.txSequence++;
        return radio.write(&txPacket, sizeof(txPacket));
    }
}

bool RadioLink::begin(RadioState& state)
{
    nrfSpi.begin(Pins::NRF_SCK, Pins::NRF_MISO, Pins::NRF_MOSI, Pins::NRF_CSN);
    if (!radio.begin(&nrfSpi))
    {
        state.initialized = false;
        return false;
    }

    radio.setChannel(AppConfig::RADIO_CHANNEL);
    radio.setDataRate(RF24_1MBPS);
    radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(3, MAX_RETRY_COUNT);
    radio.openWritingPipe(AppConfig::RADIO_ADDRESS);
    radio.stopListening();

    state.initialized = true;
    state.lastSendOk = false;
    state.linkActive = false;
    state.lastArc = 0;
    state.linkQualityPercent = 0;
    state.signalBars = 0;
    state.txSequence = 0;
    state.txOkCount = 0;
    state.txFailCount = 0;
    state.lastSendTimeMs = 0;
    clearTelemetry(state);

    const uint32_t now = millis();
    lastSuccessfulAckMs = 0;
    lastPidSendMs = 0;
    lastPositionSendMs = 0;
    filteredQuality = 0.0f;
    qualityFilterInitialized = false;
    resetQualityWindow(now);
    return true;
}

void RadioLink::update(
    const ControlCommand& command,
    const ImuTuningState& imuTuning,
    const PositionTuningState& positionTuning,
    const ControllerInputState& inputs,
    RadioState& state
)
{
    if (!state.initialized) return;

    const uint32_t now = millis();
    if (now - state.lastSendTimeMs < AppConfig::RADIO_SEND_INTERVAL_MS) return;
    state.lastSendTimeMs = now;

    const bool disarmedForConfig = !inputs.armEnabled && !state.droneArmed;
    const bool pidNeedsSend =
        static_cast<uint8_t>(imuTuning.pidRevision & 0xFFU) !=
        state.dronePidRevision;
    const bool pidRetryDue = now - lastPidSendMs >= PID_RESEND_INTERVAL_MS;

    const bool positionNeedsSend =
        positionTuning.positionRevision != state.dronePositionRevision;
    const bool positionRetryDue =
        now - lastPositionSendMs >= POSITION_RESEND_INTERVAL_MS;
    const bool positionRefreshDue =
        now - lastPositionSendMs >= POSITION_REFRESH_INTERVAL_MS;

    if (disarmedForConfig && pidNeedsSend && pidRetryDue)
    {
        state.lastSendOk = sendPidConfig(imuTuning);
        lastPidSendMs = now;
    }
    else if (disarmedForConfig &&
             ((positionNeedsSend && positionRetryDue) || positionRefreshDue))
    {
        state.lastSendOk = sendPositionConfig(positionTuning);
        lastPositionSendMs = now;
    }
    else
    {
        state.lastSendOk = sendRcPacket(command, imuTuning, inputs, state);
    }

    if (state.lastSendOk)
    {
        readTelemetry(now, state, positionTuning);
    }

    state.lastArc = constrain(radio.getARC(), static_cast<uint8_t>(0), MAX_RETRY_COUNT);
    windowPacketCount++;

    if (state.lastSendOk)
    {
        state.txOkCount++;
        windowSuccessCount++;
        lastSuccessfulAckMs = now;
    }
    else
    {
        state.txFailCount++;
        state.lastArc = MAX_RETRY_COUNT;
    }

    windowRetrySum += state.lastArc;
    updateLinkQuality(now, state);

    if (state.gpsTelemetryValid && uint32_t(now - state.lastGpsTelemetryTimeMs) > 1000)
        state.gpsTelemetryValid = false;
    if (state.magTelemetryValid && uint32_t(now - state.lastMagTelemetryTimeMs) > 1000)
        state.magTelemetryValid = false;

    if (state.telemetryValid && now - state.lastTelemetryTimeMs > 1000)
    {
        state.telemetryValid = false;
    }

    if (
        state.tuneTelemetryValid &&
        now - state.lastTuneTelemetryTimeMs > 1000
    )
    {
        state.tuneTelemetryValid = false;
    }
}
