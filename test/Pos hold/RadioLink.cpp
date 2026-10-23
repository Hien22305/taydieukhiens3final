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
        state.positionDebugTelemetry=RcProtocol::PositionDebugSnapshot{};
        state.positionDebugTelemetryValid=state.positionTuneFromDebug=false;
        state.lastPositionDebugTelemetryMs=0;
        state.positionDebugPendingValid=false;state.positionDebugPendingMask=0;
        state.positionDebugPendingId=state.positionDebugSnapshotId=state.positionDebugSourceAgeMs=0;
        state.positionDebugPendingStartMs=0;
        state.positionDebugPartsReceived=state.positionDebugSnapshotsCompleted=0;
        state.positionDebugIncompleteSnapshots=state.positionDebugExpiredSnapshots=0;
        memset(state.positionDebugPendingBytes,0,sizeof(state.positionDebugPendingBytes));
        state.navigationTelemetry=RcProtocol::NavigationTelemetryPacket{};
        state.navigationTelemetryValid=false; state.lastNavigationTelemetryMs=0;
        state.positionTuneTelemetry=RcProtocol::PositionTuneTelemetryPacket{};
        state.positionTuneTelemetryValid=false;state.lastPositionTuneTelemetryMs=0;
        state.gpsDiagnosticTelemetry=RcProtocol::GpsDiagnosticTelemetryPacket{};
        state.gpsDiagnosticTelemetryValid=false;state.lastGpsDiagnosticTelemetryMs=0;
        state.telemetryValid = false;
        state.tuneTelemetryValid = false;
        state.imuTelemetry = RcProtocol::TuneTelemetryPacket{};
        for (uint8_t k=0;k<RadioState::IMU_HISTORY_SIZE;++k) {
            state.imuHistory[k] = RcProtocol::TuneTelemetryPacket{};
            state.imuHistoryReceivedMs[k] = 0;
        }
        state.imuHistoryCount = state.imuHistoryNext = 0;
        state.pendingPowerTelemetry = RcProtocol::PowerMotorTelemetryPacket{};
        state.powerTelemetry = RcProtocol::PowerMotorTelemetryPacket{};
        state.powerImuTelemetry = RcProtocol::TuneTelemetryPacket{};
        state.pendingPowerValid = state.powerTelemetryValid = false;
        state.pendingPowerReceivedMs = state.lastPowerTelemetryTimeMs = state.powerImuReceivedMs = 0;
        state.gpsExtendedTelemetry=RcProtocol::GpsExtendedTelemetryPacket{};
        state.gpsExtendedValid=false;state.gpsExtendedReceivedMs=0;
        state.gpsTimeTelemetry = RcProtocol::GpsTimeTelemetryPacket{};
        state.pendingGpsExtendedTelemetry=RcProtocol::GpsExtendedTelemetryPacket{};
        state.pendingGpsExtendedValid=false;state.pendingGpsExtendedReceivedMs=0;
        state.pendingGpsTelemetry = RcProtocol::GpsTelemetryPacket{};
        state.pendingGpsTimeTelemetry = RcProtocol::GpsTimeTelemetryPacket{};
        state.pendingGpsValid = state.pendingGpsTimeValid = false;
        state.pendingGpsReceivedMs = state.pendingGpsTimeReceivedMs = 0;
        state.gpsDataReceivedMs = 0;
        state.uiSensorFlags = 0;
        state.droneGyroYawDps = 0.0f;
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

    bool decodeUiTelemetry(const RcProtocol::UiTelemetryPacket& p,
        uint32_t now, RadioState& state)
    {
        using namespace RcProtocol;
        if (p.magic!=UI_TELEMETRY_MAGIC) return false;
        state.droneBatteryMillivolts=p.batteryMillivolts;
        state.droneCurrentMilliamps=p.currentMilliamps;
        state.uiSensorFlags=p.flags;
        state.droneAltitudeEstimateCm=(p.flags&UI_ALT_VALID) ? p.altitudeEstimateCm10*0.1f : NAN;
        state.droneYawDeg=(p.flags&UI_YAW_VALID) ? p.yawAngleCd*0.01f : NAN;
        state.droneVerticalVelocityCms=(p.flags&UI_VZ_VALID) ? p.verticalVelocityCms10*0.1f : NAN;
        state.droneVelocityXCms=(p.flags&UI_FLOW_VALID) ? p.velocityXCms10*0.1f : NAN;
        state.droneVelocityYCms=(p.flags&UI_FLOW_VALID) ? p.velocityYCms10*0.1f : NAN;
        state.gpsSatellitesUsed=p.gpsSatellitesUsed;
        state.gpsSatellitesView=p.gpsSatellitesView;
        state.gpsFixType=p.gpsFixType;
        state.gpsUiFlags=p.gpsFlags;
        state.telemetrySequence=p.sequence;
        state.lastTelemetryTimeMs=now;
        state.telemetryValid=true;
        return true;
    }
    void commitPowerPair(uint32_t now, RadioState& state) {
        using namespace RcProtocol;
        if (!state.pendingPowerValid) return;
        const auto& p=state.pendingPowerTelemetry;
        if (uint32_t(now-state.pendingPowerReceivedMs) >= FAST_TELEMETRY_FRESH_MS) {
            state.pendingPowerValid=false;
            return;
        }
        for (uint8_t k=0;k<state.imuHistoryCount;++k) {
            const auto& i=state.imuHistory[k];
            if (i.fcMs!=p.fcMs || i.sequence!=p.imuSequence ||
                uint32_t(now-state.imuHistoryReceivedMs[k]) >= FAST_TELEMETRY_FRESH_MS) continue;
            // A delayed old packet must not rewind an already active row.
            if (state.powerTelemetryValid &&
                uint32_t(now-state.lastPowerTelemetryTimeMs)<FAST_TELEMETRY_FRESH_MS &&
                uint32_t(p.fcMs-state.powerTelemetry.fcMs)>=0x80000000UL) {
                state.pendingPowerValid=false;
                return;
            }
            state.powerTelemetry=p;
            state.powerImuTelemetry=i;
            state.lastPowerTelemetryTimeMs=state.pendingPowerReceivedMs;
            state.powerImuReceivedMs=state.imuHistoryReceivedMs[k];
            state.powerTelemetryValid=true;
            state.pendingPowerValid=false;
            return;
        }
    }
    bool decodeTuneTelemetry(const RcProtocol::TuneTelemetryPacket& p,
        uint32_t now, RadioState& state)
    {
        using namespace RcProtocol;
        if (p.magic!=TUNE_TELEMETRY_MAGIC) return false;
        state.imuTelemetry=p; // UI keeps the most recent IMU values.
        const uint8_t historyIndex=state.imuHistoryNext;
        state.imuHistory[historyIndex]=p;
        state.imuHistoryReceivedMs[historyIndex]=now;
        state.imuHistoryNext=uint8_t((historyIndex+1)%RadioState::IMU_HISTORY_SIZE);
        if (state.imuHistoryCount<RadioState::IMU_HISTORY_SIZE) ++state.imuHistoryCount;
        commitPowerPair(now,state);
        const bool good=p.statusFlags&STATE_IMU_VALID;
        state.droneActualPitchDeg=good ? p.pitchCd*0.01f : NAN;
        state.droneActualRollDeg=good ? p.rollCd*0.01f : NAN;
        state.dronePitchDeg=state.droneActualPitchDeg;
        state.droneRollDeg=state.droneActualRollDeg;
        state.droneGyroRollDps=good ? p.gyroXDps10*0.1f : NAN;
        state.droneGyroPitchDps=good ? p.gyroYDps10*0.1f : NAN;
        state.droneGyroYawDps=good ? p.gyroZDps10*0.1f : NAN;
        state.droneYawRateDps=state.droneGyroYawDps;
        state.droneStatusFlags=p.statusFlags;
        state.droneLaserHealthy=(p.statusFlags&STATE_RANGE_HEALTHY)!=0;
        state.droneAltitudeHold=(p.statusFlags&STATE_ALT_HOLD)!=0;
        state.dronePositionActive=(p.statusFlags&STATE_POS_HOLD)!=0;
        state.droneFlowFresh=(p.statusFlags&STATE_FLOW_VALID)!=0;
        state.droneYawPaused=(p.statusFlags&STATE_YAW_PAUSED)!=0;
        state.droneArmed=(p.statusFlags&STATE_ARMED)!=0;
        state.tuneTelemetrySequence=p.sequence;
        state.lastTuneTelemetryTimeMs=now;
        state.tuneTelemetryValid=true;
        return true;
    }
    void commitGpsPair(uint32_t now, RadioState& state) {
        if (!state.pendingGpsValid || !state.pendingGpsTimeValid) return;
        if (uint32_t(now-state.pendingGpsReceivedMs)>=RcProtocol::GPS_TELEMETRY_FRESH_MS ||
            uint32_t(now-state.pendingGpsTimeReceivedMs)>=RcProtocol::GPS_TELEMETRY_FRESH_MS) return;
        if (state.pendingGpsTelemetry.snapshotId!=state.pendingGpsTimeTelemetry.snapshotId) return;
        // Native GPS is published atomically: position + time + extension.
        // NMEA/no-native epochs still require only the original two packets.
        const bool needsExtended=(state.pendingGpsTelemetry.flags &
            (RcProtocol::GPS_NED_VELOCITY|RcProtocol::GPS_ACCURACY))!=0;
        if (uint32_t(now-state.pendingGpsTimeReceivedMs)>=state.pendingGpsTimeTelemetry.validForMs) return;
        if (needsExtended && (!state.pendingGpsExtendedValid ||
            state.pendingGpsExtendedTelemetry.snapshotId!=state.pendingGpsTelemetry.snapshotId ||
            uint32_t(now-state.pendingGpsExtendedReceivedMs)>=RcProtocol::GPS_TELEMETRY_FRESH_MS)) return;
        state.gpsExtendedValid=needsExtended;
        if (needsExtended) {
            state.gpsExtendedTelemetry=state.pendingGpsExtendedTelemetry;
            state.gpsExtendedReceivedMs=state.pendingGpsExtendedReceivedMs;
            state.pendingGpsExtendedValid=false;
        }
        state.gpsTelemetry=state.pendingGpsTelemetry;
        state.gpsTimeTelemetry=state.pendingGpsTimeTelemetry;
        state.gpsDataReceivedMs=state.pendingGpsReceivedMs;
        // TTL was reduced on the FC when GPT2 was queued. Anchor to its receipt.
        state.lastGpsTelemetryTimeMs=state.pendingGpsTimeReceivedMs;
        state.gpsTelemetryValid=true;
        state.pendingGpsValid=state.pendingGpsTimeValid=false;
    }

    bool readTelemetry(uint32_t now, RadioState& state,
                       const PositionTuningState& tuning)
    {
        if (!radio.available()) return false;

        const uint8_t payloadSize = radio.getDynamicPayloadSize();
        
        // Chấp nhận mọi gói tin <= 32 byte.
        // GPS44: UI/IMU/GPS/GPS_TIME/PWR1 = 32 bytes; MAG = 28 bytes.
        if (payloadSize < sizeof(uint32_t) || payloadSize > 32U)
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

        if (magic==RcProtocol::POSITION_DEBUG_MAGIC &&
            payloadSize==sizeof(RcProtocol::PositionDebugPacket)) {
            RcProtocol::PositionDebugPacket packet{};
            memcpy(&packet,raw,sizeof(packet));
            return PositionDebugTransport::accept(packet,now,state);
        }
        if (magic==RcProtocol::POSITION_TUNE_MAGIC &&
            payloadSize==sizeof(RcProtocol::PositionTuneTelemetryPacket)) {
            memcpy(&state.positionTuneTelemetry,raw,sizeof(state.positionTuneTelemetry));
            state.lastPositionTuneTelemetryMs=now;state.positionTuneTelemetryValid=true;
            state.positionTuneFromDebug=false;
            // Keep separate: UI/IMU own TFT velocity and armed/fault flags.
            return true;
        }
        if (magic==RcProtocol::GPS_DIAGNOSTIC_MAGIC &&
            payloadSize==sizeof(RcProtocol::GpsDiagnosticTelemetryPacket)) {
            memcpy(&state.gpsDiagnosticTelemetry,raw,sizeof(state.gpsDiagnosticTelemetry));
            state.lastGpsDiagnosticTelemetryMs=now;state.gpsDiagnosticTelemetryValid=true;
            return true;
        }
        if (magic==RcProtocol::GPS_EXTENDED_MAGIC && payloadSize==sizeof(RcProtocol::GpsExtendedTelemetryPacket)) {
            memcpy(&state.pendingGpsExtendedTelemetry,raw,sizeof(state.pendingGpsExtendedTelemetry));
            state.pendingGpsExtendedReceivedMs=now;state.pendingGpsExtendedValid=true;
            commitGpsPair(now,state);
            return true;
        }
        if (magic==RcProtocol::GPS_TELEMETRY_MAGIC && payloadSize==sizeof(RcProtocol::GpsTelemetryPacket)) {
            memcpy(&state.pendingGpsTelemetry,raw,sizeof(state.pendingGpsTelemetry));
            state.pendingGpsReceivedMs=now; state.pendingGpsValid=true;
            commitGpsPair(now,state);
            return true;
        }
        if (magic==RcProtocol::GPS_TIME_TELEMETRY_MAGIC && payloadSize==sizeof(RcProtocol::GpsTimeTelemetryPacket)) {
            memcpy(&state.pendingGpsTimeTelemetry,raw,sizeof(state.pendingGpsTimeTelemetry));
            state.pendingGpsTimeReceivedMs=now; state.pendingGpsTimeValid=true;
            commitGpsPair(now,state);
            return true;
        }
        if (magic==RcProtocol::POWER_MOTOR_TELEMETRY_MAGIC &&
            payloadSize==sizeof(RcProtocol::PowerMotorTelemetryPacket)) {
            memcpy(&state.pendingPowerTelemetry,raw,sizeof(state.pendingPowerTelemetry));
            state.pendingPowerReceivedMs=now;
            state.pendingPowerValid=true;
            commitPowerPair(now,state);
            return true;
        }
        if(magic==RcProtocol::NAV_TELEMETRY_MAGIC && payloadSize==sizeof(RcProtocol::NavigationTelemetryPacket)) {
            RcProtocol::NavigationTelemetryPacket p{};
            memcpy(&p,raw,sizeof(p));
            if(p.originProgress>100 || p.magneticHeadingCd>=36000 || p.trueHeadingCd>=36000 ||
                (p.flags & uint16_t(~255U))) return false;
            state.navigationTelemetry=p;state.lastNavigationTelemetryMs=now;
            state.navigationTelemetryValid=true;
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

    if (state.positionDebugTelemetryValid && !TelemetryStatus::positionDebugAvailable(state,now))
        state.positionDebugTelemetryValid=false;
    if (state.positionDebugPendingValid &&
        uint32_t(now-state.positionDebugPendingStartMs)>=RcProtocol::POSITION_DEBUG_TRANSFER_MS) {
        const uint8_t completeMask=uint8_t((1U<<RcProtocol::POSITION_DEBUG_PART_COUNT)-1U);
        if (state.positionDebugPendingMask && state.positionDebugPendingMask!=completeMask)
            ++state.positionDebugIncompleteSnapshots;
        state.positionDebugPendingValid=false;state.positionDebugPendingMask=0;
    }
    if (state.powerTelemetryValid &&
        uint32_t(now-state.lastPowerTelemetryTimeMs)>=RcProtocol::FAST_TELEMETRY_FRESH_MS)
        state.powerTelemetryValid=false;

    if (state.gpsTelemetryValid && uint32_t(now - state.lastGpsTelemetryTimeMs) > 1000)
        state.gpsTelemetryValid = false;
    if (state.magTelemetryValid && uint32_t(now - state.lastMagTelemetryTimeMs) >= RcProtocol::FAST_TELEMETRY_FRESH_MS)
        state.magTelemetryValid = false;

    if (state.telemetryValid && now - state.lastTelemetryTimeMs >= RcProtocol::FAST_TELEMETRY_FRESH_MS)
    {
        state.telemetryValid = false;
    }

    if (
        state.tuneTelemetryValid &&
        now - state.lastTuneTelemetryTimeMs >= RcProtocol::FAST_TELEMETRY_FRESH_MS
    )
    {
        state.tuneTelemetryValid = false;
    }
}
