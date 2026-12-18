#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "Pins.h"
#include "AppConfig.h"
#include "RcProtocol.h"
#include "RadioLink.h"
#include "PosWaitDebugTransport.h"

namespace
{
    SPIClass nrfSpi(HSPI);
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    RcProtocol::RcPacket txPacket {};

    // One retransmission leaves room for a 32-byte ACK and a 1 ms status poll.
    constexpr uint8_t MAX_RETRY_COUNT = 1;
    // Includes margin above two 32-byte transmissions + 2 x 1.5 ms ARD.
    // Expire before the next slot even when SPI setup took part of this tick.
    constexpr uint32_t TX_WATCHDOG_US = 4500;
    static_assert(TX_WATCHDOG_US < AppConfig::RADIO_SEND_INTERVAL_MS * 1000U,
                  "Leave time to recover a stuck transaction before the next slot");
    struct PendingTx {
        bool active=false, resetRequest=false, lastWasConfig=false;
        uint32_t startedUs=0;
    } tx;
    constexpr uint32_t QUALITY_WINDOW_MS = 1000;
    constexpr uint32_t LINK_LOST_TIMEOUT_MS = 150; // ACK indicator only. FC uses fresh RC.
    constexpr uint32_t PID_RESEND_INTERVAL_MS = 200;
    constexpr uint32_t PID_REFRESH_INTERVAL_MS = 2000;

    uint32_t windowPacketCount = 0;
    uint32_t windowSuccessCount = 0;
    uint32_t windowRetrySum = 0;
    uint32_t lastQualityUpdateMs = 0;
    uint32_t retryDisplayWindowMs = 0, retryDisplaySum = 0;
    uint32_t ackDisplayAttempts = 0, ackDisplaySuccesses = 0;
    uint32_t lastPidSendMs = 0;
    uint32_t lastAltitudeSendMs=0;
    uint32_t lastPositionSendMs = 0;
    constexpr uint32_t POSITION_RESEND_INTERVAL_MS = 200;
    // Resend while disarmed even after ACK: a FC reboot loses runtime gains.
    constexpr uint32_t POSITION_REFRESH_INTERVAL_MS = 2000;

    float filteredQuality = 0.0f;
    bool qualityFilterInitialized = false;

    // RC reserved word, shared with the drone RadioLink.cpp only. No packet
    // grows: 0xA500 | PA index (0..3) | one-shot disarm reset request (bit 2).
    constexpr uint16_t POWER_CONTROL_MAGIC = 0xA500U;
    constexpr uint16_t POWER_RESET_FLAG = 0x0004U;
    // Bench test: keep adaptive level tracking, force every hardware setting to MIN.
    constexpr uint8_t POWER_LEVELS[] = {
        RF24_PA_MIN, RF24_PA_MIN, RF24_PA_MIN, RF24_PA_MIN
    };
    constexpr uint32_t POWER_WINDOW_MS = 200;
    constexpr uint8_t POWER_MIN_QUALITY = 70;
    constexpr uint32_t ACK_WARNING_MS = 100;
    constexpr uint32_t POWER_ARM_FRESH_MS = 300;
    constexpr uint32_t POWER_DISARM_CONFIRM_MS = 200;
    uint8_t powerLevel = 0, powerConsecutiveFailures = 0;
    uint32_t powerWindowMs = 0, powerAttempts = 0, powerSuccesses = 0, powerRetries = 0;
    bool powerResetPending = false, powerResetNeeded = true;
    bool powerHaveArmStatus = false, powerDroneArmed = false;
    uint32_t powerArmFcMs = 0, powerArmReceivedMs = 0;
    uint32_t powerArmSerial = 0, powerCheckedArmSerial = 0;
    bool powerArmOffTracked = false, powerDisarmConfirming = false;
    uint32_t powerDisarmSinceMs = 0;

    void resetPowerWindow(uint32_t now)
    {
        powerWindowMs = now;
        powerAttempts = powerSuccesses = powerRetries = 0;
    }

    void setPowerLevel(uint8_t level, uint32_t now)
    {
        if (level == powerLevel) return;
        powerLevel = level;
        radio.setPALevel(POWER_LEVELS[level]);
        resetPowerWindow(now);
    }

    void raisePowerLevel(uint8_t level, uint32_t now)
    {
        if (level <= powerLevel) return;
        // An unsuccessful MIN reset must not keep pulling the drone down
        // after this transmitter has already escalated to recover the link.
        powerResetPending = false;
        setPowerLevel(level, now);
    }

    void rememberPowerArmStatus(const RcProtocol::TuneTelemetryPacket& p, uint32_t now)
    {
        // Receipt alone does not make a repeated/older IMU snapshot fresh.
        if (powerHaveArmStatus && (p.fcMs == powerArmFcMs ||
            (int32_t(p.fcMs - powerArmFcMs) < 0 &&
             uint32_t(now - powerArmReceivedMs) < POWER_ARM_FRESH_MS))) return;
        powerHaveArmStatus = true;
        powerDroneArmed = (p.statusFlags & RcProtocol::STATE_ARMED) != 0;
        powerArmFcMs = p.fcMs;
        powerArmReceivedMs = now;
        ++powerArmSerial;
    }

    void preparePowerControl(const ControllerInputState& inputs)
    {
        if (inputs.armEnabled)
        {
            powerResetNeeded = true;
            powerResetPending = false;
            powerArmOffTracked = powerDisarmConfirming = false;
        }
        else if (!powerArmOffTracked)
        {
            powerArmOffTracked = true;
            powerDisarmConfirming = false;
            // Require new disarmed snapshots AFTER the switch went off.
            powerCheckedArmSerial = powerArmSerial;
        }
    }

    void updateAdaptivePower(uint32_t now, const ControllerInputState& inputs,
                             bool success, uint8_t retries)
    {
        ++powerAttempts;
        powerRetries += retries;
        if (success)
        {
            ++powerSuccesses;
            powerConsecutiveFailures = 0;
        }
        else if (powerConsecutiveFailures < 255) ++powerConsecutiveFailures;

        // Only completed RF exchanges are evidence for the PA controller.
        if (powerConsecutiveFailures >= 2)
        {
            raisePowerLevel(3, now);
            powerDisarmConfirming = false;
            resetPowerWindow(now);
            return;
        }

        if (uint32_t(now - powerWindowMs) >= POWER_WINDOW_MS)
        {
            if (powerAttempts >= 10)
            {
                // Same 60% delivery + 40% retry metric as the TFT, without
                // its one-second window or extra low-pass smoothing.
                const float successPercent = 100.0f * powerSuccesses / powerAttempts;
                const float retryPercent = 100.0f *
                    (1.0f - float(powerRetries) / (float(powerAttempts) * MAX_RETRY_COUNT));
                const float quality = successPercent * 0.60f + retryPercent * 0.40f;
                if (quality < POWER_MIN_QUALITY && powerLevel < 3)
                    raisePowerLevel(uint8_t(powerLevel + 1), now);
            }
            resetPowerWindow(now);
        }

        const bool armFresh = powerHaveArmStatus &&
            uint32_t(now - powerArmReceivedMs) < POWER_ARM_FRESH_MS;
        if (armFresh && powerDroneArmed)
        {
            powerResetNeeded = true;
            powerResetPending = false;
        }
        if (inputs.armEnabled || !armFresh || powerDroneArmed || !success)
        {
            powerDisarmConfirming = false;
            return;
        }
        if (!powerResetNeeded || powerCheckedArmSerial == powerArmSerial) return;
        powerCheckedArmSerial = powerArmSerial;
        if (!powerDisarmConfirming)
        {
            powerDisarmConfirming = true;
            powerDisarmSinceMs = now;
            return;
        }
        if (uint32_t(now - powerDisarmSinceMs) < POWER_DISARM_CONFIRM_MS) return;

        // Once per disarm cycle, with several advancing IMU1 confirmations.
        // The drone independently checks actual armed + the incoming switch.
        setPowerLevel(0, now);
        resetPowerWindow(now);
        powerResetPending = true;
        powerResetNeeded = powerDisarmConfirming = false;
    }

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

    void updateLinkDisplayStatistics(uint32_t now, bool success,
                                     uint8_t retries, RadioState& state)
    {
        // Raw ACK success and retry totals share one window. No smoothing,
        // retry penalty, or reset when the separate LINK/LOST logic changes.
        ++ackDisplayAttempts;
        if (success) ++ackDisplaySuccesses;
        retryDisplaySum += retries;
        if (uint32_t(now - retryDisplayWindowMs) < QUALITY_WINDOW_MS) return;
        state.ackSuccessPercent = static_cast<uint8_t>(
            (ackDisplaySuccesses * 100UL) / ackDisplayAttempts);
        state.retriesLastSecond = retryDisplaySum;
        state.linkStatsValid = true;
        ackDisplayAttempts = ackDisplaySuccesses = 0;
        retryDisplaySum = 0;
        retryDisplayWindowMs = now;
    }

    void updateLinkQuality(uint32_t now, RadioState& state)
    {
        if (!state.linkActive || now - state.lastAckMs >= LINK_LOST_TIMEOUT_MS)
        {
            state.linkActive = false;
            state.linkQualityPercent = 0;
            state.signalBars = 0;
            filteredQuality = 0.0f;
            qualityFilterInitialized = false;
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
        state.windFastValid=state.windDiagValid=false;
        state.windPending=RadioState::CompactStage{};
        state.windFastLocalMs=state.windDiagLocalMs=0;state.windFastId=0;
        state.posWaitDebugValid=false;state.posWaitDebugLocalMs=state.posWaitDebugIncomplete=0;
        state.posWaitDebugPending=RadioState::CompactStage{};state.posWaitDebug={};
        state.altitudeFusionDebugValid=false;state.altitudeFusionCaptureLocalMs=0;
        state.altitudeFusionSnapshotId=0;
        state.altitudeFusionPending=RadioState::CompactStage{};
        state.posFusionFastValid=state.posFusionGpsValid=state.posFusionDiagValid=state.posFusionAppliedValid=false;
        state.posFusionPending=RadioState::CompactStage{};
        state.posGpsCoordinatesValid=false;state.posGpsCoordinatesLocalMs=0;
        state.posGpsCoordinatesPending=RadioState::CompactStage{};
        state.positionDebugTelemetry=RcProtocol::PositionDebugSnapshot{};
        state.positionDebugTelemetryValid=state.positionTuneFromDebug=false;
        state.lastPositionDebugTelemetryMs=0;
        state.positionDebugPendingValid=false;state.positionDebugPendingMask=0;
        state.positionDebugPendingId=state.positionDebugSnapshotId=state.positionDebugSourceAgeMs=0;
        state.positionDebugPendingStartMs=0;
        state.positionDebugPartsReceived=state.positionDebugSnapshotsCompleted=0;
        state.rawHead=state.rawCount=state.rawMask=0;state.rawPending=state.rawHaveSequence=false;
        state.rawCompleted=state.rawMissing=state.rawIncomplete=state.rawMalformed=state.rawDuplicate=state.rawQueueDrops=state.rawUdpFails=0;
        state.rawLastMs=0;state.altTuneValid=false;
        state.positionDebugIncompleteSnapshots=state.positionDebugExpiredSnapshots=0;
        memset(state.positionDebugPendingBytes,0,sizeof(state.positionDebugPendingBytes));

        state.horizontal=RcProtocol::HorizontalTuneTelemetry{};state.horizontalValid=false;
        state.horizontalCaptureLocalMs=0;state.horizontalSnapshotId=0;state.horizontalPending=RadioState::CompactStage{};
        state.motionValid=state.gpsEpochValid=false;state.motionReceivedMs=0;
        state.epochHead=state.epochCount=state.qualityHead=0;state.epochQueueDropped=0;
        state.epochPending=RadioState::CompactStage{};
        for(auto& q:state.qualityCache)q=RadioState::QualityRecord{};
        state.gpsTuneValid=state.gpsDebugValid=state.pidAckValid=false;state.altitudeAckValid=false;
        state.pidAppliedRevision=0;state.gpsTuneCaptureMs=state.gpsDebugCaptureMs=0;
        state.gpsTune=RcProtocol::GpsTuneTelemetry{};state.gpsDebug=RcProtocol::GpsDebugTelemetry{};
        state.tunePending=RadioState::CompactStage{};state.debugPending=RadioState::CompactStage{};
        state.navigationTelemetry=RcProtocol::NavigationTelemetryPacket{};
        state.navigationTelemetryValid=false; state.lastNavigationTelemetryMs=0;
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
        if(state.uiReceived){
            const uint32_t gap=now-state.lastTelemetryTimeMs;
            state.uiMaxGapMs=max(state.uiMaxGapMs,gap);
        }
        ++state.uiReceived;
        if(!(p.flags&UI_ALT_VALID)) ++state.uiInvalidAlt;
        state.uiFcMs=p.fcMs;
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
        rememberPowerArmStatus(p, now);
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
        MotionTransport::cacheQuality(now,state);
        state.pendingGpsValid=state.pendingGpsTimeValid=false;
    }

    bool decodeCompactFragment(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& state) {
        using namespace RcProtocol;
        const bool fast=p.magic==GPS_TUNE_MAGIC;
        if(!fast&&p.magic!=GPS_DEBUG_MAGIC)return false;
        const uint8_t parts=fast?GPS_TUNE_PARTS:GPS_DEBUG_PARTS;
        const uint32_t ttl=fast?GPS_TUNE_FRESH_MS:GPS_DEBUG_FRESH_MS;
        if(p.part>=parts||uint32_t(p.age8Ms)*8>=ttl)return false;
        auto& pending=fast?state.tunePending:state.debugPending;
        const bool expired=!pending.active||uint32_t(now-pending.startMs)>=ttl;
        if(expired||p.snapshotId!=pending.id) {
            if(!expired&&int16_t(p.snapshotId-pending.id)<=0)return false;
            pending.id=p.snapshotId;pending.mask=0;pending.startMs=now;
            pending.captureMs=now-uint32_t(p.age8Ms)*8;pending.active=true;
        }
        const uint32_t capture=now-uint32_t(p.age8Ms)*8;
        if(int32_t(capture-pending.captureMs)<0)pending.captureMs=capture;
        if(uint32_t(now-pending.captureMs)>=ttl)return false;
        memcpy(pending.bytes+p.part*COMPACT_PART_BYTES,p.payload,COMPACT_PART_BYTES);
        pending.mask|=uint8_t(1u<<p.part);
        if(pending.mask!=uint8_t((1u<<parts)-1))return true;
        if(fast) {
            GpsTuneTelemetry complete{};memcpy(&complete,pending.bytes,sizeof(complete));
            if((complete.gpsQuality&~15U)||complete.originState>2||complete.originProgress>100||(complete.compassFlags&~31U))return false;
            if(TelemetryStatus::gpsTuneFresh(state,now)&&int32_t(complete.sequence-state.gpsTune.sequence)<=0)return true;
            state.gpsTune=complete;state.gpsTuneCaptureMs=pending.captureMs;state.gpsTuneValid=true;
        } else {
            GpsDebugTelemetry complete{};memcpy(&complete,pending.bytes,sizeof(complete));
            if(complete.reserved16||complete.reserved32[0]||complete.reserved32[1]||complete.reserved32[2])return false;
            if(TelemetryStatus::gpsDebugFresh(state,now)&&int32_t(complete.fcMs-state.gpsDebug.fcMs)<=0)return true;
            state.gpsDebug=complete;state.gpsDebugCaptureMs=pending.captureMs;state.gpsDebugValid=true;
        }
        return true;
    }
    bool acceptPidAck(const RcProtocol::PidConfigAckPacket& p,const ImuTuningState& t,RadioState& state) {
        using namespace RcProtocol;
        if(p.magic!=PID_CONFIG_ACK_MAGIC||p.revision!=t.pidRevision||p.flags||p.reserved)return false;
        const int16_t expected[]={
            toScaled(t.rollRateKp,RATE_KP_SCALE,0,10),toScaled(t.rollRateKi,RATE_KI_SCALE,0,100),
            toScaled(t.rollRateKd,RATE_KD_SCALE,0,.2),toScaled(t.rollAngleKp,ANGLE_KP_SCALE,0,15),
            toScaled(t.pitchRateKp,RATE_KP_SCALE,0,10),toScaled(t.pitchRateKi,RATE_KI_SCALE,0,100),
            toScaled(t.pitchRateKd,RATE_KD_SCALE,0,.2),toScaled(t.pitchAngleKp,ANGLE_KP_SCALE,0,15),
            toScaled(t.yawRateKp,RATE_KP_SCALE,0,10),toScaled(t.yawRateKi,RATE_KI_SCALE,0,100)};
        if(memcmp(&p.rollRateKp,expected,sizeof(expected)))return false;
        state.pidAckValid=true;state.pidAppliedRevision=p.revision;
        state.dronePidRevision=uint8_t(p.revision&255U);return true;
    }
    bool readTelemetry(uint32_t now, RadioState& state,
                       const PositionTuningState& tuning,
                       const ImuTuningState& imuTuning,
                       const AltitudeTuningState& altitudeTuning)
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
        if(magic==PosWaitDebug::MAGIC&&payloadSize==sizeof(PosWaitDebug::Fragment)){
            PosWaitDebug::Fragment p{};memcpy(&p,raw,sizeof(p));
            return PosWaitDebugTransport::accept(p,now,state);
        }
        if(magic==RcProtocol::ALT_CONFIG_ACK_MAGIC&&payloadSize==sizeof(RcProtocol::AltitudeConfigAckPacket)){
            RcProtocol::AltitudeConfigAckPacket p{};memcpy(&p,raw,sizeof(p));
            const auto& t=altitudeTuning;
            if(p.revision!=t.revision||p.kpPos!=t.kpPos||p.kpVel!=t.kpVel||
               p.kiVel!=t.kiVel||p.kdVel!=t.kdVel||p.piScale!=t.piScale||p.dScale!=t.dScale)return false;
            state.altitudeAckValid=true;state.altitudeAppliedRevision=p.revision;return true;
        }
        if (magic == RcProtocol::POSITION_CONFIG_ACK_MAGIC &&
            payloadSize == sizeof(RcProtocol::PositionConfigAckPacket))
        {
            RcProtocol::PositionConfigAckPacket ack {};
            memcpy(&ack, raw, sizeof(ack));
            state.posFusionApplied=ack;state.posFusionAppliedValid=true;state.posFusionAppliedLocalMs=now;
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

        if(magic==RcProtocol::GPS_RAW_MAGIC&&payloadSize==sizeof(RcProtocol::GpsRawFragment)){
            RcProtocol::GpsRawFragment packet;memcpy(&packet,raw,sizeof(packet));
            return RawTelemetryTransport::accept(packet,now,state);
        }
        if(magic==RcProtocol::ALT_FUSION_DEBUG_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)){
            RcProtocol::CompactTelemetryFragment packet;memcpy(&packet,raw,sizeof(packet));
            return AltitudeFusionTransport::accept(packet,now,state);
        }
        if(magic==RcProtocol::ALT_TUNE_MAGIC&&payloadSize==sizeof(RcProtocol::AltTunePacket)){
            RcProtocol::AltTunePacket packet;memcpy(&packet,raw,sizeof(packet));
            if(packet.flags&uint16_t(~15U))return false;
            state.altTune=packet;state.altTuneValid=true;state.altTuneLocalMs=now;return true;
        }
        if(magic==RcProtocol::POSITION_DEBUG_MAGIC&&payloadSize==sizeof(RcProtocol::PositionDebugPacket)){
            RcProtocol::PositionDebugPacket packet;memcpy(&packet,raw,sizeof(packet));
            return PositionDebugTransport::accept(packet,now,state);
        }
        if(magic==RcProtocol::POSITION_TUNE_MAGIC&&payloadSize==sizeof(RcProtocol::PositionTuneTelemetryPacket)){
            memcpy(&state.positionTuneTelemetry,raw,payloadSize);state.positionTuneFromDebug=false;
            state.positionTuneTelemetryValid=true;state.lastPositionTuneTelemetryMs=now;return true;
        }
        if(magic==RcProtocol::MOTION_TELEMETRY_MAGIC&&payloadSize==sizeof(RcProtocol::MotionTelemetryPacket)) {
            RcProtocol::MotionTelemetryPacket p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptMotion(p,now,state);
        }
        if(magic==WindTune::FAST_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)){
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptWindFast(p,now,state);
        }
        if(magic==WindTune::DIAG_MAGIC&&payloadSize==sizeof(WindTune::Diag)){
            WindTune::Diag p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptWindDiag(p,now,state);
        }
        if(magic==RcProtocol::POS_FUSION_FAST_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)){
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptPosFusionFast(p,now,state);
        }
        if(magic==RcProtocol::POS_GPS_COORDINATES_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)){
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptPosGpsCoordinates(p,now,state);
        }
        if(magic==RcProtocol::POS_FUSION_GPS_MAGIC&&payloadSize==sizeof(RcProtocol::PosFusionGps)){
            RcProtocol::PosFusionGps p{};memcpy(&p,raw,sizeof(p));
            if(uint32_t(p.sourceAge8Ms)*8>=1600||p.fixType>5||(p.accepted&~3U))return false;
            if(!state.posFusionGpsValid||uint32_t(now-state.posFusionGpsLocalMs)>=1600||
               int32_t(p.sampleMs-state.posFusionGps.sampleMs)>0){
                state.posFusionGps=p;state.posFusionGpsValid=true;
                state.posFusionGpsLocalMs=now-uint32_t(p.sourceAge8Ms)*8;
            }
            return true;
        }
        if(magic==RcProtocol::POS_FUSION_DIAG_MAGIC&&payloadSize==sizeof(RcProtocol::PosFusionDiag)){
            RcProtocol::PosFusionDiag p{};memcpy(&p,raw,sizeof(p));
            if(!state.posFusionDiagValid||int32_t(p.fcMs-state.posFusionDiag.fcMs)>0||
               uint32_t(now-state.posFusionDiagLocalMs)>=3500){
                state.posFusionDiag=p;state.posFusionDiagValid=true;state.posFusionDiagLocalMs=now;
            }
            return true;
        }
        if(magic==RcProtocol::HORIZONTAL_TUNE_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)) {
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptHorizontal(p,now,state);
        }
        if(magic==RcProtocol::GPS_EPOCH_MAGIC&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)) {
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptEpoch(p,now,state);
        }
        if(magic==RcProtocol::PID_CONFIG_ACK_MAGIC&&payloadSize==sizeof(RcProtocol::PidConfigAckPacket)) {
            RcProtocol::PidConfigAckPacket p{};memcpy(&p,raw,sizeof(p));
            acceptPidAck(p,imuTuning,state);return true;
        }
        if((magic==RcProtocol::GPS_TUNE_MAGIC||magic==RcProtocol::GPS_DEBUG_MAGIC)&&payloadSize==sizeof(RcProtocol::CompactTelemetryFragment)) {
            RcProtocol::CompactTelemetryFragment p{};memcpy(&p,raw,sizeof(p));
            return decodeCompactFragment(p,now,state);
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

    bool sendAltitudeConfig(const AltitudeTuningState& t){
        RcProtocol::AltitudeConfigPacket p{RcProtocol::ALT_CONFIG_MAGIC,t.revision,
            t.kpPos,t.kpVel,t.kiVel,t.kdVel,t.piScale,t.dScale};
        return radio.startWrite(&p,sizeof(p),false);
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

        return radio.startWrite(&packet, sizeof(packet),false);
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
        return radio.startWrite(&p, sizeof(p),false);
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

        txPacket.reserved = POWER_CONTROL_MAGIC | powerLevel |
            ((powerResetPending && !inputs.armEnabled) ? POWER_RESET_FLAG : 0U);
        txPacket.sequence = state.txSequence;
        if (!radio.startWrite(&txPacket, sizeof(txPacket),false)) return false;
        ++state.txSequence;
        return true;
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
    radio.setRetries(5, MAX_RETRY_COUNT); // 1.5 ms ARD for 32-byte ACK payloads
    radio.openWritingPipe(AppConfig::RADIO_ADDRESS);
    radio.stopListening();

    state.initialized = true;
    state.lastSendOk = false;
    state.linkActive = false;
    state.lastArc = 0;
    state.retriesLastSecond = 0;
    state.ackSuccessPercent = 0;
    state.linkStatsValid = false;
    state.radioPowerLevel = 0;
    state.linkQualityPercent = 0;
    state.signalBars = 0;
    state.txSequence = 0;
    state.txOkCount = 0;
    state.txFailCount = 0;
    state.lastSendTimeMs = 0;
    clearTelemetry(state);

    const uint32_t now = millis();
    powerLevel = powerConsecutiveFailures = 0;
    retryDisplayWindowMs = now;
    retryDisplaySum = 0;
    tx = PendingTx{};
    radio.clearStatusFlags();
    ackDisplayAttempts = ackDisplaySuccesses = 0;
    powerResetPending = false;
    powerResetNeeded = true;
    powerHaveArmStatus = powerDroneArmed = false;
    powerArmOffTracked = powerDisarmConfirming = false;
    powerArmFcMs = powerArmReceivedMs = powerArmSerial = powerCheckedArmSerial = 0;
    resetPowerWindow(now);
    lastPidSendMs = 0;
    lastPositionSendMs = 0;
    lastAltitudeSendMs = 0;
    filteredQuality = 0.0f;
    qualityFilterInitialized = false;
    resetQualityWindow(now);
    return true;
}

static void launchPacket(
    const ControlCommand& command,
    const ImuTuningState& imuTuning,
    const PositionTuningState& positionTuning,
    const AltitudeTuningState& altitudeTuning,
    const ControllerInputState& inputs,
    RadioState& state
)
{
    const uint32_t now = millis();
    preparePowerControl(inputs);
    tx.resetRequest = false;
    bool started=false, isRc=false;

    const bool disarmedForConfig = !inputs.armEnabled && !state.droneArmed &&
        !powerResetPending && !tx.lastWasConfig && state.rcStarts;
    const bool pidNeedsSend=!state.pidAckValid||state.pidAppliedRevision!=imuTuning.pidRevision;
    const bool pidRetryDue = now - lastPidSendMs >= PID_RESEND_INTERVAL_MS;

    const bool positionNeedsSend =
        positionTuning.positionRevision != state.dronePositionRevision;
    const bool positionRetryDue =
        now - lastPositionSendMs >= POSITION_RESEND_INTERVAL_MS;
    const bool positionRefreshDue =
        now - lastPositionSendMs >= POSITION_REFRESH_INTERVAL_MS;

    const bool pidRefreshDue=now-lastPidSendMs>=PID_REFRESH_INTERVAL_MS;
    if (disarmedForConfig && ((pidNeedsSend&&pidRetryDue)||(!pidNeedsSend&&pidRefreshDue)))
    {
        started = sendPidConfig(imuTuning);
        lastPidSendMs = now;
    }
    else if (disarmedForConfig &&
             ((positionNeedsSend && positionRetryDue) || positionRefreshDue))
    {
        started = sendPositionConfig(positionTuning);
        lastPositionSendMs = now;
    }
    else if(disarmedForConfig&&uint32_t(now-lastAltitudeSendMs)>=
        ((!state.altitudeAckValid||state.altitudeAppliedRevision!=altitudeTuning.revision)?200U:2000U))
    {
        started=sendAltitudeConfig(altitudeTuning);
        lastAltitudeSendMs=now;
    }
    else
    {
        isRc=true;
        tx.resetRequest = powerResetPending && !inputs.armEnabled;
        started = sendRcPacket(command, imuTuning, inputs, state);
    }
    if(!started){
        state.driverFault=true;
        ++state.driverErrors;
        radio.flush_tx();
        radio.clearStatusFlags();
        return;
    }
    const uint32_t us=micros();
    if(state.rcStarts || state.configStarts)
        state.txMaxGapUs=max(state.txMaxGapUs,uint32_t(us-tx.startedUs));
    tx.startedUs=us;
    tx.lastWasConfig=!isRc;
    tx.active=true;
    state.lastSendTimeMs=now;
    if(isRc) ++state.rcStarts;
    else ++state.configStarts;
}

static void finishPacket(RadioState& state,const ControllerInputState& inputs,
                         bool success,uint32_t now)
{
    state.lastSendOk=success;
    state.driverFault=false;
    state.lastArc = min(radio.getARC(), MAX_RETRY_COUNT);
    state.retryTotal+=state.lastArc;
    updateLinkDisplayStatistics(now, success, state.lastArc, state);
    windowPacketCount++;

    if (state.lastSendOk)
    {
        state.txOkCount++;
        windowSuccessCount++;
        state.linkActive = true;
        state.lastAckMs = now;
    }
    else
    {
        state.txFailCount++;
        state.lastArc = MAX_RETRY_COUNT;
    }

    windowRetrySum += state.lastArc;
    if (tx.resetRequest && success) powerResetPending = false;
    updateAdaptivePower(now, inputs, success, state.lastArc);
    state.radioPowerLevel = powerLevel;
}

void RadioLink::update(const ControlCommand& command, const ImuTuningState& imuTuning,
    const PositionTuningState& positionTuning, const AltitudeTuningState& altitudeTuning,
    const ControllerInputState& inputs, RadioState& state, bool launch)
{
    if(!state.initialized) return;
    if(tx.active){
        const uint8_t status=radio.update();
        const uint8_t result=status & (RF24_TX_DS | RF24_TX_DF);
        const uint32_t elapsed=micros()-tx.startedUs;
        if(result || elapsed>=TX_WATCHDOG_US){
            tx.active=false;
            state.txMaxCompletionUs=max(state.txMaxCompletionUs,elapsed);
            radio.clearStatusFlags();
            if(result!=RF24_TX_DS) radio.flush_tx();
            if(result==RF24_TX_DS || result==RF24_TX_DF){
                // A delayed poll cannot make an old ACK or telemetry fresh.
                const uint32_t stamp=state.lastSendTimeMs;
                finishPacket(state,inputs,result==RF24_TX_DS,stamp);
                const bool hasData=radio.available();
                if(result==RF24_TX_DS){
                    if(hasData) ++state.ackWithData;
                    else ++state.ackEmpty;
                }
                for(uint8_t i=0;hasData && i<3 && (i==0 || radio.available());++i){
                    if(readTelemetry(stamp,state,positionTuning,imuTuning,altitudeTuning))
                        state.lastPayloadMs=stamp;
                    else ++state.payloadRejected;
                }
            }else{
                // No terminal flag, or impossible flags (e.g. disconnected SPI).
                state.driverFault=true;
                ++state.driverErrors;
                radio.flush_rx();
            }
        }
    }
    const uint32_t now=millis();
    updateLinkQuality(now, state);
    state.ackWarning=state.linkActive && uint32_t(now-state.lastAckMs)>=ACK_WARNING_MS;
    if(launch){
        if(tx.active) ++state.missedSlots;
        else launchPacket(command,imuTuning,positionTuning,altitudeTuning,inputs,state);
    }

    if(state.rawPending&&uint32_t(now-state.rawStartMs)>=RcProtocol::GPS_RAW_TRANSFER_TIMEOUT_MS){
        if(state.rawMask&&state.rawMask!=15)++state.rawIncomplete;
        state.rawPending=false;state.rawMask=0;
    }
    if(state.altTuneValid&&uint32_t(now-state.altTuneLocalMs)>=500)state.altTuneValid=false;
    if (state.powerTelemetryValid &&
        uint32_t(now-state.lastPowerTelemetryTimeMs)>=RcProtocol::FAST_TELEMETRY_FRESH_MS)
        state.powerTelemetryValid=false;

    if (state.gpsTelemetryValid && uint32_t(now - state.lastGpsTelemetryTimeMs) > 1000)
        state.gpsTelemetryValid = false;
    if (state.magTelemetryValid && uint32_t(now - state.lastMagTelemetryTimeMs) >= RcProtocol::FAST_TELEMETRY_FRESH_MS)
        state.magTelemetryValid = false;

    if (state.telemetryValid && now - state.lastTelemetryTimeMs >= RcProtocol::FAST_TELEMETRY_FRESH_MS)
    {
        ++state.uiExpired;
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
