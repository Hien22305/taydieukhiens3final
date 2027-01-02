#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <string.h>

#include "TxConfig.h"
#include "RcProtocol.h"
#include "RadioLink.h"

namespace
{
    SPIClass nrfSpi(HSPI);
    RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);

    RcProtocol::RcPacket txPacket {};

    // Only a marked command opens a return window. Never wait for telemetry.
    struct PendingTx {
        bool active=false, grant=false, listening=false;
        bool configAllowed=false, received=false;
        uint32_t startedUs=0, rcStartedUs=0, rxOpenUs=0, lastPollUs=0;
    } tx;
    constexpr uint32_t TX_WATCHDOG_US=2300;
    constexpr uint32_t LINK_LOST_TIMEOUT_MS=300;
    // Four completed 500 ms buckets = 2 s sliding window (~100 DL slots at 50 Hz => 1%/packet).
    struct DlCheckpoint {
        uint32_t ms, slots, rx;
    } dlHistory[5]{};
    uint8_t dlHead=0, dlCount=0;

    const rf24_pa_dbm_e PA_LEVELS[4]={RF24_PA_MIN,RF24_PA_LOW,RF24_PA_HIGH,RF24_PA_MAX};
    uint8_t targetPowerLevel=1U, appliedPowerLevel=1U;
    uint8_t recentDlPercent=100U;
    bool recentDlValid=false;
    uint32_t bootMs=0, lastPaEvalMs=0, lastStepUpMs=0;
    uint8_t goodHalfSeconds=0;
    bool seenLink=false;

    // Must only be called while !tx.active && !tx.listening (CE == LOW, Standby-I).
    void syncHardwarePower(RadioState& state)
    {
        if(appliedPowerLevel!=targetPowerLevel){
            radio.setPALevel(PA_LEVELS[targetPowerLevel]);
            appliedPowerLevel=targetPowerLevel;
        }
        state.radioPowerLevel=appliedPowerLevel;
    }

    void evaluateAdaptivePower(uint32_t now,const ControllerInputState& inputs,RadioState& state)
    {
        if(state.linkActive)seenLink=true;

        // Fast attack: immediate jump to PA_MAX (3) on link loss, 500 ms startup search, or severe 500 ms drop.
        const bool lostOrSearching=!state.linkActive && (seenLink || uint32_t(now-bootMs)>=500U);
        const bool settledAfterStep=uint32_t(now-lastStepUpMs)>=500U;
        const bool severeDl=state.linkActive && settledAfterStep && recentDlValid && recentDlPercent<50U;
        const bool severeRc=state.linkActive && settledAfterStep &&
                            state.rcKnown(now) && state.linkQualityPercent<75U;
        if(lostOrSearching || severeDl || severeRc){
            if(targetPowerLevel<3U){
                targetPowerLevel=3U;
                lastStepUpMs=now;
            }
            lastPaEvalMs=now;
            goodHalfSeconds=0;
            return;
        }

        if(uint32_t(now-lastPaEvalMs)<500U)return;
        lastPaEvalMs=now;

        const bool weakDl=recentDlValid && recentDlPercent<80U;
        const bool weakRc=state.rcKnown(now) && state.linkQualityPercent<92U;
        if((weakDl || weakRc) && settledAfterStep){
            if(targetPowerLevel<3U){
                ++targetPowerLevel;
                lastStepUpMs=now;
            }
            goodHalfSeconds=0;
            return;
        }

        // Slow decay: never reduce TX power in flight / while ARM switch is enabled.
        if(inputs.armEnabled || state.droneArmed){
            goodHalfSeconds=0;
            return;
        }

        const bool calmLink=state.linkActive && state.linkStatsValid && dlCount>=5U &&
                            recentDlValid && recentDlPercent>=90U &&
                            state.rcKnown(now) && state.downPercent>=90U &&
                            state.linkQualityPercent>=98U;
        if(calmLink){
            if(targetPowerLevel>0U && ++goodHalfSeconds>=10U){ // 10 x 500 ms = 5.0 s continuous
                --targetPowerLevel;
                goodHalfSeconds=0;
            }
        }else{
            goodHalfSeconds=0;
        }
    }
    constexpr uint32_t PID_RESEND_INTERVAL_MS = 200;
    constexpr uint32_t PID_REFRESH_INTERVAL_MS = 2000;

    uint32_t lastPidSendMs = 0;
    uint32_t lastAltitudeSendMs=0;
    uint32_t lastPositionSendMs = 0;
    constexpr uint32_t POSITION_RESEND_INTERVAL_MS = 200;
    // Resend while disarmed even after ACK: a FC reboot loses runtime gains.
    constexpr uint32_t POSITION_REFRESH_INTERVAL_MS = 2000;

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

    bool acceptRcReport(const RcProtocol::RcLinkReport& p, uint32_t now, RadioState& state)
    {
        const uint32_t expected=uint32_t(p.received)+p.missing;
        if (p.targetLevel>3 || p.valid>1 || p.ageMs>=150U ||
            (p.valid && (!p.received || p.spanMs<1000U || p.spanMs>2000U))) return false;
        // Discard queued reports from an old session or a stalled return path.
        const uint32_t behind=state.txSequence-1U-p.lastSequence;
        if (behind>150U/AppConfig::RADIO_SEND_INTERVAL_MS) return true;
        if (state.rcReport.magic && now-state.rcReportMs<1000U &&
            int32_t(p.lastSequence-state.rcReport.lastSequence)<=0) return true;
        state.rcReport=p;
        state.rcReportMs=now;
        state.linkQualityPercent=p.valid ? (100U*p.received+expected/2)/expected : 0;
        state.signalBars=qualityToBars(state.linkQualityPercent);
        return true;
    }

    bool decodeUiTelemetry(const RcProtocol::UiTelemetryPacket& p,
        uint32_t now, RadioState& state)
    {
        using namespace RcProtocol;
        if (p.magic!=UI_TELEMETRY_MAGIC) return false;
        if(state.uiReceived && now-state.lastTelemetryTimeMs<1000U &&
           (int32_t(p.fcMs-state.uiFcMs)<0 ||
            (p.fcMs==state.uiFcMs && p.sequence==state.telemetrySequence)))return false;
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
    bool decodeTuneTelemetry(const RcProtocol::TuneTelemetryPacket& p,
        uint32_t now, RadioState& state)
    {
        using namespace RcProtocol;
        if (p.magic!=TUNE_TELEMETRY_MAGIC) return false;

        if(state.lastTuneTelemetryTimeMs && now-state.lastTuneTelemetryTimeMs<1000U &&
           (int32_t(p.fcMs-state.imuTelemetry.fcMs)<0 ||
            (p.fcMs==state.imuTelemetry.fcMs && p.sequence==state.tuneTelemetrySequence)))return false;
        state.imuTelemetry=p; // UI keeps the most recent IMU values.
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
        // Caller checked FIFO_STATUS before reading.
        // Fixed 32-byte frames. Shorter payloads are padded by RF24.
        uint8_t raw[32]{};
        radio.read(raw,sizeof(raw));
        uint32_t magic = 0;
        memcpy(&magic, raw, sizeof(magic));
        const uint8_t payloadSize = sizeof(raw);
        if (magic==RcProtocol::RC_LINK_MAGIC && payloadSize==sizeof(RcProtocol::RcLinkReport)) {
            RcProtocol::RcLinkReport report;
            memcpy(&report,raw,sizeof(report));
            return acceptRcReport(report,now,state);
        }
        if(magic==RcProtocol::SD_LOG_STATUS_MAGIC){
            RcProtocol::SdLogStatusPacket p{};
            memcpy(&p,raw,sizeof(p));
            if(p.state>RcProtocol::SD_LOG_ERROR ||
               (state.sdFresh(now) && int32_t(p.fcMs-state.sd.fcMs)<=0))return false;
            state.sd=p;
            state.sdReceivedMs=now;
            return true;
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

        if(magic==RcProtocol::MOTION_TELEMETRY_MAGIC&&payloadSize==sizeof(RcProtocol::MotionTelemetryPacket)) {
            RcProtocol::MotionTelemetryPacket p{};memcpy(&p,raw,sizeof(p));
            return MotionTransport::acceptMotion(p,now,state);
        }
        if (magic == RcProtocol::GPS_TELEMETRY_MAGIC &&
            payloadSize == sizeof(RcProtocol::GpsTelemetryPacket))
        {
            RcProtocol::GpsTelemetryPacket p{};
            memcpy(&p, raw, sizeof(p));
            return GpsTransport::acceptGps(p, now, state);
        }
        if(magic==RcProtocol::PID_CONFIG_ACK_MAGIC&&payloadSize==sizeof(RcProtocol::PidConfigAckPacket)) {
            RcProtocol::PidConfigAckPacket p{};memcpy(&p,raw,sizeof(p));
            acceptPidAck(p,imuTuning,state);return true;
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
        txPacket.controlFlags = state.sdLogRequested && !inputs.armEnabled && !state.droneArmed ? RcProtocol::CONTROL_FLAG_SD_LOG : 0;
        txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_PA_PRESENT |
            (uint16_t(state.radioPowerLevel & 3U) << RcProtocol::CONTROL_FLAG_PA_SHIFT);
        if (inputs.armEnabled)
        {
            txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_ARM_ENABLE;
        }

        if (inputs.flightMode == FlightMode::PositionHold)
        {
            txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_POSITION_HOLD;
        }
        if (state.rthRequested && inputs.armEnabled)
        {
            txPacket.controlFlags |= RcProtocol::CONTROL_FLAG_RTH;
        }

        txPacket.reserved = constrain(tuning.rthAltitudeM, static_cast<uint16_t>(3), static_cast<uint16_t>(50));
        if(tx.grant) txPacket.controlFlags|=RcProtocol::CONTROL_FLAG_REPLY_SLOT;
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
    // Verify RF_DR_LOW before enabling the link. Both ends require nRF24L01+.
    if(!radio.setDataRate(RF24_250KBPS) || radio.getDataRate()!=RF24_250KBPS){
        state.initialized=false;
        return false;
    }
    radio.setPALevel(RF24_PA_LOW);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAutoAck(false);
    radio.setRetries(0,0);
    radio.disableDynamicPayloads();
    radio.setPayloadSize(32);
    radio.openWritingPipe(RcProtocol::UPLINK);
    radio.openReadingPipe(1,RcProtocol::DOWNLINK);
    radio.txDelay=150; // RF24 settling guard, no ACK or retry wait.
    radio.stopListening();

    state = RadioState{};
    state.initialized = true;
    state.lastSendOk = false;
    state.linkActive = false;
    state.linkStatsValid=false;
    targetPowerLevel=appliedPowerLevel=1U;
    state.radioPowerLevel=1U;
    state.rxDeadline=state.rxPending=state.rxRecovered=state.rxPollGapUs=state.rxAfterTx=0;
    state.downSlots=state.downReceived=state.downMissed=state.downMaxGapMs=0;
    state.lastPayloadMs=state.downHz=state.downPercent=0;
    state.linkQualityPercent = 0;
    state.signalBars = 0;
    state.txSequence = 0;
    state.txOkCount = 0;
    state.txFailCount = 0;
    state.lastSendTimeMs = 0;

    const uint32_t startMs=millis();
    bootMs=lastPaEvalMs=lastStepUpMs=startMs;
    goodHalfSeconds=0;
    recentDlPercent=100U;
    recentDlValid=false;
    seenLink=false;
    dlHistory[0]={startMs,0U,0U};
    dlHead=0;
    dlCount=1U;
    tx=PendingTx{};
    radio.clearStatusFlags();
    lastPidSendMs = 0;
    lastPositionSendMs = 0;
    lastAltitudeSendMs = 0;
    state.rcReport={};
    state.rcReportMs=0;
    return true;
}

// Optional configuration uses idle time after an unmarked RC frame.
// The hardware TX result is local only. Applied settings still require FC receipts.
static void launchConfig(const ImuTuningState& imuTuning,
    const PositionTuningState& positionTuning, const AltitudeTuningState& altitudeTuning,
    const ControllerInputState& inputs, RadioState& state)
{
    if(inputs.armEnabled || state.droneArmed)return;
    const uint32_t now=millis();
    bool started=false;
    const bool pidNeedsSend=!state.pidAckValid||state.pidAppliedRevision!=imuTuning.pidRevision;
    const bool pidRetryDue = now - lastPidSendMs >= PID_RESEND_INTERVAL_MS;

    const bool positionNeedsSend =
        positionTuning.positionRevision != state.dronePositionRevision;
    const bool positionRetryDue =
        now - lastPositionSendMs >= POSITION_RESEND_INTERVAL_MS;
    const bool positionRefreshDue =
        now - lastPositionSendMs >= POSITION_REFRESH_INTERVAL_MS;

    const bool pidRefreshDue=now-lastPidSendMs>=PID_REFRESH_INTERVAL_MS;
    if ((pidNeedsSend&&pidRetryDue)||(!pidNeedsSend&&pidRefreshDue))
    {
        started = sendPidConfig(imuTuning);
        lastPidSendMs = now;
    }
    else if ((positionNeedsSend && positionRetryDue) || positionRefreshDue)
    {
        started = sendPositionConfig(positionTuning);
        lastPositionSendMs = now;
    }
    else if(uint32_t(now-lastAltitudeSendMs)>=
        ((!state.altitudeAckValid||state.altitudeAppliedRevision!=altitudeTuning.revision)?200U:2000U))
    {
        started=sendAltitudeConfig(altitudeTuning);
        lastAltitudeSendMs=now;
    }
    else return;
    if(started){
        ++state.configStarts;
        tx.startedUs=micros();
        tx.active=true;
    }else{
        state.driverFault=true;
        ++state.driverErrors;
        radio.flush_tx();
        radio.clearStatusFlags();
    }
}

static void launchRc(const ControlCommand& command,const ImuTuningState& tuning,
    const ControllerInputState& inputs,RadioState& state)
{
    syncHardwarePower(state);
    // Fixed 50 Hz return schedule (1 grant per 4 RC packets at 200 Hz).
    tx.grant=state.txSequence%4U==0;
    if(!sendRcPacket(command,tuning,inputs,state)){
        state.driverFault=true;
        ++state.driverErrors;
        radio.flush_tx();
        radio.clearStatusFlags();
        return;
    }
    const uint32_t us=micros();
    if(state.rcStarts)state.txMaxGapUs=max(state.txMaxGapUs,uint32_t(us-tx.rcStartedUs));
    tx.rcStartedUs=tx.startedUs=us;
    tx.active=true;
    tx.configAllowed=!tx.grant;
    state.lastSendTimeMs=millis();
    ++state.rcStarts;
}

static void accountWindow(RadioState& state,uint32_t closeUs)
{
    ++state.downSlots;
    if(tx.received)state.rxHitUs=tx.rxOpenUs;
    else {
        ++state.downMissed;
        state.rxMissUs=tx.rxOpenUs;
        state.rxCloseUs=closeUs;
        if(tx.rxOpenUs>=1900U)++state.rxLateMiss;
        if(state.rxCloseUs<5600U)++state.rxShort;
    }
}

bool RadioLink::awaitingReturnTurn(){return tx.active && tx.grant;}

void RadioLink::update(const ControlCommand& command, const ImuTuningState& imuTuning,
    const PositionTuningState& positionTuning, const AltitudeTuningState& altitudeTuning,
    const ControllerInputState& inputs, RadioState& state, bool launch)
{
    if(!state.initialized) return;
    if(tx.active){
        const uint8_t result=radio.update() & (RF24_TX_DS|RF24_TX_DF);
        const uint32_t elapsed=micros()-tx.startedUs;
        if(result || elapsed>=TX_WATCHDOG_US || launch){
            tx.active=false;
            state.txMaxCompletionUs=max(state.txMaxCompletionUs,elapsed);
            radio.clearStatusFlags();
            state.lastSendOk=result==RF24_TX_DS;
            state.driverFault=!state.lastSendOk;
            if(state.lastSendOk)++state.txOkCount;
            else {
                ++state.txFailCount;
                ++state.driverErrors;
                radio.flush_tx();
            }
            if(tx.grant){
                tx.grant=false;
                if(!launch && state.lastSendOk && elapsed<3100U){
                    radio.startListening();
                    // Time after the TX pulse at which startListening returned.
                    // This is a software timestamp, not measured RF readiness.
                    tx.lastPollUs=micros();
                    tx.rxOpenUs=tx.lastPollUs-tx.rcStartedUs;
                    state.rxOpenMaxUs=max(state.rxOpenMaxUs,tx.rxOpenUs);
                    if(tx.rxOpenUs>=1900U)++state.rxLate;
                    tx.listening=true;
                    tx.received=false;
                }else{
                    ++state.rxSkipped;
                    ++state.downSlots;
                    ++state.downMissed;
                }
            }
        }
    }
    const uint32_t now=millis();
    const uint32_t pollUs=micros();
    const uint32_t age=pollUs-tx.rcStartedUs;
    if(tx.listening){
        state.rxPollGapUs=max(state.rxPollGapUs,uint32_t(pollUs-tx.lastPollUs));
        tx.lastPollUs=pollUs;
        const bool deadline=age>=7000U;
        const bool closing=launch || age>=5650U;
        uint32_t closeUs=0;
        auto stopRx=[&](){
            radio.stopListening();
            tx.listening=false;
            closeUs=micros()-tx.rcStartedUs;
        };
        // RX FIFO survives PRX -> PTX. Start a due RC transmission before
        // any FIFO inspection. Keep the previous window's timing for stats.
        if(closing)stopRx();
        if(launch)launchRc(command,imuTuning,inputs,state);
        if(deadline)++state.rxDeadline;
        // One reply per grant. Bound work by the three hardware FIFO entries.
        for(unsigned i=0;i<3 && radio.available();++i){
            if(deadline && !i)++state.rxPending;
            if(launch && tx.active)++state.rxAfterTx;
            if(!readTelemetry(now,state,positionTuning,imuTuning,altitudeTuning)){
                ++state.payloadRejected;
                continue;
            }
            if(tx.received)continue;
            if(deadline)++state.rxRecovered;
            if(state.downReceived)
                state.downMaxGapMs=max(state.downMaxGapMs,uint32_t(now-state.lastPayloadMs));
            state.lastPayloadMs=now;
            ++state.downReceived;
            state.linkActive=true;
            tx.received=true;
            if(tx.listening)stopRx();
        }
        if(!tx.listening)accountWindow(state,closeUs);
    }else if(launch){
        launchRc(command,imuTuning,inputs,state);
    }
    if(now-state.lastPayloadMs>=LINK_LOST_TIMEOUT_MS)state.linkActive=false;
    state.downWarning=state.linkActive && now-state.lastPayloadMs>=150U;
    if(!state.rcKnown(now)){
        state.rcReport.valid=0;
        state.signalBars=0;
    }
    if(uint32_t(now-dlHistory[dlHead].ms)>=500U){
        const auto& prev=dlHistory[dlHead];
        const uint32_t stepSlots=state.downSlots-prev.slots;
        const uint32_t stepRx=state.downReceived-prev.rx;
        recentDlValid=stepSlots>=10U;
        if(recentDlValid)
            recentDlPercent=uint8_t((100U*stepRx+stepSlots/2U)/stepSlots);

        dlHead=uint8_t((dlHead+1U)%5U);
        dlHistory[dlHead]={now,state.downSlots,state.downReceived};
        if(dlCount<5U)++dlCount;
        const uint8_t oldestIdx=uint8_t((dlHead+5U-(dlCount-1U))%5U);
        const auto& base=dlHistory[oldestIdx];
        const uint32_t slots=state.downSlots-base.slots;
        const uint32_t received=state.downReceived-base.rx;
        const uint32_t span=now-base.ms;
        state.linkStatsValid=slots!=0U;
        state.downPercent=slots?uint8_t((100U*received+slots/2U)/slots):0U;
        state.downHz=span?(received*1000U+span/2U)/span:0U;
    }
    evaluateAdaptivePower(now,inputs,state);
    if(!tx.active && !tx.listening)syncHardwarePower(state);
    if(!launch && tx.configAllowed && !tx.active && age>=1600U && age<2400U){
        tx.configAllowed=false;
        launchConfig(imuTuning,positionTuning,altitudeTuning,inputs,state);
    }

    if (state.telemetryValid && now - state.lastTelemetryTimeMs >= RcProtocol::FAST_TELEMETRY_FRESH_MS)
    {
        ++state.uiExpired;
        state.telemetryValid = false;
    }

    if (
        state.tuneTelemetryValid &&
        now - state.lastTuneTelemetryTimeMs >= RcProtocol::IMU_FRESH_MS
    )
    {
        state.tuneTelemetryValid = false;
    }

    if (
        state.gpsTelemetryValid &&
        now - state.gpsTelemetryReceivedMs >= RcProtocol::GPS_TELEMETRY_FRESH_MS
    )
    {
        state.gpsTelemetryValid = false;
    }
}
