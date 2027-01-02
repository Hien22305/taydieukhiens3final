#pragma once

#include <Arduino.h>
#include "RcProtocol.h"
#include <math.h>
#include <string.h>

struct AxisState
{
    int raw = 0;
    int average = 0;
    int output = 0;
};

struct GimbalState
{
    AxisState gimbal1X;
    AxisState gimbal1Y;
    AxisState gimbal2X;
    AxisState gimbal2Y;
};

struct ControlCommand
{
    // Vận tốc Z mục tiêu -100...+100 cm/s.
    // Giữ tên throttleCommand để không phá UI/API cũ.
    int16_t throttleCommand = 0;
    int16_t yawRateDps10 = 0;
    int16_t pitchAngleCd = 0;
    int16_t rollAngleCd = 0;
};

// Toàn bộ tuning được giữ trong RAM ESP32-S3.
// Nút Save trên web ghi các giá trị này vào flash ESP32-S3 bằng Preferences.
struct ImuTuningState
{
    float rollMountOffsetDeg = -1.0f;
    float pitchMountOffsetDeg = 0.3f;
    uint16_t rthAltitudeM = 15;
    uint32_t revision = 0;

    // PID mặc định đang dùng trong FlightController STM32.
    float rollRateKp = 1.6f;
    float rollRateKi = 20.0f;
    float rollRateKd = 0.025f;
    float rollAngleKp = 5.0f;

    float pitchRateKp = 1.7f;
    float pitchRateKi = 20.0f;
    float pitchRateKd = 0.023f;
    float pitchAngleKp = 5.0f;

    float yawRateKp = 5.5f;
    float yawRateKi = 10.0f;

    // Tăng mỗi lần Apply/Save/Default để RadioLink gửi lại cấu hình.
    uint32_t pidRevision = 1;
};

struct AltitudeTuningState {
    float kpPos=0.3f,kpVel=3.0f,kiVel=5.0f,kdVel=.5f,piScale=1.0f,dScale=1.0f;
    uint32_t revision=1;
};
struct PositionTuningState
{
    float Kp_Pos_XY = 0.8f;
    float Kp_Vel_XY = 0.22f;
    float Kp_Pilot_Vel_XY = 0.22f;
    float Ki_Vel_XY = 0.05f;
    float Kd_Vel_XY = 0.0003f;
    float K_BRAKE_XY = 0.50f;

    uint32_t positionRevision = 1;
};
struct RadioState
{
    bool sdLogRequested=false;
    bool rthRequested=false;
    // Local diagnostics. None of these fields are part of the RF wire format.
    uint32_t txMaxGapUs=0, txMaxCompletionUs=0, missedSlots=0, lateSlots=0;
    uint32_t driverErrors=0, staleInputSlots=0, rcStarts=0, configStarts=0;
    uint32_t lastPayloadMs=0, inputMaxGapUs=0;
    uint32_t downSlots=0, downReceived=0, downMissed=0, payloadRejected=0;
    uint32_t downMaxGapMs=0, downHz=0;
    uint32_t rxSkipped=0,rxOpenMaxUs=0,rxLate=0,rxLateMiss=0,rxShort=0;
    uint32_t rxDeadline=0,rxPending=0,rxRecovered=0,rxPollGapUs=0,rxAfterTx=0;
    uint32_t rxHitUs=0,rxMissUs=0,rxCloseUs=0;
    uint32_t uiReceived=0, uiInvalidAlt=0, uiExpired=0, uiMaxGapMs=0, uiFcMs=0;
    uint16_t rcHz=0, inputHz=0;
    uint32_t adcAvgUs=0, adcMaxUs=0, inputOverruns=0;
    bool downWarning=false, driverFault=false;
    bool txPaused(uint32_t now) const {
        return (!rcStarts && !configStarts) || uint32_t(now-lastSendTimeMs)>=40;
    }
    RcProtocol::SdLogStatusPacket sd{};
    uint32_t sdReceivedMs=0;
    bool sdFresh(uint32_t now) const {
        return sd.magic==RcProtocol::SD_LOG_STATUS_MAGIC && uint32_t(now-sdReceivedMs)<1600U;
    }
    RcProtocol::MotionTelemetryPacket motion{};
    bool motionValid=false;uint32_t motionReceivedMs=0;
    RcProtocol::GpsTelemetryPacket gpsTelemetry{};
    bool gpsTelemetryValid=false;
    uint32_t gpsTelemetryReceivedMs=0, gpsReceived=0;
    bool gpsFresh(uint32_t now) const {
        return gpsTelemetryValid && gpsTelemetry.magic==RcProtocol::GPS_TELEMETRY_MAGIC &&
            uint32_t(now-gpsTelemetryReceivedMs)<RcProtocol::GPS_TELEMETRY_FRESH_MS;
    }
    bool pidAckValid=false;uint32_t pidAppliedRevision=0;
    bool altitudeAckValid=false;uint32_t altitudeAppliedRevision=0;

    bool initialized = false;
    bool lastSendOk = false;
    bool linkActive = false;
    uint8_t downPercent=0; // Received frames per scheduled return slot.
    bool linkStatsValid=false;
    uint8_t radioPowerLevel = 0; // Local transmitter: 0=MI, 1=LO, 2=HI, 3=MA
    uint8_t linkQualityPercent = 0; // FC reception, never inferred from ACKs
    RcProtocol::RcLinkReport rcReport{};
    uint32_t rcReportMs=0;
    bool rcKnown(uint32_t now) const {
        return rcReport.valid && now-rcReportMs<1000U;
    }
    bool rcStale(uint32_t now) const { return now-rcReportMs>=500U; }
    uint8_t signalBars = 0;
    uint32_t txSequence = 0;
    uint32_t txOkCount = 0;
    uint32_t txFailCount = 0;
    uint32_t lastSendTimeMs = 0;
    bool telemetryValid = false;
    bool tuneTelemetryValid = false;
    RcProtocol::TuneTelemetryPacket imuTelemetry{};
    uint16_t uiSensorFlags = 0;
    float droneGyroYawDps = 0.0f;
    uint8_t gpsSatellitesUsed = 0, gpsSatellitesView = 0, gpsFixType = 0;
    uint16_t gpsUiFlags = 0;

    float droneVelocityXCms = 0.0f;
    float droneVelocityYCms = 0.0f;
    bool dronePositionActive = false;
    bool droneFlowFresh = false;
    bool droneYawPaused = false;
    bool droneArmed = false;
    uint8_t dronePidRevision = 0;
    uint32_t dronePositionRevision = 0;
    uint8_t telemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;
    uint16_t droneFlowSequence = 0;
    uint32_t lastTelemetryTimeMs = 0;
    uint32_t lastTuneTelemetryTimeMs = 0;

    // Alias/biến cũ để các file UI hiện tại vẫn compile.
    uint16_t droneBatteryMillivolts = 0;
    uint16_t droneCurrentMilliamps = 0;
    int16_t dronePitchAngleCd = 0;
    int16_t droneRollAngleCd = 0;
    int16_t droneYawRateDps10 = 0;
    float dronePitchDeg = 0.0f;
    float droneRollDeg = 0.0f;
    float droneYawRateDps = 0.0f;
    float droneYawDeg = 0.0f;
    float droneActualPitchDeg = 0.0f;
    float droneActualRollDeg = 0.0f;
    float droneGyroPitchDps = 0.0f;
    float droneGyroRollDps = 0.0f;
    uint8_t droneStatusFlags = 0;

    float droneAltitudeEstimateCm = 0.0f;
    float droneTargetAltitudeCm = 0.0f;
    float droneVerticalVelocityCms = 0.0f;
    bool droneAltitudeHold = false;
    bool droneLaserHealthy = false;
    bool droneFlipFault = false;
    bool droneAltitudeDegraded = false;
};

enum class FlightMode : uint8_t
{
    AltitudeHold = 0,
    PositionHold = 1
};

struct ControllerInputState
{
    bool armEnabled = false;

    FlightMode flightMode =
        FlightMode::AltitudeHold;

    float batteryVoltage = 0.0f;
    uint8_t batteryPercent = 0;
};

struct ControllerState
{
    bool sdLogRequested=false;
    bool rthRequested=false;
    GimbalState gimbal;
    ControlCommand command;
    ImuTuningState imuTuning;
    PositionTuningState positionTuning;
    AltitudeTuningState altitudeTuning;
    RadioState radio;
    ControllerInputState inputs;
};

namespace MotionTransport {
inline bool acceptMotion(const RcProtocol::MotionTelemetryPacket& p,uint32_t now,RadioState& r) {
    using namespace RcProtocol;
    if(p.magic!=MOTION_TELEMETRY_MAGIC||(p.flags&0xE000U)||
       ((p.flags&(MOTION_SOURCE_GPS|MOTION_SOURCE_FLOW))!=MOTION_SOURCE_GPS&&
        (p.flags&(MOTION_SOURCE_GPS|MOTION_SOURCE_FLOW))!=MOTION_SOURCE_FLOW&&
        (p.flags&(MOTION_SOURCE_GPS|MOTION_SOURCE_FLOW))!=(MOTION_SOURCE_GPS|MOTION_SOURCE_FLOW))||
       ((p.flags&MOTION_DISTANCE_VALID)&&(p.distanceCm==UINT32_MAX||p.positionAgeMs==UINT16_MAX))||
       ((p.flags&MOTION_SPEED_VALID)&&(p.speedCms10==UINT16_MAX||p.speedAgeMs==UINT16_MAX))||
       ((p.flags&MOTION_HEADING_VALID)&&p.headingCd>=36000U)||
       ((p.flags&MOTION_BARO_VALID)&&p.baroCm==INT32_MIN))return false;
    if(r.motionValid&&uint32_t(now-r.motionReceivedMs)<MOTION_FRESH_MS&&
       int32_t(p.fcMs-r.motion.fcMs)<=0)return true;
    r.motion=p;r.motionReceivedMs=now;r.motionValid=true;return true;
}
}

namespace GpsTransport {
inline bool acceptGps(const RcProtocol::GpsTelemetryPacket& p, uint32_t now, RadioState& r) {
    using namespace RcProtocol;
    if (p.magic != GPS_TELEMETRY_MAGIC || (p.flags & 0xC000U)) return false;
    if ((p.flags & GPS_POSITION) &&
        (p.latE7 < -900000000L || p.latE7 > 900000000L ||
         p.lonE7 < -1800000000L || p.lonE7 > 1800000000L ||
         p.positionAge10Ms == 255U)) return false;
    if ((p.flags & GPS_ALTITUDE) && p.altitudeCm == INT32_MIN) return false;
    if (r.gpsTelemetryValid && uint32_t(now - r.gpsTelemetryReceivedMs) < GPS_TELEMETRY_FRESH_MS &&
        (int32_t(p.fcMs - r.gpsTelemetry.fcMs) < 0 ||
         (p.fcMs == r.gpsTelemetry.fcMs && p.sequence == r.gpsTelemetry.sequence))) return true;
    r.gpsTelemetry = p;
    r.gpsTelemetryReceivedMs = now;
    r.gpsTelemetryValid = true;
    ++r.gpsReceived;
    return true;
}
}

namespace TelemetryStatus {
inline bool uiFresh(const RadioState& r, uint32_t now) {
    return r.telemetryValid && uint32_t(now-r.lastTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline bool imuFresh(const RadioState& r, uint32_t now) {
    return r.tuneTelemetryValid && uint32_t(now-r.lastTuneTelemetryTimeMs)<RcProtocol::IMU_FRESH_MS;
}
inline bool groundConfirmed(const ControllerState& s, uint32_t now) {
    return !s.inputs.armEnabled && !s.radio.droneArmed &&
        s.radio.imuTelemetry.magic == RcProtocol::TUNE_TELEMETRY_MAGIC &&
        uint32_t(now-s.radio.lastTuneTelemetryTimeMs)<1600U;
}
}
