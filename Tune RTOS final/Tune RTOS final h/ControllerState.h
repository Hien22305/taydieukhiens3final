#pragma once

#include <Arduino.h>
#include "RcProtocol.h"
#include "PosWaitDebug.h"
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
    float rollMountOffsetDeg = 0.0f;
    float pitchMountOffsetDeg = 0.0f;
    uint32_t revision = 0;

    // PID mặc định đang dùng trong FlightController STM32.
    float rollRateKp = 1.6f;
    float rollRateKi = 20.0f;
    float rollRateKd = 0.039f;
    float rollAngleKp = 4.0f;

    float pitchRateKp = 1.6f;
    float pitchRateKi = 20.0f;
    float pitchRateKd = 0.039f;
    float pitchAngleKp = 4.0f;

    float yawRateKp = 1.5f;
    float yawRateKi = 7.0f;

    // Tăng mỗi lần Apply/Save/Default để RadioLink gửi lại cấu hình.
    uint32_t pidRevision = 1;
};

struct AltitudeTuningState {
    float kpPos=4.5f,kpVel=3.5f,kiVel=7.0f,kdVel=.6f,piScale=.8f,dScale=2.0f;
    uint32_t revision=1;
};
struct PositionTuningState
{
    float Kp_Pos_XY = 0.22f;
    float Kp_Vel_XY = 0.20f;
    float Kp_Pilot_Vel_XY = 0.30f;
    float Ki_Vel_XY = 0.000f;
    float Kd_Vel_XY = 0.000f;
    float K_BRAKE_XY = 0.50f;

    uint32_t positionRevision = 1;
};
struct RadioState
{
    bool tuneRequested=false;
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
    struct CompactStage {
        uint8_t bytes[120]{};uint16_t id=0;uint8_t mask=0;
        uint32_t startMs=0,captureMs=0;bool active=false;
    };
    RcProtocol::MotionTelemetryPacket motion{};
    bool motionValid=false;uint32_t motionReceivedMs=0;
    CompactStage horizontalPending;
    CompactStage posWaitDebugPending;
    PosWaitDebug::Snapshot posWaitDebug{};
    bool posWaitDebugValid=false;
    uint32_t posWaitDebugLocalMs=0,posWaitDebugIncomplete=0;
    RcProtocol::HorizontalTuneTelemetry horizontal{};
    bool horizontalValid=false;uint32_t horizontalCaptureLocalMs=0;
    uint16_t horizontalSnapshotId=0;
    RcProtocol::PosFusionFast posFusionFast{};
    WindTune::Fast windFast{};
    WindTune::Diag windDiag{};
    CompactStage windPending;
    bool windFastValid=false,windDiagValid=false;
    uint16_t windFastId=0;
    uint32_t windFastLocalMs=0,windDiagLocalMs=0;
    RcProtocol::PosFusionGps posFusionGps{};
    RcProtocol::PosFusionDiag posFusionDiag{};
    RcProtocol::BaroSurveySnapshot baroSurvey{};
    CompactStage baroSurveyPending;
    bool baroSurveyValid=false;
    uint32_t baroSurveyLocalMs=0;
    RcProtocol::AltitudeFusionDebug altitudeFusionDebug{};
    CompactStage altitudeFusionPending;
    bool altitudeFusionDebugValid=false;
    uint32_t altitudeFusionCaptureLocalMs=0;
    uint16_t altitudeFusionSnapshotId=0;
    CompactStage posFusionPending;
    RcProtocol::PosGpsCoordinates posGpsCoordinates{};
    CompactStage posGpsCoordinatesPending;
    bool posGpsCoordinatesValid=false;
    uint32_t posGpsCoordinatesLocalMs=0,posGpsDiagnosticsLocalMs=0;
    bool posFusionFastValid=false,posFusionGpsValid=false,posFusionDiagValid=false;
    uint32_t posFusionFastLocalMs=0,posFusionGpsLocalMs=0,posFusionDiagLocalMs=0;
    uint16_t posFusionFastId=0;
    RcProtocol::PositionConfigAckPacket posFusionApplied{};
    bool posFusionAppliedValid=false;uint32_t posFusionAppliedLocalMs=0;
    bool pidAckValid=false;uint32_t pidAppliedRevision=0;
    bool altitudeAckValid=false;uint32_t altitudeAppliedRevision=0;

    RcProtocol::AltTunePacket altTune{};bool altTuneValid=false;uint32_t altTuneLocalMs=0;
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
    // GPS39: keep complete snapshots separate from the two pending GPS halves.
    RcProtocol::TuneTelemetryPacket imuTelemetry{};
    RcProtocol::GpsExtendedTelemetryPacket gpsExtendedTelemetry{};
    bool gpsExtendedValid=false;
    uint32_t gpsExtendedReceivedMs=0;
    RcProtocol::GpsTimeTelemetryPacket gpsTimeTelemetry{};
    RcProtocol::GpsTelemetryPacket pendingGpsTelemetry{};
    RcProtocol::GpsTimeTelemetryPacket pendingGpsTimeTelemetry{};
    RcProtocol::GpsExtendedTelemetryPacket pendingGpsExtendedTelemetry{};
    bool pendingGpsExtendedValid = false;
    uint32_t pendingGpsExtendedReceivedMs = 0;
    bool pendingGpsValid = false, pendingGpsTimeValid = false;
    uint32_t pendingGpsReceivedMs = 0, pendingGpsTimeReceivedMs = 0;
    uint32_t gpsDataReceivedMs = 0;
    uint16_t uiSensorFlags = 0;
    float droneGyroYawDps = 0.0f;
    RcProtocol::GpsTelemetryPacket gpsTelemetry{};
    bool gpsTelemetryValid = false;
    uint32_t lastGpsTelemetryTimeMs = 0;
    uint8_t gpsSatellitesUsed = 0, gpsSatellitesView = 0, gpsFixType = 0;
    uint16_t gpsUiFlags = 0;

    int16_t droneRawFlowVelXAt1m = 0;
    int16_t droneRawFlowVelYAt1m = 0;
    float droneHeightCm = 0.0f;
    // MTF velocity after height + gyro compensation.
    float droneVelocityRawXCms = 0.0f;
    float droneVelocityRawYCms = 0.0f;

    // Horizontal acceleration from IMU after gravity/bias removal.
    float droneImuAccelXCms2 = 0.0f;
    float droneImuAccelYCms2 = 0.0f;

    // Fused velocity used by the controller.
    float droneVelocityXCms = 0.0f;
    float droneVelocityYCms = 0.0f;
    float dronePositionXCm = 0.0f;
    float dronePositionYCm = 0.0f;
    float droneTargetPositionXCm = 0.0f;
    float droneTargetPositionYCm = 0.0f;
    float dronePositionErrorXCm = 0.0f;
    float dronePositionErrorYCm = 0.0f;
    float droneTargetVelocityXCms = 0.0f;
    float droneTargetVelocityYCms = 0.0f;
    float droneVelocityErrorXCms = 0.0f;
    float droneVelocityErrorYCms = 0.0f;
    float dronePitchCommandDeg = 0.0f;
    float droneRollCommandDeg = 0.0f;
    uint8_t dronePositionPhase = 0;
    bool dronePositionRequested = false;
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
    int16_t droneRawFlowX = 0;
    int16_t droneRawFlowY = 0;
    int16_t droneCorrectedFlowX = 0;
    int16_t droneCorrectedFlowY = 0;
    uint8_t droneFlowQuality = 0;
    uint8_t droneRangeQuality = 0;
    uint8_t droneFlowDtMs = 0;

    // Tune telemetry v6: dữ liệu trực tiếp từ drone.
    float droneActualPitchDeg = 0.0f;
    float droneActualRollDeg = 0.0f;
    float droneGyroPitchDps = 0.0f;
    float droneGyroRollDps = 0.0f;
    uint8_t droneMotor1 = 0;
    uint8_t droneMotor2 = 0;
    uint8_t droneMotor3 = 0;
    uint8_t droneMotor4 = 0;
    uint8_t droneStatusFlags = 0;

    float droneLaserFilteredCm = 0.0f;
    float droneAltitudeEstimateCm = 0.0f;
    float droneTargetAltitudeCm = 0.0f;
    float droneVerticalVelocityCms = 0.0f;
    float droneTargetVelocitySmoothedCms = 0.0f;
    float droneVerticalAccelerationCms2 = 0.0f;
    float droneVelocityIntegralUs = 0.0f;
    float droneAltitudeCorrectionUs = 0.0f;
    float droneBaseThrottleUs = 0.0f;
    float droneHoverThrottleUs = 0.0f;
    float droneBaroAltitudeCm = 0.0f;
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
    bool tuneRequested=false;
    GimbalState gimbal;
    ControlCommand command;
    ImuTuningState imuTuning;
    PositionTuningState positionTuning;
    AltitudeTuningState altitudeTuning;
    RadioState radio;
    ControllerInputState inputs;
};

// Debug transport has no TFT/control ownership. Commit only a complete event.
namespace AltitudeFusionTransport {

inline bool acceptSurvey(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace RcProtocol;
    const uint8_t part=p.part&0x7fU;
    if(part>=BARO_SURVEY_PARTS||uint32_t(p.age8Ms)*8>=BARO_SURVEY_TTL_MS)return false;
    auto& b=r.baroSurveyPending;
    if(r.baroSurveyValid&&uint32_t(now-r.baroSurveyLocalMs)<BARO_SURVEY_TTL_MS&&
       int16_t(p.snapshotId-uint16_t(r.baroSurvey.sequence))<=0)return false;
    if(!b.active||uint32_t(now-b.startMs)>=BARO_SURVEY_TTL_MS||b.id!=p.snapshotId){
        if(b.active&&uint32_t(now-b.startMs)<BARO_SURVEY_TTL_MS&&int16_t(p.snapshotId-b.id)<0)return false;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    const uint8_t bit=uint8_t(1U<<part);const unsigned offset=24U*part;
    if(b.mask&bit)return memcmp(b.bytes+offset,p.payload,24)==0;
    memcpy(b.bytes+offset,p.payload,24);b.mask|=bit;
    if(b.mask!=7)return true;
    BaroSurveySnapshot v;memcpy(&v,b.bytes,sizeof(v));b.active=false;
    if(uint32_t(now-b.captureMs)>=BARO_SURVEY_TTL_MS||!v.sequence||uint16_t(v.sequence)!=p.snapshotId||
       !isfinite(v.pressureHpa)||v.pressureHpa<300||v.pressureHpa>1200||
       !isfinite(v.groundHpa)||v.groundHpa<300||v.groundHpa>1200||(v.flags&~2047U)||v.phase>2)return false;
    r.baroSurvey=v;r.baroSurveyValid=true;r.baroSurveyLocalMs=b.captureMs;return true;
}

inline bool accept(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace RcProtocol;
    if(p.magic==ALT_FUSION_DEBUG_MAGIC&&(p.part&0x80U))return acceptSurvey(p,now,r);
    if(p.magic!=ALT_FUSION_DEBUG_MAGIC||p.part>=ALT_FUSION_DEBUG_PARTS||
       uint32_t(p.age8Ms)*8>=ALT_FUSION_DEBUG_FRESH_MS)return false;
    const bool fresh=r.altitudeFusionDebugValid&&
        uint32_t(now-r.altitudeFusionCaptureLocalMs)<ALT_FUSION_DEBUG_FRESH_MS;
    if(fresh&&p.snapshotId==r.altitudeFusionSnapshotId)return true; // no TTL refresh
    if(fresh&&int16_t(p.snapshotId-r.altitudeFusionSnapshotId)<0)return false;
    auto& b=r.altitudeFusionPending;
    if(!b.active||uint32_t(now-b.startMs)>=ALT_FUSION_DEBUG_TRANSFER_MS||p.snapshotId!=b.id){
        if(b.active&&uint32_t(now-b.startMs)<ALT_FUSION_DEBUG_TRANSFER_MS&&
           int16_t(p.snapshotId-b.id)<0)return false;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    const uint8_t bit=uint8_t(1U<<p.part);
    const unsigned offset=unsigned(p.part)*COMPACT_PART_BYTES;
    if(b.mask&bit)return memcmp(b.bytes+offset,p.payload,COMPACT_PART_BYTES)==0;
    memcpy(b.bytes+offset,p.payload,COMPACT_PART_BYTES);b.mask|=bit;
    if(b.mask!=uint8_t((1U<<ALT_FUSION_DEBUG_PARTS)-1U))return true;
    AltitudeFusionDebug value;memcpy(&value,b.bytes,sizeof(value));b.active=false;
    if(uint32_t(now-b.captureMs)>=ALT_FUSION_DEBUG_FRESH_MS||!value.sequence||
       value.predictionValid>1||value.posState>4||(value.zSourceFlags&~31U)||
       uint32_t(value.motionCaptureMs-value.captureMs)>=60U||(value.status&15)>6||
       (value.status>>4)<1||(value.status>>4)>4||
       int32_t(value.coreUs-value.sampleUs)<0||uint32_t(value.coreUs-value.sampleUs)>30000)return false;
    for(unsigned i=0;i<3;++i)
        if(!isfinite(value.before[i])||!isfinite(value.after[i])||!isfinite(value.gain[i]))return false;
    for(float v:value.delayedOutput)if(!isfinite(v))return false;
    if(!isfinite(value.variance[0])||value.variance[0]<=0||
       !isfinite(value.variance[1])||value.variance[1]<=0||
       (!isnan(value.variance[2])&&(!isfinite(value.variance[2])||value.variance[2]<=0))||
       !isfinite(value.measurementM)||!isfinite(value.innovationM)||isnan(value.testRatio)||
       value.testRatio<0)return false;
    if(value.predictionValid&&(!isfinite(value.accelerationZ)||!isfinite(value.accelBiasZ)))return false;
    if(fresh&&int32_t(value.sequence-r.altitudeFusionDebug.sequence)<=0)return false;
    r.altitudeFusionDebug=value;r.altitudeFusionDebugValid=true;
    r.altitudeFusionCaptureLocalMs=b.captureMs;r.altitudeFusionSnapshotId=p.snapshotId;
    return true;
}
}

// Common decoders are shared byte-for-byte by GPS and MTF profiles.
namespace MotionTransport {
inline bool acceptWindFast(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace WindTune;
    if(p.magic!=FAST_MAGIC||p.part>=PARTS||uint32_t(p.age8Ms)*8>=FRESH_MS)return false;
    const bool recent=r.windFastValid&&uint32_t(now-r.windFastLocalMs)<FRESH_MS;
    if(recent&&int16_t(p.snapshotId-r.windFastId)<=0)return true;
    auto& b=r.windPending;
    const bool expired=!b.active||uint32_t(now-b.startMs)>=TRANSFER_MS;
    if(expired||p.snapshotId!=b.id){
        if(!expired&&int16_t(p.snapshotId-b.id)<0)return true;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    if(uint32_t(now-b.captureMs)>=FRESH_MS){b.active=false;return false;}
    if(b.mask&0x80U)return false; // conflicting duplicate poisons this ID until timeout/new ID
    const uint8_t bit=uint8_t(1U<<p.part);
    if(b.mask&bit){
        const bool same=memcmp(b.bytes+p.part*PART_BYTES,p.payload,PART_BYTES)==0;
        if(!same)b.mask=0x80U;
        return same;
    }
    memcpy(b.bytes+p.part*PART_BYTES,p.payload,PART_BYTES);b.mask|=bit;
    if(b.mask!=3)return true;
    Fast value{};memcpy(&value,b.bytes,sizeof(value));b.active=false;
    if(recent&&int32_t(value.sampleUs-r.windFast.sampleUs)<=0)return true;
    if(((value.flags&BARO_OK)&&!isfinite(value.baroHeightM))||
       ((value.flags&ATTITUDE_OK)&&(value.eulerCd[0]==INT16_MIN||value.eulerCd[1]==INT16_MIN||
         value.eulerCd[2]==INT16_MIN)))return false;
    if(r.windFastValid&&!recent&&int32_t(value.sampleUs-r.windFast.sampleUs)<0)r.windDiagValid=false;
    r.windFast=value;r.windFastValid=true;r.windFastLocalMs=b.captureMs;r.windFastId=p.snapshotId;
    return true;
}
inline bool acceptWindDiag(const WindTune::Diag& p,uint32_t now,RadioState& r){
    if(p.magic!=WindTune::DIAG_MAGIC)return false;
    if(!isfinite(p.windVariance[0])||!isfinite(p.windVariance[1])||
       p.windVariance[0]<0||p.windVariance[1]<0)return false;
    if(r.windDiagValid&&uint32_t(now-r.windDiagLocalMs)<WindTune::DIAG_FRESH_MS&&
       p.session==r.windDiag.session&&int32_t(p.sampleUs-r.windDiag.sampleUs)<=0)return true;
    r.windDiag=p;r.windDiagValid=true;r.windDiagLocalMs=now;return true;
}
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
inline bool acceptPosGpsCoordinates(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace RcProtocol;
    if(p.magic!=POS_GPS_COORDINATES_MAGIC||p.part>=POS_GPS_COORDINATES_PARTS||uint32_t(p.age8Ms)*8>=600)return false;
    auto& b=r.posGpsCoordinatesPending;
    if(!b.active||uint32_t(now-b.startMs)>=600||p.snapshotId!=b.id){
        if(b.active&&uint32_t(now-b.startMs)<600&&int16_t(p.snapshotId-b.id)<0)return false;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    const uint8_t bit=uint8_t(1U<<p.part);
    if(b.mask&bit)return true;
    memcpy(b.bytes+uint16_t(p.part)*COMPACT_PART_BYTES,p.payload,COMPACT_PART_BYTES);
    b.mask|=bit;if(b.mask!=7)return true;
    PosGpsCoordinates value;memcpy(&value,b.bytes,sizeof(value));b.active=false;
    const auto& g=value.gps;
    const bool diagnosticV1=value.reserved[0]==1;
    const uint32_t sourceAge=uint32_t(now-b.captureMs)+(diagnosticV1?
        uint32_t(value.fcMs-g.sampleMs):uint32_t(g.sourceAge8Ms)*8);
    if((!diagnosticV1&&sourceAge>=1600)||g.magic!=POS_FUSION_GPS_MAGIC||g.fixType>5||(g.accepted&~3U)||
       value.latE7< -900000000||value.latE7>900000000||
       value.lonE7< -1800000000||value.lonE7>1800000000||value.frameHeadingCd>=36000)return false;
    if(value.reserved[0]>1)return false;
    for(unsigned i=1;i<sizeof(value.reserved);++i)if(value.reserved[i])return false;
    if(diagnosticV1&&r.posGpsCoordinatesValid&&
       uint32_t(now-r.posGpsDiagnosticsLocalMs)<1600&&
       int32_t(value.fcMs-r.posGpsCoordinates.fcMs)<=0)return true;
    const bool fresh=r.posGpsCoordinatesValid&&uint32_t(now-r.posGpsCoordinatesLocalMs)<1600;
    if(!diagnosticV1&&fresh&&value.session==r.posGpsCoordinates.session&&
       int32_t(g.sampleMs-r.posGpsCoordinates.gps.sampleMs)<=0)return true;
    if(fresh&&value.session!=r.posGpsCoordinates.session&&
       int32_t(value.fcMs-r.posGpsCoordinates.fcMs)<=0)return true;
    r.posGpsCoordinates=value;r.posGpsCoordinatesValid=true;
    r.posGpsCoordinatesLocalMs=now-sourceAge;
    r.posGpsDiagnosticsLocalMs=b.captureMs;
    // Publish transformed and original coordinates together; never mixed epochs.
    if(g.sequence&&g.sampleMs){
        r.posFusionGps=g;r.posFusionGpsValid=true;r.posFusionGpsLocalMs=now-sourceAge;
    }
    return true;
}
inline bool acceptPosFusionFast(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace RcProtocol;
    if(p.magic!=POS_FUSION_FAST_MAGIC||p.part>=2||uint32_t(p.age8Ms)*8>=400)return false;
    auto& b=r.posFusionPending;
    if(!b.active||uint32_t(now-b.startMs)>=250||p.snapshotId!=b.id){
        if(b.active&&uint32_t(now-b.startMs)<250&&int16_t(p.snapshotId-b.id)<0)return false;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    const uint32_t capture=now-uint32_t(p.age8Ms)*8;
    if(int32_t(capture-b.captureMs)<0)b.captureMs=capture;
    memcpy(b.bytes+uint16_t(p.part)*COMPACT_PART_BYTES,p.payload,COMPACT_PART_BYTES);
    b.mask|=uint8_t(1U<<p.part);if(b.mask!=3)return true;
    PosFusionFast value;memcpy(&value,b.bytes,sizeof(value));b.active=false;
    if(uint32_t(now-b.captureMs)>=400||(value.phaseReasons>>13)>5||
       (value.headingCd!=UINT16_MAX&&value.headingCd>=36000))return false;
    if(!r.posFusionFastValid||uint32_t(now-r.posFusionFastLocalMs)>=400||
       int32_t(value.fcMs-r.posFusionFast.fcMs)>0){
        r.posFusionFast=value;r.posFusionFastValid=true;r.posFusionFastLocalMs=b.captureMs;
        r.posFusionFastId=p.snapshotId;
    }
    return true;
}
inline bool acceptHorizontal(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r){
    using namespace RcProtocol;
    if(p.magic!=HORIZONTAL_TUNE_MAGIC||p.part>=HORIZONTAL_TUNE_PARTS||uint32_t(p.age8Ms)*8>=800)return false;
    auto& b=r.horizontalPending;
    if(!b.active||uint32_t(now-b.startMs)>=500||p.snapshotId!=b.id){
        if(b.active&&uint32_t(now-b.startMs)<500&&int16_t(p.snapshotId-b.id)<0)return false;
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8;
    }
    memcpy(b.bytes+uint16_t(p.part)*COMPACT_PART_BYTES,p.payload,COMPACT_PART_BYTES);
    b.mask|=uint8_t(1U<<p.part);
    if(b.mask!=uint8_t((1U<<HORIZONTAL_TUNE_PARTS)-1))return true;
    HorizontalTuneTelemetry value;memcpy(&value,b.bytes,sizeof(value));
    if(uint32_t(now-b.captureMs)>=800){b.active=false;return false;}
    if(!r.horizontalValid||uint32_t(now-r.horizontalCaptureLocalMs)>=800||int32_t(value.fcMs-r.horizontal.fcMs)>0){
        r.horizontal=value;r.horizontalValid=true;r.horizontalCaptureLocalMs=b.captureMs;r.horizontalSnapshotId=p.snapshotId;
    }
    b.active=false;return true;
}
}

// Shared by TFT and UDP so both consumers reject stale/invalid sources.
namespace TelemetryStatus {
inline bool uiFresh(const RadioState& r, uint32_t now) {
    return r.telemetryValid && uint32_t(now-r.lastTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline bool imuFresh(const RadioState& r, uint32_t now) {
    return r.tuneTelemetryValid && uint32_t(now-r.lastTuneTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline bool gpsFresh(const RadioState& r, uint32_t now) {
    return r.gpsTelemetryValid && uint32_t(now-r.lastGpsTelemetryTimeMs)<RcProtocol::GPS_TELEMETRY_FRESH_MS;
}
inline uint16_t gpsFlags(const RadioState& r, uint32_t now) {
    if (!gpsFresh(r,now) || uint32_t(now-r.lastGpsTelemetryTimeMs)>=r.gpsTimeTelemetry.validForMs) return 0;
    return r.gpsTelemetry.flags;
}
// Native fields only belong to the currently committed GPS pair. Never reuse
// an older vector/accuracy with a newer position or a stale source TTL.
inline uint16_t gpsExtendedFlags(const RadioState& r,uint32_t now) {
    const uint16_t f=gpsFlags(r,now);
    if ((f & (RcProtocol::GPS_FIX|RcProtocol::GPS_UBX)) !=
            (RcProtocol::GPS_FIX|RcProtocol::GPS_UBX) ||
        !r.gpsExtendedValid || !gpsFresh(r,now) ||
        uint32_t(now-r.gpsExtendedReceivedMs)>=RcProtocol::GPS_TELEMETRY_FRESH_MS ||
        r.gpsExtendedTelemetry.snapshotId!=r.gpsTelemetry.snapshotId) return 0;
    uint16_t ef = f & r.gpsExtendedTelemetry.flags &
        (RcProtocol::GPS_NED_VELOCITY|RcProtocol::GPS_ACCURACY);
    if (!(f & RcProtocol::GPS_SPEED)) ef &= uint16_t(~RcProtocol::GPS_NED_VELOCITY);
    if (!(f & RcProtocol::GPS_POSITION)) ef &= uint16_t(~RcProtocol::GPS_ACCURACY);
    return ef;
}
inline bool motionFresh(const RadioState& r,uint32_t now) {
    return r.motionValid&&uint32_t(now-r.motionReceivedMs)<RcProtocol::MOTION_FRESH_MS;
}
inline uint16_t motionFlags(const RadioState& r,uint32_t now) {
    using namespace RcProtocol;
    if(!motionFresh(r,now))return 0;
    uint16_t f=r.motion.flags;const uint32_t receipt=now-r.motionReceivedMs;
    const uint32_t ttl=(f&MOTION_SOURCE_GPS)?1200U:600U;
    if(uint32_t(r.motion.positionAgeMs)+receipt>=ttl)f&=uint16_t(~MOTION_DISTANCE_VALID);
    if(uint32_t(r.motion.speedAgeMs)+receipt>=ttl)f&=uint16_t(~MOTION_SPEED_VALID);
    if(uint32_t(r.motion.baroAgeMs)+receipt>=600U)f&=uint16_t(~MOTION_BARO_VALID);
    if(uint32_t(r.motion.headingAgeMs)+receipt>=600U)f&=uint16_t(~MOTION_HEADING_VALID);
    return f;
}
inline float distanceFromStartM(const RadioState& r,uint32_t now) {
    return (motionFlags(r,now)&RcProtocol::MOTION_DISTANCE_VALID)?r.motion.distanceCm*.01f:NAN;
}
// New MOT1 owns display source selection. No ALT validity prerequisite for GPS.
inline float horizontalSpeedCms(const RadioState& r,uint32_t now,bool& useGps,bool& selectionInitialized) {
    const uint16_t f=motionFlags(r,now);
    if(motionFresh(r,now)) {
        useGps=(f&RcProtocol::MOTION_SOURCE_GPS)!=0;selectionInitialized=true;
        return (f&RcProtocol::MOTION_SPEED_VALID)?r.motion.speedCms10*.1f:NAN;
    }
    selectionInitialized=false;
    return NAN;
}
}
