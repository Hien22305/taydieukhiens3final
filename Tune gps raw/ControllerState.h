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
    struct RawGpsRecord { RcProtocol::GpsRawSnapshot data{};uint32_t receivedMs=0,assemblyMs=0; };
    struct RawGpsStage {
        uint8_t bytes[96]{};uint16_t id=0;uint8_t mask=0;bool active=false;
        uint32_t startedMs=0;
    };
    static constexpr uint8_t RAW_GPS_QUEUE_SIZE=16;
    RawGpsStage rawGpsPending;
    RawGpsRecord rawGpsQueue[RAW_GPS_QUEUE_SIZE]{};
    RcProtocol::GpsRawSnapshot rawGpsLatest{};
    uint8_t rawGpsHead=0,rawGpsCount=0;
    bool rawGpsValid=false,rawGpsSeen=false;
    uint32_t rawGpsReceivedMs=0,rawGpsCompleted=0,rawGpsGaps=0;
    uint32_t rawGpsIncomplete=0,rawGpsMalformed=0,rawGpsDuplicates=0,rawGpsQueueDropped=0;

    struct CompactStage {
        uint8_t bytes[96]{};uint16_t id=0;uint8_t mask=0;
        uint32_t startMs=0,captureMs=0;bool active=false;
    };
    RcProtocol::MotionTelemetryPacket motion{};
    bool motionValid=false;uint32_t motionReceivedMs=0;
    struct EpochRecord { RcProtocol::GpsEpochTelemetry data{};uint32_t sampleLocalMs=0; };
    RcProtocol::GpsEpochTelemetry gpsEpoch{};
    bool gpsEpochValid=false;uint32_t gpsEpochSampleLocalMs=0;
    CompactStage epochPending,horizontalPending;
    RcProtocol::HorizontalTuneTelemetry horizontal{};
    bool horizontalValid=false;uint32_t horizontalCaptureLocalMs=0;
    uint16_t horizontalSnapshotId=0;
    EpochRecord epochQueue[16]{};uint8_t epochHead=0,epochCount=0;
    uint32_t epochQueueDropped=0;
    struct QualityRecord {uint32_t sequence=0,receivedMs=0;uint32_t hAcc=0,vAcc=0,sAcc=0;bool valid=false;};
    QualityRecord qualityCache[16]{};uint8_t qualityHead=0;
    RcProtocol::PosFusionFast posFusionFast{};
    RcProtocol::PosFusionGps posFusionGps{};
    RcProtocol::PosFusionDiag posFusionDiag{};
    CompactStage posFusionPending;
    bool posFusionFastValid=false,posFusionGpsValid=false,posFusionDiagValid=false;
    uint32_t posFusionFastLocalMs=0,posFusionGpsLocalMs=0,posFusionDiagLocalMs=0;
    uint16_t posFusionFastId=0;
    RcProtocol::PositionConfigAckPacket posFusionApplied{};
    bool posFusionAppliedValid=false;uint32_t posFusionAppliedLocalMs=0;
    RcProtocol::GpsTuneTelemetry gpsTune{};
    RcProtocol::GpsDebugTelemetry gpsDebug{};
    CompactStage tunePending,debugPending;
    bool gpsTuneValid=false,gpsDebugValid=false;
    uint32_t gpsTuneCaptureMs=0,gpsDebugCaptureMs=0;
    bool pidAckValid=false;uint32_t pidAppliedRevision=0;

    RcProtocol::PositionDebugSnapshot positionDebugTelemetry{};
    bool positionDebugTelemetryValid=false, positionTuneFromDebug=false;
    uint32_t lastPositionDebugTelemetryMs=0;
    uint16_t positionDebugSnapshotId=0, positionDebugSourceAgeMs=0;
    uint8_t positionDebugPendingBytes[RcProtocol::POSITION_DEBUG_PART_COUNT*RcProtocol::POSITION_DEBUG_PART_BYTES]{};
    uint32_t positionDebugPartReceivedMs[RcProtocol::POSITION_DEBUG_PART_COUNT]{};
    uint16_t positionDebugPartAgeMs[RcProtocol::POSITION_DEBUG_PART_COUNT]{};
    uint16_t positionDebugPendingId=0;
    uint8_t positionDebugPendingMask=0;
    uint32_t positionDebugPendingStartMs=0;
    bool positionDebugPendingValid=false;
    // Transport diagnostics, independent of flight/TFT values.
    uint32_t positionDebugPartsReceived=0, positionDebugSnapshotsCompleted=0;
    uint32_t positionDebugIncompleteSnapshots=0, positionDebugExpiredSnapshots=0;
    RcProtocol::PositionTuneTelemetryPacket positionTuneTelemetry{};
    bool positionTuneTelemetryValid=false;
    uint32_t lastPositionTuneTelemetryMs=0;
    RcProtocol::GpsDiagnosticTelemetryPacket gpsDiagnosticTelemetry{};
    bool gpsDiagnosticTelemetryValid=false;
    uint32_t lastGpsDiagnosticTelemetryMs=0;
    RcProtocol::NavigationTelemetryPacket navigationTelemetry{};
    bool navigationTelemetryValid=false;
    uint32_t lastNavigationTelemetryMs=0;
    bool initialized = false;
    bool lastSendOk = false;
    bool linkActive = false;
    uint8_t lastArc = 0;
    uint8_t linkQualityPercent = 0;
    uint8_t signalBars = 0;
    uint32_t txSequence = 0;
    uint32_t txOkCount = 0;
    uint32_t txFailCount = 0;
    uint32_t lastSendTimeMs = 0;
    bool telemetryValid = false;
    bool tuneTelemetryValid = false;
    // GPS39: keep complete snapshots separate from the two pending GPS halves.
    RcProtocol::TuneTelemetryPacket imuTelemetry{};
    // A tiny history lets PWR1 join its IMU1 even if one packet arrives late.
    static constexpr uint8_t IMU_HISTORY_SIZE = 4;
    RcProtocol::TuneTelemetryPacket imuHistory[IMU_HISTORY_SIZE]{};
    uint32_t imuHistoryReceivedMs[IMU_HISTORY_SIZE]{};
    uint8_t imuHistoryCount = 0, imuHistoryNext = 0;
    RcProtocol::PowerMotorTelemetryPacket pendingPowerTelemetry{};
    bool pendingPowerValid = false;
    uint32_t pendingPowerReceivedMs = 0;
    RcProtocol::PowerMotorTelemetryPacket powerTelemetry{};
    RcProtocol::TuneTelemetryPacket powerImuTelemetry{};
    bool powerTelemetryValid = false;
    uint32_t lastPowerTelemetryTimeMs = 0, powerImuReceivedMs = 0;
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
    RcProtocol::MagTelemetryPacket magTelemetry{};
    bool gpsTelemetryValid = false, magTelemetryValid = false;
    uint32_t lastGpsTelemetryTimeMs = 0, lastMagTelemetryTimeMs = 0;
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
    GimbalState gimbal;
    ControlCommand command;
    ImuTuningState imuTuning;
    PositionTuningState positionTuning;
    RadioState radio;
    ControllerInputState inputs;
};

// No control values are consumed here. A row is committed only when every
// part of the same immutable FC snapshot arrived before transport expiry.
// Delayed complete snapshots may be logged with Debug Fresh=0.
namespace PositionDebugTransport {
inline bool accept(const RcProtocol::PositionDebugPacket& packet, uint32_t now,
                   RadioState& state) {
    using namespace RcProtocol;
    if (packet.magic != POSITION_DEBUG_MAGIC ||
        packet.partIndex >= POSITION_DEBUG_PART_COUNT ||
        uint32_t(packet.sourceAge10Ms)*10U >= POSITION_DEBUG_TRANSFER_MS)
        return false;
    bool expired = !state.positionDebugPendingValid ||
        uint32_t(now-state.positionDebugPendingStartMs)>=POSITION_DEBUG_TRANSFER_MS;
    if (!expired && packet.snapshotId != state.positionDebugPendingId) {
        const uint16_t difference = uint16_t(packet.snapshotId-state.positionDebugPendingId);
        if (difference == 0U || difference >= 0x8000U) return false;
        expired = true;
    }
    if (expired) {
        const uint8_t completeMask=uint8_t((1U<<POSITION_DEBUG_PART_COUNT)-1U);
        if (state.positionDebugPendingValid && state.positionDebugPendingMask &&
            state.positionDebugPendingMask!=completeMask)
            ++state.positionDebugIncompleteSnapshots;
        memset(state.positionDebugPendingBytes, 0, sizeof(state.positionDebugPendingBytes));
        state.positionDebugPendingId = packet.snapshotId;
        state.positionDebugPendingMask = 0;
        state.positionDebugPendingStartMs = now;
        state.positionDebugPendingValid = true;
    }
    const uint8_t bit = uint8_t(1U << packet.partIndex);
    if (state.positionDebugPendingMask & bit) return true; // never refresh a duplicate
    ++state.positionDebugPartsReceived;
    memcpy(state.positionDebugPendingBytes + packet.partIndex*POSITION_DEBUG_PART_BYTES,
           packet.payload, POSITION_DEBUG_PART_BYTES);
    state.positionDebugPartReceivedMs[packet.partIndex] = now;
    state.positionDebugPartAgeMs[packet.partIndex] = uint16_t(packet.sourceAge10Ms)*10U;
    state.positionDebugPendingMask |= bit;
    const uint8_t completeMask = uint8_t((1U<<POSITION_DEBUG_PART_COUNT)-1U);
    if (state.positionDebugPendingMask != completeMask) return true;
    uint32_t sourceAge = 0;
    for (uint8_t part=0;part<POSITION_DEBUG_PART_COUNT;++part) {
        const uint32_t age = state.positionDebugPartAgeMs[part] +
            uint32_t(now-state.positionDebugPartReceivedMs[part]);
        if (age > sourceAge) sourceAge = age;
    }
    PositionDebugSnapshot snapshot{};
    memcpy(&snapshot, state.positionDebugPendingBytes, sizeof(snapshot));
    if (sourceAge>=POSITION_DEBUG_TRANSFER_MS) {
        ++state.positionDebugExpiredSnapshots;
        return false;
    }
    if (snapshot.tune.magic!=POSITION_TUNE_MAGIC ||
        snapshot.phase>5 || snapshot.fusionStatus>6 || (snapshot.flags & 0x8000U))
        return false;
    // A retransmission of an already committed immutable snapshot cannot
    // refresh its receipt time, even after a partial-assembly timeout.
    if (state.positionDebugSnapshotsCompleted &&
        state.positionDebugSnapshotId==packet.snapshotId &&
        state.positionDebugTelemetry.capturedMs==snapshot.capturedMs &&
        state.positionDebugTelemetry.flowSequence==snapshot.flowSequence)
        return true;
    state.positionDebugTelemetry = snapshot;
    state.positionDebugTelemetryValid = true;
    state.positionDebugSnapshotId = packet.snapshotId;
    state.positionDebugSourceAgeMs = uint16_t(sourceAge);
    state.lastPositionDebugTelemetryMs = now;
    ++state.positionDebugSnapshotsCompleted;
    // POS1 has no TFT ownership. Keep fallback rows coherent too: its
    // live freshness still follows the source age of the debug snapshot.
    state.positionTuneTelemetry = snapshot.tune;
    state.positionTuneTelemetryValid = true;
    state.positionTuneFromDebug = true;
    state.lastPositionTuneTelemetryMs = now;
    return true;
}
}

// Common decoders are shared byte-for-byte by GPS and MTF profiles.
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
inline bool acceptEpoch(const RcProtocol::CompactTelemetryFragment& p,uint32_t now,RadioState& r) {
    using namespace RcProtocol;
    if(p.magic!=GPS_EPOCH_MAGIC||p.part>=GPS_EPOCH_PARTS||uint32_t(p.age8Ms)*8U>=GPS_EPOCH_FRESH_MS)return false;
    auto& b=r.epochPending;
    const bool expired=!b.active||uint32_t(now-b.startMs)>=400U;
    if(!expired&&p.snapshotId!=b.id&&int16_t(p.snapshotId-b.id)<0)return true;
    if(expired||p.snapshotId!=b.id) {
        b=RadioState::CompactStage{};b.active=true;b.id=p.snapshotId;b.startMs=now;
        b.captureMs=now-uint32_t(p.age8Ms)*8U;
    }
    const uint32_t source=now-uint32_t(p.age8Ms)*8U;
    if(int32_t(source-b.captureMs)<0)b.captureMs=source;
    memcpy(b.bytes+p.part*COMPACT_PART_BYTES,p.payload,COMPACT_PART_BYTES);b.mask|=uint8_t(1U<<p.part);
    if(b.mask!=3U)return true;
    if(uint32_t(now-b.captureMs)>=GPS_EPOCH_FRESH_MS){b.active=false;return false;}
    GpsEpochTelemetry e{};memcpy(&e,b.bytes,sizeof(e));b.active=false;
    if((e.measurementMasks&0xE0E0U)||!(e.flags&1U))return false;
    if(r.gpsEpochValid&&uint32_t(now-r.gpsEpochSampleLocalMs)<GPS_EPOCH_FRESH_MS&&
       int32_t(e.gpsSequence-r.gpsEpoch.gpsSequence)<=0)return true;
    r.gpsEpoch=e;r.gpsEpochSampleLocalMs=b.captureMs;r.gpsEpochValid=true;
    if(r.epochCount==16){r.epochHead=(r.epochHead+1)%16;--r.epochCount;++r.epochQueueDropped;}
    auto& q=r.epochQueue[(r.epochHead+r.epochCount)%16];q.data=e;q.sampleLocalMs=b.captureMs;++r.epochCount;
    return true;
}
inline void cacheQuality(uint32_t now,RadioState& r) {
    using namespace RcProtocol;
    if(!r.gpsExtendedValid||!(r.gpsExtendedTelemetry.flags&GPS_ACCURACY))return;
    auto& q=r.qualityCache[r.qualityHead];r.qualityHead=(r.qualityHead+1)%16;
    q.sequence=r.gpsTimeTelemetry.sampleSequence;q.receivedMs=now;
    q.hAcc=r.gpsExtendedTelemetry.hAccMm;q.vAcc=r.gpsExtendedTelemetry.vAccMm;q.sAcc=r.gpsExtendedTelemetry.sAccMmS;q.valid=true;
}
}

// Shared by TFT and UDP so both consumers reject stale/invalid sources.
namespace TelemetryStatus {
inline bool gpsTuneFresh(const RadioState& r,uint32_t now) {
    return r.gpsTuneValid&&uint32_t(now-r.gpsTuneCaptureMs)<RcProtocol::GPS_TUNE_FRESH_MS;
}
inline bool gpsDebugFresh(const RadioState& r,uint32_t now) {
    return r.gpsDebugValid&&uint32_t(now-r.gpsDebugCaptureMs)<RcProtocol::GPS_DEBUG_FRESH_MS;
}
inline uint16_t gpsTuneFlags(const RadioState& r,uint32_t now) {
    if(!gpsTuneFresh(r,now))return 0;
    uint16_t flags=r.gpsTune.flags;const uint32_t age=now-r.gpsTuneCaptureMs;
    if(age>=r.gpsTune.xyValidForMs)flags&=uint16_t(~2U);
    if(age>=r.gpsTune.upValidForMs)flags&=uint16_t(~4U);
    if(uint32_t(r.gpsTune.fcMs-r.gpsTune.gpsMs)+age>=1500U)flags&=uint16_t(~64U);
    return flags;
}

inline uint32_t positionDebugAge(const RadioState& r,uint32_t now) {
    return uint32_t(r.positionDebugSourceAgeMs)+uint32_t(now-r.lastPositionDebugTelemetryMs);
}
inline bool positionDebugAvailable(const RadioState& r,uint32_t now) {
    return r.positionDebugTelemetryValid &&
        uint32_t(now-r.lastPositionDebugTelemetryMs)<RcProtocol::POSITION_DEBUG_RETAIN_MS &&
        positionDebugAge(r,now)<RcProtocol::POSITION_DEBUG_RETAIN_MS;
}
inline bool positionDebugFresh(const RadioState& r,uint32_t now) {
    return positionDebugAvailable(r,now) &&
        uint32_t(now-r.lastPositionDebugTelemetryMs)<RcProtocol::POSITION_DEBUG_FRESH_MS &&
        positionDebugAge(r,now)<RcProtocol::POSITION_DEBUG_FRESH_MS;
}
inline bool positionTuneFresh(const RadioState& r,uint32_t now) {
    return r.positionTuneTelemetryValid &&
        uint32_t(now-r.lastPositionTuneTelemetryMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS &&
        (!r.positionTuneFromDebug || positionDebugFresh(r,now));
}
inline bool gpsDiagnosticFresh(const RadioState& r,uint32_t now) {
    return r.gpsDiagnosticTelemetryValid &&
        uint32_t(now-r.lastGpsDiagnosticTelemetryMs)<RcProtocol::GPS_DIAGNOSTIC_FRESH_MS;
}

inline bool uiFresh(const RadioState& r, uint32_t now) {
    return r.telemetryValid && uint32_t(now-r.lastTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline bool imuFresh(const RadioState& r, uint32_t now) {
    return r.tuneTelemetryValid && uint32_t(now-r.lastTuneTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
// Matched row: UDP fields 1..11/36 and 40..44 share one FC snapshot.
// MAG/GPS retain their own existing source timestamps for offline alignment.
inline bool powerFresh(const RadioState& r, uint32_t now) {
    const uint32_t receiptAge=uint32_t(now-r.lastPowerTelemetryTimeMs);
    return r.powerTelemetryValid &&
        receiptAge < RcProtocol::FAST_TELEMETRY_FRESH_MS &&
        uint32_t(now-r.powerImuReceivedMs) < RcProtocol::FAST_TELEMETRY_FRESH_MS &&
        uint32_t(r.powerTelemetry.snapshotAgeMs)+receiptAge < RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline bool currentGood(const RadioState& r, uint32_t now) {
    const auto& p=r.powerTelemetry;
    return powerFresh(r,now) && (p.flags & RcProtocol::POWER_CURRENT_VALID) &&
        !(p.flags & RcProtocol::POWER_ADC_SATURATED) &&
        uint32_t(p.powerSampleAgeMs)+uint32_t(p.snapshotAgeMs)+
            uint32_t(now-r.lastPowerTelemetryTimeMs) < RcProtocol::POWER_SAMPLE_FRESH_MS;
}
inline bool motorsGood(const RadioState& r, uint32_t now) {
    return powerFresh(r,now) && (r.powerTelemetry.flags & RcProtocol::POWER_MOTORS_VALID);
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
inline bool magFresh(const RadioState& r, uint32_t now) {
    return r.magTelemetryValid && uint32_t(now-r.lastMagTelemetryTimeMs)<RcProtocol::FAST_TELEMETRY_FRESH_MS;
}
inline uint32_t magAge(const RadioState& r, uint32_t now) {
    return uint32_t(r.magTelemetry.sampleAgeMs)+uint32_t(now-r.lastMagTelemetryTimeMs);
}
inline bool magGood(const RadioState& r, uint32_t now) {
    const auto flags=r.magTelemetry.flags;
    return magFresh(r,now) && (flags & RcProtocol::MAG_SAMPLE_VALID) &&
        (flags & RcProtocol::MAG_HEALTHY) && !(flags & RcProtocol::MAG_OVERFLOW) &&
        magAge(r,now)<RcProtocol::MAG_SAMPLE_FRESH_MS;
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
