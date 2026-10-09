#pragma once

#include <Arduino.h>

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

// Position Hold tuning được giữ trong RAM ESP32-S3.
// Save trên web ghi các giá trị này vào flash ESP32-S3 bằng Preferences.
struct PositionTuningState
{
    float Kp_Pos_XY = 0.22f;
    float Kp_Vel_XY = 0.20f;
    float Kp_Pilot_Vel_XY = 0.30f;
    float Ki_Vel_XY = 0.000f;
    float Kd_Vel_XY = 0.000f;
    float K_BRAKE_XY = 0.50f;

    // Tăng mỗi lần Position Apply/Save/Default để RadioLink gửi config mới.
    uint32_t positionRevision = 1;
};

struct RadioState
{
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
    uint16_t dronePositionRevision = 0;
    uint8_t telemetrySequence = 0;
    uint8_t tuneTelemetrySequence = 0;

    // MTF characterization telemetry received from the drone.
    uint32_t droneTelemetryTimestampUs = 0;
    uint16_t droneFlowAge100us = 65535U;
    uint16_t droneImuAge100us = 65535U;
    float droneFlowAgeMs = 6553.5f;
    float droneImuAgeMs = 6553.5f;
    uint32_t droneFlowTimestampUs = 0;
    uint32_t droneImuTimestampUs = 0;
    float droneGyroYawDps = 0.0f;
    float droneActualYawDeg = 0.0f;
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
