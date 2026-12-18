#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>

#include "WebTuning.h"
#include "Pins.h"
#include "TelemetryUdp.h"

namespace
{
    constexpr float MIN_OFFSET_DEG = -15.0f;
    constexpr float MAX_OFFSET_DEG = 15.0f;

    constexpr float MIN_RATE_KP = 0.0f;
    constexpr float MAX_RATE_KP = 10.0f;
    constexpr float MIN_RATE_KI = 0.0f;
    constexpr float MAX_RATE_KI = 100.0f;
    constexpr float MIN_RATE_KD = 0.0f;
    constexpr float MAX_RATE_KD = 0.20f;
    constexpr float MIN_ANGLE_KP = 0.0f;
    constexpr float MAX_ANGLE_KP = 15.0f;

    constexpr float DEF_ROLL_RATE_KP = 1.6f;
    constexpr float DEF_ROLL_RATE_KI = 20.0f;
    constexpr float DEF_ROLL_RATE_KD = 0.039f;
    constexpr float DEF_ROLL_ANGLE_KP = 4.0f;

    constexpr float DEF_PITCH_RATE_KP = 1.6f;
    constexpr float DEF_PITCH_RATE_KI = 20.0f;
    constexpr float DEF_PITCH_RATE_KD = 0.039f;
    constexpr float DEF_PITCH_ANGLE_KP = 4.0f;

    constexpr float DEF_YAW_RATE_KP = 1.5f;
    constexpr float DEF_YAW_RATE_KI = 7.0f;

    constexpr float MIN_POS_KP = 0.0f;
    constexpr float MAX_POS_KP = 10.0f;
    constexpr float MIN_POS_KI = 0.0f;
    constexpr float MAX_POS_KI = 10.0f;
    constexpr float MIN_POS_KD = 0.0f;
    constexpr float MAX_POS_KD = 10.0f;
    constexpr float MIN_BRAKE_K = 0.0f;
    constexpr float MAX_BRAKE_K = 10.0f;

    constexpr float DEF_KP_POS_XY = 0.22f;
    constexpr float DEF_KP_VEL_XY = 0.20f;
    constexpr float DEF_KP_PILOT_VEL_XY = 0.30f;
    constexpr float DEF_KI_VEL_XY = 0.000f;
    constexpr float DEF_KD_VEL_XY = 0.000f;
    constexpr float DEF_K_BRAKE_XY = 0.50f;

    WebServer server(80);
    Preferences preferences;
    ControllerState* controllerState = nullptr;
    bool routesConfigured = false;
    bool serverStarted = false;

    bool tuningAllowed()
    {
        return controllerState != nullptr &&
               digitalRead(Pins::BUTTON_ARM) != LOW &&
               !controllerState->inputs.armEnabled &&
               !controllerState->radio.droneArmed;
    }

    float parseFloatArgument(
        const char* name,
        float currentValue,
        float minimum,
        float maximum
    )
    {
        if (!server.hasArg(name)) return currentValue;

        String text = server.arg(name);
        text.replace(',', '.');
        char* endPointer = nullptr;
        const float value = strtof(text.c_str(), &endPointer);

        if (endPointer == text.c_str() || !isfinite(value)) return currentValue;
        return constrain(value, minimum, maximum);
    }

    void setDefaults()
    {
        if (controllerState == nullptr) return;
        auto& t = controllerState->imuTuning;
        auto& p = controllerState->positionTuning;

        t.rollRateKp = DEF_ROLL_RATE_KP;
        t.rollRateKi = DEF_ROLL_RATE_KI;
        t.rollRateKd = DEF_ROLL_RATE_KD;
        t.rollAngleKp = DEF_ROLL_ANGLE_KP;

        t.pitchRateKp = DEF_PITCH_RATE_KP;
        t.pitchRateKi = DEF_PITCH_RATE_KI;
        t.pitchRateKd = DEF_PITCH_RATE_KD;
        t.pitchAngleKp = DEF_PITCH_ANGLE_KP;

        t.yawRateKp = DEF_YAW_RATE_KP;
        t.yawRateKi = DEF_YAW_RATE_KI;
        t.pidRevision++;

        p.Kp_Pos_XY = DEF_KP_POS_XY;
        p.Kp_Vel_XY = DEF_KP_VEL_XY;
        p.Kp_Pilot_Vel_XY = DEF_KP_PILOT_VEL_XY;
        p.Ki_Vel_XY = DEF_KI_VEL_XY;
        p.Kd_Vel_XY = DEF_KD_VEL_XY;
        p.K_BRAKE_XY = DEF_K_BRAKE_XY;
        p.positionRevision++;
        auto& z=controllerState->altitudeTuning;
        const uint32_t next=z.revision+1U;
        z=AltitudeTuningState{};z.revision=next?next:1U;
        controllerState->radio.altitudeAckValid=false;
    }

    void applyRequestValues()
    {
        if (controllerState == nullptr) return;

        auto& t = controllerState->imuTuning;
        auto& p = controllerState->positionTuning;

        bool imuChanged = false;
        bool positionChanged = false;
        bool altitudeChanged=false;
        auto& z=controllerState->altitudeTuning;

        auto applyValue = [&](float& target, const char* name, float minimum, float maximum, float epsilon, bool& changed)
        {
            const float oldValue = target;
            target = parseFloatArgument(name, target, minimum, maximum);
            if (fabsf(target - oldValue) > epsilon) changed = true;
        };

        applyValue(t.rollMountOffsetDeg, "roll", MIN_OFFSET_DEG, MAX_OFFSET_DEG, 1.0e-6f, imuChanged);
        applyValue(t.pitchMountOffsetDeg, "pitch", MIN_OFFSET_DEG, MAX_OFFSET_DEG, 1.0e-6f, imuChanged);

        applyValue(t.rollRateKp, "rrkp", MIN_RATE_KP, MAX_RATE_KP, 1.0e-6f, imuChanged);
        applyValue(t.rollRateKi, "rrki", MIN_RATE_KI, MAX_RATE_KI, 1.0e-6f, imuChanged);
        applyValue(t.rollRateKd, "rrkd", MIN_RATE_KD, MAX_RATE_KD, 1.0e-6f, imuChanged);
        applyValue(t.rollAngleKp, "rakp", MIN_ANGLE_KP, MAX_ANGLE_KP, 1.0e-6f, imuChanged);

        applyValue(t.pitchRateKp, "prkp", MIN_RATE_KP, MAX_RATE_KP, 1.0e-6f, imuChanged);
        applyValue(t.pitchRateKi, "prki", MIN_RATE_KI, MAX_RATE_KI, 1.0e-6f, imuChanged);
        applyValue(t.pitchRateKd, "prkd", MIN_RATE_KD, MAX_RATE_KD, 1.0e-6f, imuChanged);
        applyValue(t.pitchAngleKp, "pakp", MIN_ANGLE_KP, MAX_ANGLE_KP, 1.0e-6f, imuChanged);

        applyValue(t.yawRateKp, "yrkp", MIN_RATE_KP, MAX_RATE_KP, 1.0e-6f, imuChanged);
        applyValue(t.yawRateKi, "yrki", MIN_RATE_KI, MAX_RATE_KI, 1.0e-6f, imuChanged);

        applyValue(p.Kp_Pos_XY, "poskp", MIN_POS_KP, MAX_POS_KP, 1.0e-6f, positionChanged);
        applyValue(p.Kp_Vel_XY, "velkp", MIN_POS_KP, MAX_POS_KP, 1.0e-6f, positionChanged);
        applyValue(p.Kp_Pilot_Vel_XY, "pvelkp", MIN_POS_KP, MAX_POS_KP, 1.0e-6f, positionChanged);
        applyValue(p.Ki_Vel_XY, "velki", MIN_POS_KI, MAX_POS_KI, 1.0e-6f, positionChanged);
        applyValue(p.Kd_Vel_XY, "velkd", MIN_POS_KD, MAX_POS_KD, 1.0e-6f, positionChanged);
        applyValue(p.K_BRAKE_XY, "brakek", MIN_BRAKE_K, MAX_BRAKE_K, 1.0e-6f, positionChanged);

        applyValue(z.kpPos,"zkp",0.0f,15.0f,1.0e-6f,altitudeChanged);
        applyValue(z.kpVel,"zvkp",0.0f,20.0f,1.0e-6f,altitudeChanged);
        applyValue(z.kiVel,"zvki",0.0f,50.0f,1.0e-6f,altitudeChanged);
        applyValue(z.kdVel,"zvkd",0.0f,5.0f,1.0e-6f,altitudeChanged);
        applyValue(z.piScale,"zpi",0.0f,2.0f,1.0e-6f,altitudeChanged);
        applyValue(z.dScale,"zd",0.0f,4.0f,1.0e-6f,altitudeChanged);
        if(altitudeChanged){
            if(++z.revision==0)z.revision=1;
            controllerState->radio.altitudeAckValid=false;
        }

        if (imuChanged)
        {
            t.revision++;
            t.pidRevision++;
        }

        if (positionChanged)
        {
            p.positionRevision++;
        }
    }

    void saveTuning()
    {
        if (controllerState == nullptr || !preferences.begin("imu-tune", false)) return;
        const auto& t = controllerState->imuTuning;

        preferences.putFloat("roll", t.rollMountOffsetDeg);
        preferences.putFloat("pitch", t.pitchMountOffsetDeg);

        preferences.putFloat("rrkp", t.rollRateKp);
        preferences.putFloat("rrki", t.rollRateKi);
        preferences.putFloat("rrkd", t.rollRateKd);
        preferences.putFloat("rakp", t.rollAngleKp);

        preferences.putFloat("prkp", t.pitchRateKp);
        preferences.putFloat("prki", t.pitchRateKi);
        preferences.putFloat("prkd", t.pitchRateKd);
        preferences.putFloat("pakp", t.pitchAngleKp);

        preferences.putFloat("yrkp", t.yawRateKp);
        preferences.putFloat("yrki", t.yawRateKi);
        preferences.end();
    }

    void savePositionTuning()
    {
        if (controllerState == nullptr || !preferences.begin("pos-tune", false)) return;
        const auto& p = controllerState->positionTuning;

        preferences.putFloat("poskp", p.Kp_Pos_XY);
        preferences.putFloat("velkp", p.Kp_Vel_XY);
        preferences.putFloat("pvelkp", p.Kp_Pilot_Vel_XY);
        preferences.putFloat("velki", p.Ki_Vel_XY);
        preferences.putFloat("velkd", p.Kd_Vel_XY);
        preferences.putFloat("brakek", p.K_BRAKE_XY);
        preferences.end();
    }

    void saveAltitudeTuning(){
        if(!controllerState||!preferences.begin("alt-tune",false))return;
        const auto& z=controllerState->altitudeTuning;
        preferences.putFloat("zkp",z.kpPos);
        preferences.putFloat("zvkp",z.kpVel);
        preferences.putFloat("zvki",z.kiVel);
        preferences.putFloat("zvkd",z.kdVel);
        preferences.putFloat("zpi",z.piScale);
        preferences.putFloat("zd",z.dScale);
        preferences.end();
    }
    void loadSavedTuning()
    {
        if (controllerState == nullptr) return;

        if(preferences.begin("alt-tune",true)){
            auto& z=controllerState->altitudeTuning;
            const AltitudeTuningState defaults;
            {const float v=preferences.getFloat("zkp",defaults.kpPos);
              z.kpPos=isfinite(v)?constrain(v,0.0f,15.0f):defaults.kpPos;}
            {const float v=preferences.getFloat("zvkp",defaults.kpVel);
              z.kpVel=isfinite(v)?constrain(v,0.0f,20.0f):defaults.kpVel;}
            {const float v=preferences.getFloat("zvki",defaults.kiVel);
              z.kiVel=isfinite(v)?constrain(v,0.0f,50.0f):defaults.kiVel;}
            {const float v=preferences.getFloat("zvkd",defaults.kdVel);
              z.kdVel=isfinite(v)?constrain(v,0.0f,5.0f):defaults.kdVel;}
            {const float v=preferences.getFloat("zpi",defaults.piScale);
              z.piScale=isfinite(v)?constrain(v,0.0f,2.0f):defaults.piScale;}
            {const float v=preferences.getFloat("zd",defaults.dScale);
              z.dScale=isfinite(v)?constrain(v,0.0f,4.0f):defaults.dScale;}
            preferences.end();
        }
        // IMU/PID tuning namespace. Keep the existing behavior and defaults.
        if (preferences.begin("imu-tune", true))
        {
            auto& t = controllerState->imuTuning;

            t.rollMountOffsetDeg = constrain(preferences.getFloat("roll", 0.0f), MIN_OFFSET_DEG, MAX_OFFSET_DEG);
            t.pitchMountOffsetDeg = constrain(preferences.getFloat("pitch", 0.0f), MIN_OFFSET_DEG, MAX_OFFSET_DEG);

            t.rollRateKp = constrain(preferences.getFloat("rrkp", DEF_ROLL_RATE_KP), MIN_RATE_KP, MAX_RATE_KP);
            t.rollRateKi = constrain(preferences.getFloat("rrki", DEF_ROLL_RATE_KI), MIN_RATE_KI, MAX_RATE_KI);
            t.rollRateKd = constrain(preferences.getFloat("rrkd", DEF_ROLL_RATE_KD), MIN_RATE_KD, MAX_RATE_KD);
            t.rollAngleKp = constrain(preferences.getFloat("rakp", DEF_ROLL_ANGLE_KP), MIN_ANGLE_KP, MAX_ANGLE_KP);

            t.pitchRateKp = constrain(preferences.getFloat("prkp", DEF_PITCH_RATE_KP), MIN_RATE_KP, MAX_RATE_KP);
            t.pitchRateKi = constrain(preferences.getFloat("prki", DEF_PITCH_RATE_KI), MIN_RATE_KI, MAX_RATE_KI);
            t.pitchRateKd = constrain(preferences.getFloat("prkd", DEF_PITCH_RATE_KD), MIN_RATE_KD, MAX_RATE_KD);
            t.pitchAngleKp = constrain(preferences.getFloat("pakp", DEF_PITCH_ANGLE_KP), MIN_ANGLE_KP, MAX_ANGLE_KP);

            t.yawRateKp = constrain(preferences.getFloat("yrkp", DEF_YAW_RATE_KP), MIN_RATE_KP, MAX_RATE_KP);
            t.yawRateKi = constrain(preferences.getFloat("yrki", DEF_YAW_RATE_KI), MIN_RATE_KI, MAX_RATE_KI);
            preferences.end();
        }

        if (controllerState->imuTuning.pidRevision == 0)
        {
            // Bắt RadioLink gửi cấu hình vừa nạp sang STM32.
            controllerState->imuTuning.pidRevision = 1;
        }

        // Position Hold tuning lưu riêng trong NVS namespace "pos-tune".
        if (preferences.begin("pos-tune", true))
        {
            auto& p = controllerState->positionTuning;
            p.Kp_Pos_XY = constrain(preferences.getFloat("poskp", DEF_KP_POS_XY), MIN_POS_KP, MAX_POS_KP);
            p.Kp_Vel_XY = constrain(preferences.getFloat("velkp", DEF_KP_VEL_XY), MIN_POS_KP, MAX_POS_KP);
            p.Kp_Pilot_Vel_XY = constrain(preferences.getFloat("pvelkp", DEF_KP_PILOT_VEL_XY), MIN_POS_KP, MAX_POS_KP);
            p.Ki_Vel_XY = constrain(preferences.getFloat("velki", DEF_KI_VEL_XY), MIN_POS_KI, MAX_POS_KI);
            p.Kd_Vel_XY = constrain(preferences.getFloat("velkd", DEF_KD_VEL_XY), MIN_POS_KD, MAX_POS_KD);
            p.K_BRAKE_XY = constrain(preferences.getFloat("brakek", DEF_K_BRAKE_XY), MIN_BRAKE_K, MAX_BRAKE_K);
            preferences.end();
        }

        if (controllerState->positionTuning.positionRevision == 0)
        {
            controllerState->positionTuning.positionRevision = 1;
        }
    }

    String buildStatusJson(bool ok = true, const char* error = "")
    {
        if (controllerState == nullptr) return "{\"ok\":false}";
        const auto& t = controllerState->imuTuning;
        const auto& r = controllerState->radio;

        String json;
        json.reserve(1850);
        json += "{\"ok\":";
        json += ok ? "true" : "false";
        json += ",\"error\":\"";
        json += error;
        json += "\"";

        json += ",\"rollOffset\":" + String(t.rollMountOffsetDeg, 2);
        json += ",\"pitchOffset\":" + String(t.pitchMountOffsetDeg, 2);

        json += ",\"rrkp\":" + String(t.rollRateKp, 3);
        json += ",\"rrki\":" + String(t.rollRateKi, 2);
        json += ",\"rrkd\":" + String(t.rollRateKd, 5);
        json += ",\"rakp\":" + String(t.rollAngleKp, 3);

        json += ",\"prkp\":" + String(t.pitchRateKp, 3);
        json += ",\"prki\":" + String(t.pitchRateKi, 2);
        json += ",\"prkd\":" + String(t.pitchRateKd, 5);
        json += ",\"pakp\":" + String(t.pitchAngleKp, 3);

        json += ",\"yrkp\":" + String(t.yawRateKp, 3);
        json += ",\"yrki\":" + String(t.yawRateKi, 2);

        const auto& p = controllerState->positionTuning;
        json += ",\"poskp\":" + String(p.Kp_Pos_XY, 3);
        json += ",\"velkp\":" + String(p.Kp_Vel_XY, 3);
        json += ",\"pvelkp\":" + String(p.Kp_Pilot_Vel_XY, 3);
        json += ",\"velki\":" + String(p.Ki_Vel_XY, 4);
        json += ",\"velkd\":" + String(p.Kd_Vel_XY, 4);
        json += ",\"brakek\":" + String(p.K_BRAKE_XY, 3);

        const auto& z=controllerState->altitudeTuning;
        json += ",\"zkp\":" + String(z.kpPos,4);
        json += ",\"zvkp\":" + String(z.kpVel,4);
        json += ",\"zvki\":" + String(z.kiVel,4);
        json += ",\"zvkd\":" + String(z.kdVel,4);
        json += ",\"zpi\":" + String(z.piScale,4);
        json += ",\"zd\":" + String(z.dScale,4);
        json += ",\"altitudeRevision\":" + String(z.revision);
        json += ",\"droneAltitudeRevision\":" + String(r.altitudeAckValid?r.altitudeAppliedRevision:0UL);
        json += ",\"altitudeApplied\":";
        json += (r.linkActive&&r.altitudeAckValid&&r.altitudeAppliedRevision==z.revision)?"true":"false";
        json += ",\"pidRevision\":" + String(t.pidRevision);
        json += ",\"dronePidRevision\":" + String(r.pidAckValid ? r.pidAppliedRevision : 0UL);
        json += ",\"pidApplied\":";
        json += (r.linkActive && r.pidAckValid && r.pidAppliedRevision == t.pidRevision) ? "true" : "false";
        json += ",\"positionRevision\":" + String(p.positionRevision);
        json += ",\"dronePositionRevision\":" + String(r.dronePositionRevision);
        json += ",\"positionApplied\":";
        json += (r.linkActive &&
         r.dronePositionRevision == p.positionRevision)
            ? "true" : "false";
        json += ",\"allowed\":";
        json += tuningAllowed() ? "true" : "false";

        const uint32_t reportNow=millis();
        json += ",\"rcPct\":";
        json += String(r.rcKnown(reportNow)?int(r.linkQualityPercent):-1);
        json += ",\"rcStale\":";
        json += r.rcStale(reportNow)?"true":"false";
        json += ",\"link\":";
        json += r.linkActive ? "true" : "false";
        json += ",\"downWarning\":";
        json += r.downWarning ? "true" : "false";
        json += ",\"txPaused\":";
        json += r.txPaused(millis()) ? "true" : "false";
        json += ",\"driverFault\":";
        json += r.driverFault ? "true" : "false";
        json += ",\"rcHz\":" + String(r.rcHz);
        json += ",\"inputHz\":" + String(r.inputHz);
        json += ",\"txMaxGapUs\":" + String(r.txMaxGapUs);
        json += ",\"inputMaxGapUs\":" + String(r.inputMaxGapUs);
        json += ",\"txMaxCompletionUs\":" + String(r.txMaxCompletionUs);
        json += ",\"missedSlots\":" + String(r.missedSlots);
        json += ",\"lateSlots\":" + String(r.lateSlots);
        json += ",\"txOk\":" + String(r.txOkCount);
        json += ",\"txFail\":" + String(r.txFailCount);
        json += ",\"radioPowerLevel\":" + String(r.radioPowerLevel);
        json += ",\"staleInputSlots\":" + String(r.staleInputSlots);
        json += ",\"driverErrors\":" + String(r.driverErrors);
        json += ",\"downPct\":" + String(r.linkStatsValid ? int(r.downPercent) : -1);
        json += ",\"payloadAgeMs\":" + String(r.lastPayloadMs ? uint32_t(millis()-r.lastPayloadMs) : UINT32_MAX);
        json += ",\"telemetry\":";
        json += r.telemetryValid ? "true" : "false";
        json += ",\"pitch\":" + String(r.dronePitchDeg, 2);
        json += ",\"roll\":" + String(r.droneRollDeg, 2);
        json += ",\"yawRate\":" + String(r.droneYawRateDps, 2);
        json += ",\"armed\":";
        json += r.droneArmed ? "true" : "false";
        json += ",\"altHold\":";
        json += r.droneAltitudeHold ? "true" : "false";
        json += ",\"laser\":";
        json += r.droneLaserHealthy ? "true" : "false";
        json += ",\"ip\":\"" + WiFi.localIP().toString() + "\"}";
        return json;
    }

    void sendStatusJson(bool ok = true, const char* error = "")
    {
        server.sendHeader("Cache-Control", "no-store");
        server.send(ok ? 200 : 409, "application/json", buildStatusJson(ok, error));
    }

    void handleApply()
    {
        if (!tuningAllowed())
        {
            sendStatusJson(false, "DISARM_REQUIRED");
            return;
        }
        applyRequestValues();
        sendStatusJson();
    }

    void handleSave()
    {
        if (!tuningAllowed())
        {
            sendStatusJson(false, "DISARM_REQUIRED");
            return;
        }
        applyRequestValues();
        saveTuning();
        savePositionTuning();
        saveAltitudeTuning();
        sendStatusJson();
    }

    void handleDefault()
    {
        if (!tuningAllowed())
        {
            sendStatusJson(false, "DISARM_REQUIRED");
            return;
        }
        setDefaults();
        sendStatusJson();
    }

    void sendNetworkJson(int code = 200, const char* error = "")
    {
        const int8_t selected = TelemetryUdp::selectedNetwork();
        const bool online = TelemetryUdp::isConnected();
        String json;
        json.reserve(256);
        json = "{\"ok\":";
        json += code == 200 ? "true" : "false";
        json += ",\"error\":\""; json += error; json += "\"";
        json += ",\"profile\":" + String(selected);
        json += ",\"ssid\":\"";
        // Profile names come from the four saved configurations, not a scan.
        const char* name = selected >= 0 ? TelemetryUdp::networkName(selected) : "";
        while (*name)
        {
            if (*name == '"' || *name == '\\') json += '\\';
            if (static_cast<uint8_t>(*name) >= 32) json += *name;
            ++name;
        }
        json += "\",\"pcIp\":\"";
        if (selected >= 0) json += TelemetryUdp::computerAddress(selected);
        json += "\",\"espIp\":\"" + TelemetryUdp::localAddress() + "\"";
        json += ",\"port\":8080,\"connected\":";
        json += online ? "true" : "false";
        json += ",\"allowed\":";
        json += online && tuningAllowed() ? "true" : "false";
        json += "}";
        server.sendHeader("Cache-Control", "no-store");
        server.send(code, "application/json", json);
    }

    void handleSaveComputerIp()
    {
        if (!tuningAllowed()) { sendNetworkJson(409, "DISARM_REQUIRED"); return; }
        const int8_t selected = TelemetryUdp::selectedNetwork();
        if (selected < 0 || !TelemetryUdp::isConnected()) { sendNetworkJson(409, "NO_NETWORK"); return; }
        // A stale browser tab must not save an IP into a newly selected profile.
        if (!server.hasArg("profile") || server.arg("profile") != String(selected))
        { sendNetworkJson(409, "NETWORK_CHANGED"); return; }
        if (!server.hasArg("pcip")) { sendNetworkJson(400, "INVALID_PC_IP"); return; }
        String address = server.arg("pcip");
        address.trim();
        const auto result = TelemetryUdp::saveComputerAddress(selected, address.c_str());
        using Result = TelemetryUdp::ComputerAddressResult;
        if (result == Result::InvalidAddress) { sendNetworkJson(400, "INVALID_PC_IP"); return; }
        if (result == Result::StorageError) { sendNetworkJson(500, "SAVE_FAILED"); return; }
        if (result == Result::InvalidNetwork) { sendNetworkJson(409, "NETWORK_CHANGED"); return; }
        sendNetworkJson();
    }

    void handleRoot()
    {
        static const char page[] PROGMEM = R"HTML(
<!doctype html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone Flight Tuning</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#101216;color:#f4f4f4;font-family:Arial,sans-serif}.wrap{width:100%;max-width:1600px;margin:0 auto;padding:18px;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px}.card{min-width:0;background:#1a1e25;border:1px solid #303744;border-radius:14px;padding:18px;margin:0}.wrap>.card:nth-child(1),.wrap>.card:nth-child(2),.wrap>.card:nth-child(9),.wrap>.card:nth-child(10){grid-column:1/-1}h1{font-size:24px;margin:0 0 8px}h2{font-size:19px;margin:0 0 14px}.muted{color:#aeb7c5;font-size:14px}.grid2{display:grid;grid-template-columns:1fr 1fr;gap:12px}.grid4{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}label{display:block;font-size:13px;color:#cbd3df;margin-bottom:5px}input{width:100%;font-size:19px;padding:10px;border-radius:9px;border:1px solid #4b5565;background:#0f1217;color:#fff}button{border:0;border-radius:9px;padding:12px 17px;font-size:15px;font-weight:700;cursor:pointer;margin:5px}.apply{background:#36a3ff;color:#061522}.save{background:#51d88a;color:#071b10}.default{background:#f0b84b;color:#211400}.row{display:flex;justify-content:space-between;gap:12px;margin:8px 0}.value{font-size:23px;font-weight:700}.ok{color:#51d88a}.bad{color:#ff6b6b}.wait{color:#ffd580}.note{line-height:1.5;color:#ffd580}.msg{min-height:24px;margin-top:10px;font-weight:700}@media(max-width:1000px){.wrap{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:650px){.wrap{display:block;padding:10px}.card{margin-bottom:10px}.grid4{grid-template-columns:1fr 1fr}}@media(max-width:430px){.grid2,.grid4{grid-template-columns:1fr}}
</style></head><body><div class="wrap">
<div class="card"><h1>Drone Flight Tuning</h1><div class="muted">PID, Position Hold và Altitude Hold chỉ được cập nhật khi ARM switch OFF và drone DISARM.</div></div>
<div class="card"><h2>Máy tính nhận UDP</h2><div class="muted" id="networkName">Đang đọc mạng...</div><div class="muted" id="networkWeb"></div><div class="row"><span>Đích UDP hiện tại</span><b id="networkTarget">--</b></div><label for="pcip">Địa chỉ IPv4 máy tính</label><input id="pcip" type="text" inputmode="decimal" maxlength="15" placeholder="192.168.1.6" autocomplete="off"><button id="savePcIp" class="save" onclick="saveComputerIp()" disabled>Lưu IP PC</button><div class="msg" id="networkMsg"></div><div class="muted">Lưu riêng cho Wi-Fi đang chọn, áp dụng ngay cho UDP cổng 8080. Chỉ lưu khi DISARM. Địa chỉ web của tay điều khiển giữ nguyên.</div></div>
<div class="card"><h2>IMU Mount Offset</h2><div class="grid2"><div><label>Roll offset (độ)</label><input id="roll" type="number" min="-15" max="15" step="0.01"></div><div><label>Pitch offset (độ)</label><input id="pitch" type="number" min="-15" max="15" step="0.01"></div></div></div>
<div class="card"><h2>ROLL</h2><div class="grid4"><div><label>Rate Kp</label><input id="rrkp" type="number" min="0" max="10" step="0.01"></div><div><label>Rate Ki</label><input id="rrki" type="number" min="0" max="100" step="0.1"></div><div><label>Rate Kd</label><input id="rrkd" type="number" min="0" max="0.2" step="0.001"></div><div><label>Angle Kp</label><input id="rakp" type="number" min="0" max="15" step="0.05"></div></div></div>
<div class="card"><h2>PITCH</h2><div class="grid4"><div><label>Rate Kp</label><input id="prkp" type="number" min="0" max="10" step="0.01"></div><div><label>Rate Ki</label><input id="prki" type="number" min="0" max="100" step="0.1"></div><div><label>Rate Kd</label><input id="prkd" type="number" min="0" max="0.2" step="0.001"></div><div><label>Angle Kp</label><input id="pakp" type="number" min="0" max="15" step="0.05"></div></div></div>
<div class="card"><h2>YAW</h2><div class="grid2"><div><label>Rate Kp</label><input id="yrkp" type="number" min="0" max="10" step="0.01"></div><div><label>Rate Ki</label><input id="yrki" type="number" min="0" max="100" step="0.1"></div></div></div>
<div class="card"><h2>POSITION HOLD</h2><div class="grid4"><div><label>Kp Pos XY</label><input id="poskp" type="number" min="0" max="10" step="0.01"></div><div><label>Kp Vel XY</label><input id="velkp" type="number" min="0" max="10" step="0.01"></div><div><label>Kp Pilot Vel XY</label><input id="pvelkp" type="number" min="0" max="10" step="0.01"></div><div><label>Ki Vel XY</label><input id="velki" type="number" min="0" max="10" step="0.0001"></div><div><label>Kd Vel XY</label><input id="velkd" type="number" min="0" max="10" step="0.0001"></div><div><label>K Brake XY</label><input id="brakek" type="number" min="0" max="10" step="0.01"></div></div><div class="muted" style="margin-top:10px">Kd Vel XY tác động vào nhánh D dùng gia tốc ngang IMU; bằng 0 là tắt nhánh D.</div></div>
<div class="card"><h2>ALTITUDE HOLD</h2><div class="grid4"><div><label>Kp vị trí Z</label><input id="zkp" type="number" min="0" max="15" step="0.001"></div><div><label>Kp vận tốc Z</label><input id="zvkp" type="number" min="0" max="20" step="0.001"></div><div><label>Ki vận tốc Z</label><input id="zvki" type="number" min="0" max="50" step="0.001"></div><div><label>Kd vận tốc Z</label><input id="zvkd" type="number" min="0" max="5" step="0.001"></div><div><label>Hệ số PI khi dùng baro</label><input id="zpi" type="number" min="0" max="2" step="0.001"></div><div><label>Hệ số D khi dùng baro</label><input id="zd" type="number" min="0" max="4" step="0.001"></div></div><div class="muted" style="margin-top:10px">PI nhân Kp vị trí, Kp vận tốc và Ki. D nhân Kd. Hai hệ số hòa dần khi chuyển sang baro; vẫn áp dụng khi laser không được dùng.</div></div>
<div class="card"><button class="apply" onclick="sendValue('/apply')">Apply</button><button class="save" onclick="sendValue('/save')">Save flash</button><button class="default" onclick="sendDefault()">Default</button><div class="msg" id="msg"></div><p class="note">Apply: thử trong RAM. Save flash: lưu vĩnh viễn trên ESP32-S3. STM32 giữ PID + Position Hold + Altitude Hold gains trong RAM và nhận lại từ tay điều khiển sau khi bật nguồn.</p></div>
<div class="card"><div class="row"><span>RC (FC)</span><b id="rcPct">--</b></div><div class="row"><span>Telemetry RX</span><b id="link">--</b></div><div class="row"><span>RC / Cần điều khiển</span><b id="radioRates">--</b></div><div class="row"><span>Trễ lịch / Lỡ lượt phát</span><b id="radioGaps">--</b></div><div class="row"><span>Telemetry</span><b id="telemetry">--</b></div><div class="row"><span>ARM</span><b id="armed">--</b></div><div class="row"><span>PID trên STM32</span><b id="pidApplied">--</b></div><div class="row"><span>PID revision web / drone</span><b id="pidRev">--</b></div><div class="row"><span>Position trên STM32</span><b id="positionApplied">--</b></div><div class="row"><span>Position revision web / drone</span><b id="positionRev">--</b></div><div class="row"><span>ALT trên STM32</span><b id="altitudeApplied">--</b></div><div class="row"><span>ALT revision web / drone</span><b id="altitudeRev">--</b></div><div class="row"><span>Pitch thực</span><span class="value" id="realPitch">--</span></div><div class="row"><span>Roll thực</span><span class="value" id="realRoll">--</span></div><div class="row"><span>Yaw rate</span><span class="value" id="realYaw">--</span></div><div class="muted" id="ip"></div></div>
</div><script>
const ids=['roll','pitch','rrkp','rrki','rrkd','rakp','prkp','prki','prkd','pakp','yrkp','yrki','poskp','velkp','pvelkp','velki','velkd','brakek','zkp','zvkp','zvki','zvkd','zpi','zd'];let initialized=false;
function fill(d){document.getElementById('roll').value=Number(d.rollOffset).toFixed(2);document.getElementById('pitch').value=Number(d.pitchOffset).toFixed(2);document.getElementById('rrkp').value=Number(d.rrkp).toFixed(3);document.getElementById('rrki').value=Number(d.rrki).toFixed(2);document.getElementById('rrkd').value=Number(d.rrkd).toFixed(5);document.getElementById('rakp').value=Number(d.rakp).toFixed(3);document.getElementById('prkp').value=Number(d.prkp).toFixed(3);document.getElementById('prki').value=Number(d.prki).toFixed(2);document.getElementById('prkd').value=Number(d.prkd).toFixed(5);document.getElementById('pakp').value=Number(d.pakp).toFixed(3);document.getElementById('yrkp').value=Number(d.yrkp).toFixed(3);document.getElementById('yrki').value=Number(d.yrki).toFixed(2);document.getElementById('poskp').value=Number(d.poskp).toFixed(3);document.getElementById('velkp').value=Number(d.velkp).toFixed(3);document.getElementById('pvelkp').value=Number(d.pvelkp).toFixed(3);document.getElementById('velki').value=Number(d.velki).toFixed(4);document.getElementById('velkd').value=Number(d.velkd).toFixed(4);document.getElementById('brakek').value=Number(d.brakek).toFixed(3);document.getElementById('zkp').value=Number(d.zkp).toFixed(3);document.getElementById('zvkp').value=Number(d.zvkp).toFixed(3);document.getElementById('zvki').value=Number(d.zvki).toFixed(3);document.getElementById('zvkd').value=Number(d.zvkd).toFixed(3);document.getElementById('zpi').value=Number(d.zpi).toFixed(3);document.getElementById('zd').value=Number(d.zd).toFixed(3);}
function show(d){
  const link=document.getElementById('link');
  const rcLabel=document.getElementById('rcPct');
  rcLabel.textContent=d.rcPct>=0?d.rcPct+'%':'?';
  rcLabel.className=d.rcStale||d.rcPct<0?'wait':d.rcPct>=95?'ok':d.rcPct>=70?'wait':'bad';
  link.textContent=d.driverFault?'LỖI TX':d.txPaused?'DỪNG PHÁT':d.downWarning?'TRỄ':d.link?(d.downPct>=0?d.downPct+'%':'OK'):'MẤT';
  link.className=d.driverFault||d.txPaused||!d.link?'bad':d.downWarning?'wait':'ok';
  document.getElementById('radioRates').textContent=d.rcHz+' / '+d.inputHz+' Hz';
  document.getElementById('radioGaps').textContent=d.lateSlots+' / '+d.missedSlots;
  document.getElementById('telemetry').textContent=d.telemetry?'OK':'CHƯA CÓ';document.getElementById('telemetry').className=d.telemetry?'ok':'bad';document.getElementById('armed').textContent=d.armed?'ARMED':'DISARM';document.getElementById('armed').className=d.armed?'bad':'ok';document.getElementById('pidApplied').textContent=d.pidApplied?'ĐÃ ÁP DỤNG':'ĐANG GỬI';document.getElementById('pidApplied').className=d.pidApplied?'ok':'wait';document.getElementById('pidRev').textContent=d.pidRevision+' / '+d.dronePidRevision;document.getElementById('positionApplied').textContent=d.positionApplied?'ĐÃ ÁP DỤNG':'ĐANG GỬI';document.getElementById('positionApplied').className=d.positionApplied?'ok':'wait';document.getElementById('positionRev').textContent=d.positionRevision+' / '+d.dronePositionRevision;document.getElementById('altitudeApplied').textContent=d.altitudeApplied?'ĐÃ ÁP DỤNG':'ĐANG GỬI';document.getElementById('altitudeApplied').className=d.altitudeApplied?'ok':'wait';document.getElementById('altitudeRev').textContent=d.altitudeRevision+' / '+d.droneAltitudeRevision;document.getElementById('realPitch').textContent=Number(d.pitch).toFixed(2)+'°';document.getElementById('realRoll').textContent=Number(d.roll).toFixed(2)+'°';document.getElementById('realYaw').textContent=Number(d.yawRate).toFixed(2)+'°/s';document.getElementById('ip').textContent='Web: http://'+d.ip+'/';}
async function status(){try{const r=await fetch('/status',{cache:'no-store'});const d=await r.json();if(!initialized){fill(d);initialized=true;}show(d);}catch(e){}}
function body(){const b=new URLSearchParams();ids.forEach(id=>b.set(id,document.getElementById(id).value));return b;}
async function sendValue(path){const m=document.getElementById('msg');m.textContent='Đang gửi...';try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body()});const d=await r.json();if(!r.ok){m.textContent='Phải ARM OFF và DISARM trước';m.className='msg bad';return;}fill(d);show(d);m.textContent=path==='/save'?'Đã lưu flash và gửi sang drone':'Đã áp dụng, đang chờ STM32 xác nhận';m.className='msg ok';}catch(e){m.textContent='Lỗi kết nối web';m.className='msg bad';}}
async function sendDefault(){const m=document.getElementById('msg');try{const r=await fetch('/default',{method:'POST'});const d=await r.json();if(!r.ok){m.textContent='Phải ARM OFF và DISARM trước';m.className='msg bad';return;}fill(d);show(d);m.textContent='Đã khôi phục PID + Position + Altitude mặc định trong RAM';m.className='msg ok';}catch(e){}}
setInterval(status,500);status();
let networkProfile=-1,networkDirty=false,networkBusy=false,networkAllowed=false;
const pcInput=document.getElementById('pcip');
pcInput.addEventListener('input',()=>{networkDirty=true;});
function showNetwork(d,replaceInput=false){
  const changed=networkProfile!==d.profile;networkProfile=d.profile;networkAllowed=d.allowed;
  document.getElementById('networkName').textContent='Wi-Fi: '+(d.ssid||'Chưa chọn');
  document.getElementById('networkWeb').textContent='Web tay điều khiển: http://'+d.espIp+'/';
  document.getElementById('networkTarget').textContent=(d.pcIp||'--')+':'+d.port;
  if(changed||replaceInput||!networkDirty){pcInput.value=d.pcIp||'';networkDirty=false;}
  document.getElementById('savePcIp').disabled=!networkAllowed||networkBusy;
}
async function refreshNetwork(){
  if(networkBusy)return;
  try{const r=await fetch('/network',{cache:'no-store'});if(r.ok)showNetwork(await r.json());}catch(e){}
}
async function saveComputerIp(){
  if(networkBusy)return;
  const m=document.getElementById('networkMsg');networkBusy=true;
  document.getElementById('savePcIp').disabled=true;m.className='msg';m.textContent='Đang lưu IP PC...';
  try{
    const b=new URLSearchParams();b.set('profile',String(networkProfile));b.set('pcip',pcInput.value.trim());
    const r=await fetch('/network/save',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b});
    const d=await r.json();showNetwork(d,r.ok);
    if(!r.ok){const errors={DISARM_REQUIRED:'Phải ARM OFF và drone DISARM trước khi lưu.',INVALID_PC_IP:'IP không hợp lệ. Nhập đủ 4 số từ 0 đến 255, ví dụ 192.168.1.6.',SAVE_FAILED:'Không lưu được vào flash. IP cũ vẫn được giữ.',NETWORK_CHANGED:'Mạng đã đổi. Kiểm tra lại IP của mạng đang chọn.',NO_NETWORK:'Wi-Fi chưa kết nối.'};m.className='msg bad';m.textContent=errors[d.error]||'Không lưu được IP PC.';}
    else{m.className='msg ok';m.textContent='Đã lưu '+d.pcIp+' cho '+d.ssid+'. UDP dùng IP này ngay.';}
  }catch(e){m.className='msg bad';m.textContent='Mất kết nối web. Kết nối lại để kiểm tra IP đã lưu.';}
  finally{networkBusy=false;document.getElementById('savePcIp').disabled=!networkAllowed;}
}
setInterval(refreshNetwork,1500);refreshNetwork();

</script></body></html>
)HTML";
        server.sendHeader("Cache-Control", "no-store");
        server.send_P(200, "text/html; charset=utf-8", page);
    }

    void configureRoutes()
    {
        if (routesConfigured) return;
        server.on("/", HTTP_GET, handleRoot);
        server.on("/status", HTTP_GET, [](){ sendStatusJson(); });
        server.on("/network", HTTP_GET, [](){ sendNetworkJson(); });
        server.on("/network/save", HTTP_POST, handleSaveComputerIp);
        server.on("/apply", HTTP_POST, handleApply);
        server.on("/save", HTTP_POST, handleSave);
        server.on("/default", HTTP_POST, handleDefault);
        server.onNotFound([](){ server.send(404, "text/plain", "Not found"); });
        routesConfigured = true;
    }
}

void WebTuning::begin(ControllerState& state)
{
    controllerState = &state;
    loadSavedTuning();
    configureRoutes();
}

void WebTuning::update()
{
    static uint32_t serverConnection = 0;
    static uint32_t serverAddress = 0;
    const bool online = TelemetryUdp::isConnected();
    const uint32_t generation = TelemetryUdp::connectionGeneration();
    const uint32_t address = online ? static_cast<uint32_t>(WiFi.localIP()) : 0;
    if (serverStarted && (!online || generation != serverConnection || address != serverAddress))
    {
        server.stop();
        serverStarted = false;
    }
    // Loading/saving PID and offsets stays independent of network startup.
    // The listener opens only after a manually selected network is connected.
    if (!online) return;
    if (!serverStarted)
    {
        server.begin();
        serverStarted = true;
        serverConnection = generation;
        serverAddress = address;
        // Keep the USB stream machine-readable. The TFT shows the web address.
    }
    server.handleClient();
}
void WebTuning::save()
{
    saveTuning();
    savePositionTuning();
    saveAltitudeTuning();
}
