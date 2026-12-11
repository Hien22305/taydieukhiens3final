#include <Arduino.h>

#include "ControllerState.h"
#include "ControllerInputs.h"
#include "Gimbal.h"
#include "ControlMapper.h"
#include "RadioLink.h"
#include "DisplayUI.h"
#include "TelemetryUdp.h"
#include "WebTuning.h"

ControllerState controllerState;

void setup()
{
    Serial.begin(
        115200
    );

    delay(
        1000
    );

    ControllerInputs::begin(
        controllerState.inputs
    );

    Gimbal::begin();
    DisplayUI::begin();

    // Nạp offset đã lưu trước packet nRF đầu tiên.
    WebTuning::begin(
        controllerState
    );

    if (
        !RadioLink::begin(
            controllerState.radio
        )
    )
    {
        while (true)
        {
            delay(
                1000
            );
        }
    }

    TelemetryUdp::begin();
}

void loop()
{
    ControllerInputs::update(
        controllerState.inputs
    );

    Gimbal::update(
        controllerState.gimbal
    );

    ControlMapper::update(
        controllerState.gimbal,
        controllerState.command
    );

    RadioLink::update(
        controllerState.command,
        controllerState.imuTuning,
        controllerState.positionTuning,
        controllerState.altitudeTuning,
        controllerState.inputs,
        controllerState.radio
    );

    WebTuning::update();

    // Chuyển telemetry mới nhận sang máy tính qua UDP.
    TelemetryUdp::update(
        controllerState.radio
    );

    DisplayUI::update(
        controllerState
    );
}
