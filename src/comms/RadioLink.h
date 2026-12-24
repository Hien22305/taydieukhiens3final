#pragma once

#include "ControllerState.h"

namespace RadioLink
{
    bool begin(RadioState& state);

    bool awaitingReturnTurn();
    // Poll on the tick and after sending a marked RC command. Only a new slot with fresh pilot input may launch TX.
    void update(
        const ControlCommand& command,
        const ImuTuningState& imuTuning,
        const PositionTuningState& positionTuning,
        const AltitudeTuningState& altitudeTuning,
        const ControllerInputState& inputs,
        RadioState& state, bool launch
    );
}
