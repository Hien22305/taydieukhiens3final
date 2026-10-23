#pragma once

#include "ControllerState.h"

namespace RadioLink
{
    bool begin(RadioState& state);

    void update(
        const ControlCommand& command,
        const ImuTuningState& imuTuning,
        const PositionTuningState& positionTuning,
    const AltitudeTuningState& altitudeTuning,
        const ControllerInputState& inputs,
        RadioState& state
    );
}
