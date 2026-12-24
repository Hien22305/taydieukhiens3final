#pragma once

#include "ControllerState.h"

namespace Gimbal
{
    void begin();
    // Elapsed sampling time in microseconds, including waits and preemption.
    uint32_t update(GimbalState& state);
}
