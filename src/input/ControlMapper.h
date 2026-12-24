#pragma once

#include "ControllerState.h"

namespace ControlMapper
{
    void update(
        const GimbalState& gimbal,
        ControlCommand& command
    );
}
