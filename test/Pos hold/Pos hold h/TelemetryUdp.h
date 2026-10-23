#pragma once

#include "ControllerState.h"

namespace TelemetryUdp
{
    void begin();

    void update(
        const RadioState& radio
    );

    bool isConnected();
}
