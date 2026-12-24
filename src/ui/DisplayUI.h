#pragma once

#include "ControllerState.h"

namespace DisplayUI
{
    void begin();
    bool wifiScreen();
    void update(ControllerState& state);
}
