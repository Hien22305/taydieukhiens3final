#pragma once

#include "ControllerState.h"

namespace WebTuning
{
    void begin(ControllerState& state);
    void update();
    void save();
}
