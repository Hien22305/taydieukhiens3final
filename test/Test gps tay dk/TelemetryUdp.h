#pragma once
#include "RadioLink.h"
namespace TelemetryUdp {
void begin();
void update(const RadioLink::Telemetry& telemetry);
void resetOrigin();
}
