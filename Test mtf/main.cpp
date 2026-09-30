#include <Arduino.h>

#include "RadioLink.h"
#include "TelemetryUdp.h"

namespace
{
    RadioLink::Telemetry telemetry {};
}

void setup()
{
    Serial.begin(115200);
    delay(300);

    RadioLink::begin();
    TelemetryUdp::begin();
}

void loop()
{
    RadioLink::update(telemetry);
    TelemetryUdp::update(telemetry);
    delay(1);
}
