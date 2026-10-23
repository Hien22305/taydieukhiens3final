#pragma once
#include "TestProtocol.h"
namespace RadioLink {
struct Telemetry {
    TestProtocol::Snapshot sample {};
    bool valid = false;
    uint32_t receivedMs = 0, generation = 0;
    uint32_t ok = 0, failed = 0, incomplete = 0;
};
bool begin();
void update(Telemetry& out);
}
