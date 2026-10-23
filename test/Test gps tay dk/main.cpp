#include <Arduino.h>
#include <WiFi.h>
#include "RadioLink.h"
#include "TelemetryUdp.h"
#include "TestConfig.h"
namespace { RadioLink::Telemetry telemetry; uint32_t lastPrint = 0; }
void setup() {
    Serial.begin(115200); delay(300);
    Serial.println("BZ251 receiver -> UDP. Command 'o': reset local GPS origin.");
    Serial.print("nRF24: "); Serial.println(RadioLink::begin() ? "OK" : "FAILED");
    TelemetryUdp::begin();
}
void loop() {
    RadioLink::update(telemetry);
    TelemetryUdp::update(telemetry);
    while (Serial.available()) if (Serial.read() == 'o') { TelemetryUdp::resetOrigin(); Serial.println("Local GPS origin reset"); }
    if (!TestConfig::ECHO_CSV_USB && uint32_t(millis() - lastPrint) >= 1000) {
        lastPrint = millis();
        Serial.print("WiFi="); Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "WAIT");
        Serial.print(" UDP="); Serial.print(TestConfig::COMPUTER_IP); Serial.print(':'); Serial.print(TestConfig::UDP_PORT);
        Serial.print(" radio ok/fail="); Serial.print(telemetry.ok); Serial.print('/'); Serial.print(telemetry.failed);
        Serial.print(" snapshot="); Serial.print(telemetry.sample.sequence);
        Serial.print(" incomplete="); Serial.print(telemetry.incomplete);
        Serial.print(" ageMs="); Serial.println(telemetry.generation ? millis() - telemetry.receivedMs : 0xFFFFFFFFUL);
    }
    delay(1);
}
