#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include "Pins.h"
#include "TestConfig.h"
#include "RadioLink.h"
namespace {
SPIClass nrfSpi(HSPI);
RF24 radio(Pins::NRF_CE, Pins::NRF_CSN);
TestProtocol::Assembler assembler;
bool ready = false;
uint32_t requestSequence = 0, lastRequestUs = 0;
}
bool RadioLink::begin() {
    nrfSpi.begin(Pins::NRF_SCK, Pins::NRF_MISO, Pins::NRF_MOSI, Pins::NRF_CSN);
    ready = radio.begin(&nrfSpi); if (!ready) return false;
    radio.setChannel(TestConfig::RADIO_CHANNEL); radio.setDataRate(RF24_1MBPS); radio.setPALevel(RF24_PA_MIN);
    radio.setCRCLength(RF24_CRC_16); radio.setAutoAck(true); radio.enableDynamicPayloads(); radio.enableAckPayload();
    radio.setRetries(1, 3); radio.openWritingPipe(TestConfig::RADIO_ADDRESS); radio.stopListening();
    return true;
}
void RadioLink::update(Telemetry& out) {
    if (out.valid && uint32_t(millis() - out.receivedMs) > 1000) out.valid = false;
    if (!ready || uint32_t(micros() - lastRequestUs) < TestConfig::POLL_US) return;
    lastRequestUs = micros();
    TestProtocol::Request request {TestProtocol::MAGIC, TestProtocol::VERSION, 0, requestSequence++};
    if (radio.write(&request, sizeof(request))) ++out.ok; else ++out.failed;
    while (radio.available()) {
        const uint8_t length = radio.getDynamicPayloadSize();
        if (!length || length > 32) { radio.flush_rx(); break; }
        uint8_t bytes[32]; radio.read(bytes, length);
        if (length != sizeof(TestProtocol::Fragment)) continue;
        TestProtocol::Fragment f; memcpy(&f, bytes, sizeof(f));
        if (assembler.accept(f, out.sample)) { out.valid = true; out.receivedMs = millis(); ++out.generation; }
    }
    out.incomplete = assembler.dropped;
}
