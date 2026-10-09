#pragma once
#include <Arduino.h>
namespace TestConfig {
constexpr uint8_t RADIO_CHANNEL = 76;
constexpr uint8_t RADIO_ADDRESS[6] = "BZ251";
constexpr uint32_t POLL_US = 3000; // six 24-byte fragments per snapshot
constexpr uint16_t UDP_PORT = 8080;
constexpr bool ECHO_CSV_USB = false;
constexpr char WIFI_SSID[] = "Trung 2.4G";
constexpr char WIFI_PASSWORD[] = "trung1234";
constexpr char COMPUTER_IP[] = "192.168.1.8";
}
