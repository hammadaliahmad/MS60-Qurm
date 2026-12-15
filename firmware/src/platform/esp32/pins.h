// Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) pin map for the MS-60 tray.
//
// The SX1262 and OLED pins are fixed by the Heltec board. Everything else
// is a PROPOSED map for the IO board: the dossier names the parts but has no
// schematic, so check every line against the real IO board before power-up.
#pragma once
#include <stdint.h>

namespace ms60 {
namespace pins {

// --- SX1262 (fixed on the Heltec V3)
constexpr int LORA_NSS = 8, LORA_SCK = 9, LORA_MOSI = 10, LORA_MISO = 11;
constexpr int LORA_RST = 12, LORA_BUSY = 13, LORA_DIO1 = 14;
constexpr float LORA_TCXO_V = 1.8f;

// --- on-board
constexpr int LED_STATUS = 35;        // white LED, visible through the lid (leak/humidity blink codes)
constexpr int VEXT_CTRL = 36;         // LOW = Vext (3.3 V to the OLED header) on
constexpr int OLED_SDA = 17, OLED_SCL = 18, OLED_RST = 21;  // OLED unused in the boat

// --- sensor I2C bus (Wire1): ICM-20948, BME280, AS7341, 3 x INA226, PCA9555
constexpr int I2C_SDA = 41, I2C_SCL = 42;
constexpr uint32_t I2C_HZ = 400000;
constexpr uint8_t ADDR_ICM20948 = 0x69, ADDR_BME280 = 0x76, ADDR_AS7341 = 0x39;
constexpr uint8_t ADDR_INA_PORT = 0x40, ADDR_INA_STBD = 0x41, ADDR_INA_BATT = 0x44, ADDR_INA_SOLAR = 0x45;
constexpr uint8_t ADDR_PCA9555 = 0x20;

// --- GNSS u-blox M10 (UART1)
constexpr int GNSS_RX = 47, GNSS_TX = 48;
constexpr uint32_t GNSS_BAUD = 38400;

// --- ESCs: 50 Hz servo pulses, 1500 us neutral, bidirectional
constexpr int ESC_PORT = 19, ESC_STBD = 20;   // USB D-/D+: the Heltec V3 programs through its CP2102
constexpr int TACH_PORT = 38, TACH_STBD = 39; // ESC RPM output (one pulse per electrical rev)

// --- analog (ADC1 only: ADC2 is unusable with the radio busy)
constexpr int ADC_NTC_ESC_PORT = 2, ADC_NTC_ESC_STBD = 3;
constexpr int ADC_SONAR_FWD = 4, ADC_SONAR_DEPTH = 5;  // TUSS4470 VOUT (envelope)
constexpr int ADC_NTC_CELLS = 6;                       // BMS cell NTC (10k B3950)

// --- TUSS4470 x2 on their own SPI bus (HSPI)
constexpr int SONAR_SCK = 33, SONAR_MOSI = 34, SONAR_MISO = 26;
constexpr int SONAR_BURST_FWD = 46, SONAR_BURST_DEPTH = 45;  // IO2 burst input (strapping pins: outputs only after boot)

// --- ultrasonics: one shared, diode-OR'd echo line (only one probe fires at a time, FW-9)
constexpr int ULTRA_ECHO = 7;

// --- misc
constexpr int LEAK_PROBE = 40;        // LOW = water across the probe

// --- PCA9555 expander pins (port 0 = bits 0-7, port 1 = bits 8-15)
namespace ex {
constexpr int ULTRA_TRIG0 = 0;        // 0..5 = trigger of ultrasonic 0..5 (see hal.h order)
constexpr int CS_SONAR_FWD = 6, CS_SONAR_DEPTH = 7;
constexpr int MPPT_EN0 = 8;           // 8..11 = enable of MPPT string 0..3
constexpr int RAIL_PROPULSION = 12;   // propulsion branch load switch
constexpr int RAIL_SENSORS = 13;      // sonar AFEs, ultrasonics, optics
constexpr int BEACON_ARM = 14;        // recovery beacon: arm line (it has its own cell)
constexpr int UV_LED = 15;            // 365 nm LED driver enable (10 ms pulses; I2C latency ~0.1 ms)
}  // namespace ex

}  // namespace pins
}  // namespace ms60
