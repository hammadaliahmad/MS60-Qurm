// ESP32-S3 implementation of the Board interface for the MS-60 tray:
// Heltec WiFi LoRa 32 V3 + IO board. Arduino framework.
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <SPI.h>
#include <Wire.h>

#include "../../hal/hal.h"
#include "pins.h"

class SFE_UBLOX_GNSS_SERIAL;
class ICM_20948_I2C;
class Adafruit_BME280;
class Adafruit_AS7341;

namespace ms60 {

class Esp32Board : public Board {
public:
    bool begin();                 // returns false if a vital part did not answer
    void service();               // call every loop pass: radio IRQ, IMU fusion, GNSS parsing
    bool provisioned() const { return provisioned_; }
    void setNodeId(uint16_t id);
    void setNetworkKey(const uint8_t key[16]);
    void magCalibrate(uint32_t ms);  // hard-iron min/max while the boat is turned by hand

    // Board
    uint32_t millis() override { return ::millis(); }
    void setMotorPower(Side s, float watts) override;
    void brake(Side s) override;
    MotorTelemetry motor(Side s) override;
    ImuSample imu() override { return imu_; }
    GnssFix gnss() override { return fix_; }
    bool startSonar(SonarId id) override;
    PingResult pollSonar(SonarId id) override;
    bool startUltrasonic(uint8_t idx) override;
    PingResult pollUltrasonic(uint8_t idx) override;
    void setUvLed(bool on) override;
    OpticRaw readOptics() override;
    BatteryInfo battery() override;
    void setChargeLimit(float fraction) override;
    void setPropulsionRail(bool on) override;
    void setSensorRail(bool on) override;
    BayEnv bay() override;
    bool leakDetected() override { return digitalRead(pins::LEAK_PROBE) == LOW; }
    void armBeacon() override;
    bool radioSend(const uint8_t* data, size_t len) override;
    int radioReceive(uint8_t* buf, size_t max, int16_t* rssi) override;
    uint32_t radioAirtimeMs(size_t len) override;
    bool storeSave(const char* key, const void* data, size_t len) override;
    size_t storeLoad(const char* key, void* data, size_t max) override;
    uint16_t nodeId() override { return nodeId_; }
    void networkKey(uint8_t key[16]) override { memcpy(key, key_, 16); }
    void log(const char* fmt, ...) override;

private:
    // expander
    void exWrite(int pin, bool level);
    void exFlush();
    uint16_t exOut_ = 0;
    // INA226
    bool inaInit(uint8_t addr);
    float inaCurrent(uint8_t addr, float shuntOhm);
    float inaBusV(uint8_t addr);
    // TUSS4470
    void tussWrite(int csExPin, uint8_t reg, uint8_t val);
    void tussConfigure(int csExPin);
    static void sonarTask(void* arg);
    void capturePing(SonarId id);
    // IMU fusion
    void updateImu();
    // radio
    void startRx();
    static void IRAM_ATTR onRadioIrq();
    static volatile bool radioIrq_;
    // ultrasonic echo ISR
    static void IRAM_ATTR onEcho();
    static volatile uint32_t echoRise_, echoFall_;
    // tach ISRs
    static void IRAM_ATTR onTachPort();
    static void IRAM_ATTR onTachStbd();
    static volatile uint32_t tachCount_[2];
    uint32_t tachLastCount_[2] = {0, 0}, tachLastMs_ = 0;
    float rpm_[2] = {0, 0};
    float motorW_[2] = {0, 0};

    Preferences prefs_;
    SPIClass sonarSpi_{HSPI};
    SX1262* radio_ = nullptr;
    SFE_UBLOX_GNSS_SERIAL* gnss_ = nullptr;
    ICM_20948_I2C* icm_ = nullptr;
    Adafruit_BME280* bme_ = nullptr;
    Adafruit_AS7341* as7341_ = nullptr;
    bool haveBme_ = false, haveAs_ = false, haveIcm_ = false, haveGnss_ = false;

    ImuSample imu_;
    GnssFix fix_;
    uint32_t lastImuUs_ = 0;
    float magOff_[3] = {0, 0, 0};
    float declinationDeg_ = 2.0f;     // Marawah, 2026 (check the current WMM value)

    // sonar capture task hand-off
    TaskHandle_t sonarTaskHandle_ = nullptr;
    volatile int sonarRequest_ = -1;
    volatile bool sonarDone_ = false;
    PingResult sonarResult_;

    int activeUltra_ = -1;
    uint32_t ultraStartMs_ = 0;

    bool txBusy_ = false;
    uint32_t txStartMs_ = 0;
    uint8_t rxBuf_[256];
    int rxLen_ = 0;
    int16_t rxRssi_ = 0;

    double socCoulomb_ = 0.8;        // coulomb-counted state of charge
    uint32_t lastSocMs_ = 0;
    uint16_t nodeId_ = 0;
    uint8_t key_[16] = {0};
    bool provisioned_ = false;
};

}  // namespace ms60
