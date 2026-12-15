#include "esp32_board.h"

#include <Adafruit_AS7341.h>
#include <Adafruit_BME280.h>
#include <ICM_20948.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <esp_mac.h>
#include <stdarg.h>

#include <algorithm>

#include "../../core/config.h"
#include "../../core/geo.h"
#include "../../core/sensing.h"

namespace ms60 {

volatile bool Esp32Board::radioIrq_ = false;
volatile uint32_t Esp32Board::echoRise_ = 0, Esp32Board::echoFall_ = 0;
volatile uint32_t Esp32Board::tachCount_[2] = {0, 0};

static Esp32Board* g_board = nullptr;
static TwoWire& bus = Wire1;

// ------------------------------------------------------------------ calibration
// ESC pulse width for a requested shaft power. Power ~ rpm^3 and rpm ~
// throttle, so throttle ~ (P / Pmax)^(1/3). Replace with a bench table.
static constexpr float ESC_DEADBAND_US = 25;   // ESC neutral band (check your ESC)
static constexpr float ESC_SPAN_US = 475;
static constexpr float SHUNT_MOTOR_OHM = 0.010f, SHUNT_BATT_OHM = 0.005f, SHUNT_SOLAR_OHM = 0.010f;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmAttach(int pin, int) { ledcAttach(pin, 50, 16); }
static void pwmWriteUs(int pin, int, float us) { ledcWrite(pin, uint32_t(us / 20000.0f * 65535)); }
#else
static void pwmAttach(int pin, int ch) { ledcSetup(ch, 50, 16); ledcAttachPin(pin, ch); }
static void pwmWriteUs(int, int ch, float us) { ledcWrite(ch, uint32_t(us / 20000.0f * 65535)); }
#endif

static float ntcCelsius(int pin) {
    // 10k NTC B3950 to GND, 10k pull-up to 3.3 V.
    int mv = analogReadMilliVolts(pin);
    if (mv <= 10 || mv >= 3290) return -99;
    float r = 10000.0f * mv / (3300.0f - mv);
    return 1.0f / (logf(r / 10000.0f) / 3950.0f + 1.0f / 298.15f) - 273.15f;
}

// ------------------------------------------------------------------ begin
bool Esp32Board::begin() {
    g_board = this;
    Serial.begin(115200);
    prefs_.begin("ms60", false);

    // identity and network key (set once over the serial console)
    nodeId_ = prefs_.getUShort("node_id", 0);
    if (!nodeId_) {
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
        nodeId_ = uint16_t(0x0100 | mac[5]);  // never 0 (gateway) or 0xFFFF
    }
    provisioned_ = prefs_.getBytes("net_key", key_, 16) == 16;

    pinMode(pins::LED_STATUS, OUTPUT);
    pinMode(pins::LEAK_PROBE, INPUT_PULLUP);
    pinMode(pins::VEXT_CTRL, OUTPUT);
    digitalWrite(pins::VEXT_CTRL, HIGH);  // OLED rail off: saves ~5 mA

    bus.begin(pins::I2C_SDA, pins::I2C_SCL, pins::I2C_HZ);

    // expander: all outputs, everything off, then sensor + propulsion rails on
    bus.beginTransmission(pins::ADDR_PCA9555);
    bus.write(0x06); bus.write(0x00); bus.write(0x00);
    bool ok = bus.endTransmission() == 0;
    exOut_ = 0;
    for (int i = 0; i < 4; i++) exOut_ |= 1u << (pins::ex::MPPT_EN0 + i);
    exOut_ |= 1u << pins::ex::CS_SONAR_FWD | 1u << pins::ex::CS_SONAR_DEPTH;  // CS idle high
    exFlush();

    // ESCs: arm at neutral for 3 s (most bidirectional ESCs need this)
    pwmAttach(pins::ESC_PORT, 0);
    pwmAttach(pins::ESC_STBD, 1);
    pwmWriteUs(pins::ESC_PORT, 0, 1500);
    pwmWriteUs(pins::ESC_STBD, 1, 1500);
    pinMode(pins::TACH_PORT, INPUT);
    pinMode(pins::TACH_STBD, INPUT);
    attachInterrupt(pins::TACH_PORT, onTachPort, RISING);
    attachInterrupt(pins::TACH_STBD, onTachStbd, RISING);

    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    inaInit(pins::ADDR_INA_PORT);
    inaInit(pins::ADDR_INA_STBD);
    inaInit(pins::ADDR_INA_BATT);
    inaInit(pins::ADDR_INA_SOLAR);

    // IMU
    icm_ = new ICM_20948_I2C();
    haveIcm_ = icm_->begin(bus, 1) == ICM_20948_Stat_Ok;
    prefs_.getBytes("mag_off", magOff_, sizeof magOff_);

    // GNSS: UBX only, 5 Hz PVT + DOP, automatic (non-blocking) messages
    Serial1.begin(pins::GNSS_BAUD, SERIAL_8N1, pins::GNSS_RX, pins::GNSS_TX);
    gnss_ = new SFE_UBLOX_GNSS_SERIAL();
    haveGnss_ = gnss_->begin(Serial1);
    if (haveGnss_) {
        gnss_->setUART1Output(COM_TYPE_UBX);
        gnss_->setNavigationFrequency(5);
        gnss_->setDynamicModel(DYN_MODEL_SEA);
        gnss_->setAutoPVT(true);
        gnss_->setAutoDOP(true);
    }

    // bay environment and optics
    bme_ = new Adafruit_BME280();
    haveBme_ = bme_->begin(pins::ADDR_BME280, &bus);
    as7341_ = new Adafruit_AS7341();
    haveAs_ = as7341_->begin(pins::ADDR_AS7341, &bus);
    if (haveAs_) {
        // ~2.8 ms per SMUX pass: (ATIME + 1) * (ASTEP + 1) * 2.78 us
        as7341_->setATIME(0);
        as7341_->setASTEP(999);
        as7341_->setGain(AS7341_GAIN_128X);
    }

    // ultrasonic shared echo
    pinMode(pins::ULTRA_ECHO, INPUT);
    attachInterrupt(pins::ULTRA_ECHO, onEcho, CHANGE);

    // sonar AFEs and their capture task on core 0 (the main loop runs on core 1)
    sonarSpi_.begin(pins::SONAR_SCK, pins::SONAR_MISO, pins::SONAR_MOSI, -1);
    pinMode(pins::SONAR_BURST_FWD, OUTPUT);
    pinMode(pins::SONAR_BURST_DEPTH, OUTPUT);
    tussConfigure(pins::ex::CS_SONAR_FWD);
    tussConfigure(pins::ex::CS_SONAR_DEPTH);
    xTaskCreatePinnedToCore(sonarTask, "sonar", 4096, this, 5, &sonarTaskHandle_, 0);

    // radio
    SPI.begin(pins::LORA_SCK, pins::LORA_MISO, pins::LORA_MOSI, pins::LORA_NSS);
    radio_ = new SX1262(new Module(pins::LORA_NSS, pins::LORA_DIO1, pins::LORA_RST, pins::LORA_BUSY, SPI));
    int st = radio_->begin(cfg::RF_FREQ_MHZ, cfg::LORA_BW_KHZ, cfg::LORA_SF, cfg::LORA_CR, 0x12,
                           int8_t(cfg::RF_TX_DBM), 8, pins::LORA_TCXO_V);
    if (st == RADIOLIB_ERR_NONE) {
        radio_->setDio2AsRfSwitch(true);
        radio_->setCurrentLimit(140);
        radio_->setCRC(true);
        radio_->setDio1Action(onRadioIrq);
        startRx();
    } else {
        log("SX1262 init failed (%d)", st);
        ok = false;
    }

    log("board: imu %d gnss %d bme %d as7341 %d expander %d key %s node %u", haveIcm_, haveGnss_, haveBme_,
        haveAs_, ok, provisioned_ ? "set" : "MISSING", nodeId_);
    delay(3000);  // ESC arming at neutral
    return ok && haveIcm_ && haveGnss_;
}

void Esp32Board::setNodeId(uint16_t id) { nodeId_ = id; prefs_.putUShort("node_id", id); }
void Esp32Board::setNetworkKey(const uint8_t k[16]) { memcpy(key_, k, 16); prefs_.putBytes("net_key", k, 16); provisioned_ = true; }

// ------------------------------------------------------------------ service
void Esp32Board::service() {
    updateImu();
    if (haveGnss_ && gnss_->getPVT()) {
        GnssFix f;
        uint8_t ft = gnss_->getFixType();
        f.valid = gnss_->getGnssFixOk() && (ft == 3 || ft == 4);
        f.lat_deg = gnss_->getLatitude() * 1e-7;
        f.lon_deg = gnss_->getLongitude() * 1e-7;
        f.sats = gnss_->getSIV();
        f.hdop = gnss_->getHorizontalDOP() * 0.01f;
        f.sog_ms = gnss_->getGroundSpeed() * 0.001f;
        f.cog_deg = gnss_->getHeading() * 1e-5f;
        f.utc = gnss_->getUnixEpoch();
        fix_ = f;
    }
    // RPM from tach pulses, every 100 ms (sign from the commanded direction)
    uint32_t now = ::millis();
    if (now - tachLastMs_ >= 100) {
        float dt = (now - tachLastMs_) / 60000.0f;
        for (int i = 0; i < 2; i++) {
            uint32_t c = tachCount_[i];
            float r = (c - tachLastCount_[i]) / dt / 7.0f;  // ASSUMED 7 pole pairs
            rpm_[i] = motorW_[i] < 0 ? -r : r;
            tachLastCount_[i] = c;
        }
        tachLastMs_ = now;
    }
    // radio interrupt: either TX done or a packet arrived
    if (radioIrq_) {
        radioIrq_ = false;
        if (txBusy_) {
            radio_->finishTransmit();
            txBusy_ = false;
            startRx();
        } else {
            size_t n = radio_->getPacketLength();
            if (n > 0 && n <= sizeof rxBuf_ && radio_->readData(rxBuf_, n) == RADIOLIB_ERR_NONE) {
                rxLen_ = int(n);
                rxRssi_ = int16_t(radio_->getRSSI());
            }
            startRx();
        }
    }
    if (txBusy_ && now - txStartMs_ > 5000) { txBusy_ = false; startRx(); }  // lost IRQ guard
}

// ------------------------------------------------------------------ IMU
void Esp32Board::updateImu() {
    if (!haveIcm_ || !icm_->dataReady()) return;
    icm_->getAGMT();
    uint32_t us = micros();
    float dt = lastImuUs_ ? (us - lastImuUs_) * 1e-6f : 0.01f;
    lastImuUs_ = us;
    // Axes: chip X forward, Y to port, Z up when the tray is level (check
    // the tray drawing and flip signs here if the chip is mounted otherwise).
    float ax = icm_->accX(), ay = icm_->accY(), az = icm_->accZ();   // mg
    float gx = icm_->gyrX(), gy = icm_->gyrY(), gz = icm_->gyrZ();   // dps
    float mx = icm_->magX() - magOff_[0], my = icm_->magY() - magOff_[1], mz = icm_->magZ() - magOff_[2];
    // Roll/pitch: complementary filter. Roll is full-range so a capsize
    // (|roll| > 120 deg) is seen.
    float accRoll = rad2deg(atan2f(-ay, az));
    float accPitch = rad2deg(atan2f(ax, sqrtf(ay * ay + az * az)));
    float k = clampf(dt / 0.5f, 0, 1);
    imu_.roll_deg = wrap180(imu_.roll_deg + gx * dt + wrap180(accRoll - (imu_.roll_deg + gx * dt)) * k);
    imu_.pitch_deg = imu_.pitch_deg + gy * dt + (accPitch - (imu_.pitch_deg + gy * dt)) * k;
    imu_.yaw_rate_dps = -gz;  // + = turning to starboard
    imu_.accel_g = sqrtf(ax * ax + ay * ay + az * az) / 1000.0f;
    // Tilt-compensated compass. The AK09916 axes differ from the gyro's:
    // X same, Y and Z inverted.
    float r = deg2rad(imu_.roll_deg), p = deg2rad(imu_.pitch_deg);
    float mX = mx, mY = -my, mZ = -mz;
    float xh = mX * cosf(p) + mZ * sinf(p);
    float yh = mX * sinf(r) * sinf(p) + mY * cosf(r) - mZ * sinf(r) * cosf(p);
    imu_.mag_heading_deg = wrap360(rad2deg(atan2f(-yh, xh)) + declinationDeg_);
    imu_.valid = true;
}

void Esp32Board::magCalibrate(uint32_t ms) {
    float lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
    uint32_t t0 = ::millis();
    log("compass: turn the boat slowly through two full circles, all attitudes");
    while (::millis() - t0 < ms) {
        if (icm_->dataReady()) {
            icm_->getAGMT();
            float v[3] = {icm_->magX(), icm_->magY(), icm_->magZ()};
            for (int i = 0; i < 3; i++) { lo[i] = fminf(lo[i], v[i]); hi[i] = fmaxf(hi[i], v[i]); }
        }
        delay(10);
    }
    for (int i = 0; i < 3; i++) magOff_[i] = 0.5f * (lo[i] + hi[i]);
    prefs_.putBytes("mag_off", magOff_, sizeof magOff_);
    log("compass hard-iron offsets %.1f %.1f %.1f uT", magOff_[0], magOff_[1], magOff_[2]);
}

// ------------------------------------------------------------------ motors
void Esp32Board::setMotorPower(Side s, float w) {
    int i = int(s);
    motorW_[i] = w;
    float frac = cbrtf(fminf(fabsf(w), cfg::MAX_THRUST_W_PER_SIDE) / cfg::MAX_THRUST_W_PER_SIDE);
    float us = 1500;
    if (fabsf(w) > 0.02f) us = 1500 + (w > 0 ? 1 : -1) * (ESC_DEADBAND_US + ESC_SPAN_US * frac);
    pwmWriteUs(i == 0 ? pins::ESC_PORT : pins::ESC_STBD, i, us);
}

void Esp32Board::brake(Side s) {
    // With "brake" enabled in the ESC settings, neutral is an active brake.
    int i = int(s);
    motorW_[i] = 0;
    pwmWriteUs(i == 0 ? pins::ESC_PORT : pins::ESC_STBD, i, 1500);
}

MotorTelemetry Esp32Board::motor(Side s) {
    MotorTelemetry t;
    int i = int(s);
    t.rpm = rpm_[i];
    t.current_a = inaCurrent(i == 0 ? pins::ADDR_INA_PORT : pins::ADDR_INA_STBD, SHUNT_MOTOR_OHM);
    t.esc_temp_c = ntcCelsius(i == 0 ? pins::ADC_NTC_ESC_PORT : pins::ADC_NTC_ESC_STBD);
    t.stalled = fabsf(motorW_[i]) > 0.5f && fabsf(t.rpm) < 100 && t.current_a > 0.3f;
    return t;
}

void IRAM_ATTR Esp32Board::onTachPort() { tachCount_[0]++; }
void IRAM_ATTR Esp32Board::onTachStbd() { tachCount_[1]++; }

// ------------------------------------------------------------------ expander
void Esp32Board::exWrite(int pin, bool level) {
    uint16_t v = level ? (exOut_ | (1u << pin)) : (exOut_ & ~(1u << pin));
    if (v == exOut_) return;
    exOut_ = v;
    exFlush();
}

void Esp32Board::exFlush() {
    bus.beginTransmission(pins::ADDR_PCA9555);
    bus.write(0x02);
    bus.write(uint8_t(exOut_));
    bus.write(uint8_t(exOut_ >> 8));
    bus.endTransmission();
}

// ------------------------------------------------------------------ INA226
bool Esp32Board::inaInit(uint8_t a) {
    bus.beginTransmission(a);
    bus.write(0x00);   // config: 16 averages, 1.1 ms conversions, continuous shunt + bus
    bus.write(0x45);
    bus.write(0x27);
    return bus.endTransmission() == 0;
}

static int16_t inaRead(uint8_t a, uint8_t reg) {
    bus.beginTransmission(a);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return 0;
    if (bus.requestFrom(int(a), 2) != 2) return 0;
    return int16_t(bus.read() << 8 | bus.read());
}

float Esp32Board::inaCurrent(uint8_t a, float shunt) { return inaRead(a, 0x01) * 2.5e-6f / shunt; }
float Esp32Board::inaBusV(uint8_t a) { return uint16_t(inaRead(a, 0x02)) * 1.25e-3f; }

// ------------------------------------------------------------------ TUSS4470 sonars
// 16-bit SPI frame, mode 1: [15] R/W (1 = read) [14:9] address [8] odd parity
// over the frame, [7:0] data. Register values below are STARTING POINTS for
// a 455 kHz transducer: check them against the TUSS4470 datasheet and tune
// on the bench.
void Esp32Board::tussWrite(int cs, uint8_t reg, uint8_t val) {
    uint16_t f = uint16_t((reg & 0x3F) << 9 | val);
    if (!(__builtin_popcount(f) & 1)) f |= 1u << 8;  // odd parity
    exWrite(cs, false);
    sonarSpi_.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    sonarSpi_.transfer16(f);
    sonarSpi_.endTransaction();
    exWrite(cs, true);
}

void Esp32Board::tussConfigure(int cs) {
    tussWrite(cs, 0x10, 0x00);  // BPF_CONFIG_1: band-pass centre (set for 455 kHz from the datasheet table)
    tussWrite(cs, 0x11, 0x00);  // BPF_CONFIG_2: Q
    tussWrite(cs, 0x12, 0x00);  // DEV_CTRL_1: log-amp gain
    tussWrite(cs, 0x13, 0x00);  // DEV_CTRL_2
    tussWrite(cs, 0x14, 0x00);  // DEV_CTRL_3: IO mode 0 (IO2 = burst input)
    tussWrite(cs, 0x16, 0x00);  // VDRV_CTRL: drive voltage
    tussWrite(cs, 0x1A, 0x10);  // BURST_PULSE: 16 pulses
}

void Esp32Board::sonarTask(void* arg) {
    auto* self = static_cast<Esp32Board*>(arg);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int id = self->sonarRequest_;
        if (id >= 0) self->capturePing(SonarId(id));
    }
}

void Esp32Board::capturePing(SonarId id) {
    // 455 kHz burst on IO2: 16 cycles via LEDC, then sample the TUSS4470
    // envelope (VOUT) at ~20 kHz for the 4 m gate (5.2 ms) and pick echoes.
    const int burstPin = id == SonarId::Forward ? pins::SONAR_BURST_FWD : pins::SONAR_BURST_DEPTH;
    const int adcPin = id == SonarId::Forward ? pins::ADC_SONAR_FWD : pins::ADC_SONAR_DEPTH;
    const float maxM = id == SonarId::Forward ? cfg::FLS_MAX_RANGE_M : 3.0f;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(burstPin, 455000, 4);
    ledcWrite(burstPin, 8);
    delayMicroseconds(35);  // 16 cycles at 455 kHz
    ledcWrite(burstPin, 0);
    ledcDetach(burstPin);
#else
    ledcSetup(4, 455000, 4);
    ledcAttachPin(burstPin, 4);
    ledcWrite(4, 8);
    delayMicroseconds(35);
    ledcWrite(4, 0);
    ledcDetachPin(burstPin);
#endif
    static uint16_t env[128];
    const float sampleHz = 20000;
    const size_t n = size_t(maxM * 2 / cfg::SOUND_SPEED_WATER * sampleHz) + 1;
    uint32_t t0 = micros();
    for (size_t i = 0; i < n && i < 128; i++) {
        while (micros() - t0 < i * 50) {}
        env[i] = uint16_t(analogRead(adcPin));
    }
    // Noise floor: median of the last quarter (beyond most targets).
    uint16_t tail[32];
    size_t m = 0;
    for (size_t i = n * 3 / 4; i < n && m < 32; i++) tail[m++] = env[i];
    std::sort(tail, tail + m);
    uint16_t floorV = m ? tail[m / 2] : 100;
    if (floorV < 40) floorV = 40;
    PingResult r;
    r.n = detectEchoes(env, n < 128 ? n : 128, sampleHz, cfg::SOUND_SPEED_WATER, cfg::FLS_MIN_RANGE_M, maxM, floorV,
                       r.echoes, 6);
    r.done = true;
    sonarResult_ = r;
    sonarDone_ = true;
}

bool Esp32Board::startSonar(SonarId id) {
    // One transducer at a time (FW-9); a finished but unread ping frees the slot.
    if ((sonarRequest_ >= 0 && !sonarDone_) || activeUltra_ >= 0) return false;
    sonarDone_ = false;
    sonarRequest_ = int(id);
    xTaskNotifyGive(sonarTaskHandle_);
    return true;
}

PingResult Esp32Board::pollSonar(SonarId id) {
    PingResult r;
    if (sonarRequest_ != int(id) || !sonarDone_) return r;
    r = sonarResult_;
    sonarRequest_ = -1;
    return r;
}

// ------------------------------------------------------------------ ultrasonics
void IRAM_ATTR Esp32Board::onEcho() {
    if (digitalRead(pins::ULTRA_ECHO)) echoRise_ = micros();
    else echoFall_ = micros();
}

bool Esp32Board::startUltrasonic(uint8_t i) {
    if ((sonarRequest_ >= 0 && !sonarDone_) || activeUltra_ >= 0) return false;
    sonarRequest_ = -1;
    echoRise_ = echoFall_ = 0;
    exWrite(pins::ex::ULTRA_TRIG0 + i, true);   // > 10 us high (I2C write takes ~100 us)
    exWrite(pins::ex::ULTRA_TRIG0 + i, false);
    activeUltra_ = i;
    ultraStartMs_ = ::millis();
    return true;
}

PingResult Esp32Board::pollUltrasonic(uint8_t i) {
    PingResult r;
    if (activeUltra_ != int(i)) return r;
    uint32_t rise = echoRise_, fall = echoFall_;
    bool complete = rise && fall && fall > rise;
    if (!complete && ::millis() - ultraStartMs_ < 35) return r;
    activeUltra_ = -1;
    r.done = true;
    if (complete) {
        float c = 331.3f + 0.606f * bay().temp_c;  // speed of sound in air
        float d = (fall - rise) * 1e-6f * c * 0.5f;
        if (d >= cfg::ULTRA_MIN_M && d <= cfg::ULTRA_MAX_M) r.echoes[r.n++] = {d, 1};
    }
    return r;
}

// ------------------------------------------------------------------ optics
void Esp32Board::setUvLed(bool on) { exWrite(pins::ex::UV_LED, on); }

OpticRaw Esp32Board::readOptics() {
    OpticRaw o;
    if (!haveAs_ || !as7341_->readAllChannels()) return o;  // two SMUX passes, ~6 ms
    o.ch415 = as7341_->getChannel(AS7341_CHANNEL_415nm_F1);
    o.ch445 = as7341_->getChannel(AS7341_CHANNEL_445nm_F2);
    o.ch680 = as7341_->getChannel(AS7341_CHANNEL_680nm_F8);
    o.full_scale = 65535;
    o.valid = true;
    return o;
}

// ------------------------------------------------------------------ power
BatteryInfo Esp32Board::battery() {
    BatteryInfo b;
    uint32_t now = ::millis();
    float i = inaCurrent(pins::ADDR_INA_BATT, SHUNT_BATT_OHM);  // + = charging
    b.voltage = inaBusV(pins::ADDR_INA_BATT);
    float solarI = inaCurrent(pins::ADDR_INA_SOLAR, SHUNT_SOLAR_OHM);
    b.charge_w = fmaxf(0, solarI * b.voltage);
    b.load_w = fmaxf(0, b.charge_w - i * b.voltage);
    if (lastSocMs_) socCoulomb_ += i * (now - lastSocMs_) / 3.6e6 / 12.0;  // 12 Ah pack
    lastSocMs_ = now;
    // LiFePO4 is flat; re-anchor only at the ends of the curve.
    if (b.voltage > 14.2f && fabsf(i) < 0.1f) socCoulomb_ = 1.0;
    if (b.voltage < 12.0f) socCoulomb_ = fmin(socCoulomb_, 0.10);
    socCoulomb_ = fmax(0.0, fmin(1.0, socCoulomb_));
    b.soc = float(socCoulomb_);
    b.cell_temp_c = ntcCelsius(pins::ADC_NTC_CELLS);
    return b;
}

void Esp32Board::setChargeLimit(float f) {
    // Coarse derating: enable 0 to 4 of the per-string MPPTs. The LT8491s
    // also accept a charge-current limit over I2C (finer control, later).
    int n = int(roundf(clampf(f, 0, 1) * 4));
    for (int i = 0; i < 4; i++) exWrite(pins::ex::MPPT_EN0 + i, i < n);
}

void Esp32Board::setPropulsionRail(bool on) {
    if (!on) { setMotorPower(Side::Port, 0); setMotorPower(Side::Stbd, 0); }
    exWrite(pins::ex::RAIL_PROPULSION, on);
}
void Esp32Board::setSensorRail(bool on) { exWrite(pins::ex::RAIL_SENSORS, on); }

BayEnv Esp32Board::bay() {
    BayEnv e;
    if (!haveBme_) return e;
    e.temp_c = bme_->readTemperature();
    e.pressure_kpa = bme_->readPressure() / 1000.0f;
    e.humidity_pct = bme_->readHumidity();
    e.valid = !isnan(e.temp_c);
    return e;
}

void Esp32Board::armBeacon() { exWrite(pins::ex::BEACON_ARM, true); }

// ------------------------------------------------------------------ radio
void IRAM_ATTR Esp32Board::onRadioIrq() { radioIrq_ = true; }

void Esp32Board::startRx() { radio_->startReceive(); }

bool Esp32Board::radioSend(const uint8_t* d, size_t n) {
    if (!radio_ || txBusy_ || !provisioned_) return false;
    if (radio_->startTransmit(const_cast<uint8_t*>(d), n) != RADIOLIB_ERR_NONE) { startRx(); return false; }
    txBusy_ = true;
    txStartMs_ = ::millis();
    return true;
}

int Esp32Board::radioReceive(uint8_t* buf, size_t max, int16_t* rssi) {
    if (!rxLen_) return 0;
    int n = rxLen_;
    rxLen_ = 0;
    if (size_t(n) > max) return 0;
    memcpy(buf, rxBuf_, n);
    *rssi = rxRssi_;
    return n;
}

uint32_t Esp32Board::radioAirtimeMs(size_t len) { return uint32_t(radio_->getTimeOnAir(len) / 1000); }

// ------------------------------------------------------------------ storage, log
bool Esp32Board::storeSave(const char* key, const void* data, size_t len) {
    return prefs_.putBytes(key, data, len) == len;
}
size_t Esp32Board::storeLoad(const char* key, void* data, size_t max) {
    size_t n = prefs_.getBytesLength(key);
    if (!n || n > max) return 0;
    return prefs_.getBytes(key, data, max);
}

void Esp32Board::log(const char* fmt, ...) {
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    Serial.println(buf);
}

}  // namespace ms60
