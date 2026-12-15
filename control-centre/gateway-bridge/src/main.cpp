// MS-60 gateway buoy bridge.
//
// The buoy does no decryption and keeps no fleet state: it hands every frame
// it hears to the control centre and transmits whatever the centre gives it.
// The centre (ms60-control/backend) holds the network key, decodes,
// acknowledges alerts, uploads routes and sends the 5-minute weather beacon
// that the boats treat as the gateway heartbeat (FW-22).
//
// Line protocol, 115200 baud on USB (or UDP datagrams with -DUPLINK_UDP):
//   buoy -> centre   RX <hex frame> <rssi dBm> <snr dB>
//                    GW <uptime s> <airtime ms in the last hour> <frames rx> <frames tx>   (every 60 s)
//                    ERR <reason>
//   centre -> buoy   TX <hex frame>
//
// The buoy also enforces the duty-cycle budget (FW-21) as a second line of
// defence: a TX that would push the rolling hour past 1 % is refused with
// "ERR duty", and the centre keeps it queued.
#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>

#include "core/config.h"

#ifdef UPLINK_UDP
#include <WiFi.h>
#include <WiFiUdp.h>
static WiFiUDP udp;
#endif

namespace {
// Heltec V3, fixed on the board (same as ms60-firmware/src/platform/esp32/pins.h)
constexpr int NSS = 8, SCK_ = 9, MOSI_ = 10, MISO_ = 11, RST = 12, BUSY = 13, DIO1 = 14;
constexpr float TCXO_V = 1.8f;
constexpr int VEXT = 36;  // powers the OLED; off to save energy on the buoy

SX1262 radio = new Module(NSS, DIO1, RST, BUSY);
volatile bool irq = false;
bool transmitting = false;
uint32_t rxCount = 0, txCount = 0;

// rolling one-hour airtime log: 64 slots of (time, ms)
struct Air { uint32_t t; uint16_t ms; };
Air air[64];
int airN = 0;

void IRAM_ATTR onIrq() { irq = true; }

uint32_t airtimeLastHour() {
    uint32_t now = millis(), sum = 0;
    int k = 0;
    for (int i = 0; i < airN; i++)
        if (now - air[i].t < 3600000UL) { air[k++] = air[i]; sum += air[i].ms; }
    airN = k;
    return sum;
}

void out(const char* line) {
    Serial.println(line);
#ifdef UPLINK_UDP
    if (WiFi.status() == WL_CONNECTED) {
        udp.beginPacket(CENTRE_HOST, CENTRE_PORT);
        udp.write((const uint8_t*)line, strlen(line));
        udp.write('\n');
        udp.endPacket();
    }
#endif
}

int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

void handleLine(char* s) {
    while (*s == ' ') s++;
    if (strncmp(s, "TX ", 3) != 0) return;
    uint8_t buf[ms60::cfg::MAX_FRAME];
    size_t n = 0;
    for (char* p = s + 3; p[0] && p[1] && n < sizeof buf; p += 2) {
        int a = hexval(p[0]), b = hexval(p[1]);
        if (a < 0 || b < 0) break;
        buf[n++] = uint8_t(a << 4 | b);
    }
    if (n < 14 || (buf[0] & 0xF0) != 0xA0) { out("ERR bad frame"); return; }
    uint32_t ms = uint32_t(radio.getTimeOnAir(n) / 1000);
    if (airtimeLastHour() + ms > uint32_t(ms60::cfg::DUTY_CYCLE * 3600000.0f)) { out("ERR duty"); return; }
    if (airN < 64) air[airN++] = {millis(), uint16_t(ms)};
    transmitting = true;
    int st = radio.transmit(buf, n);  // blocks for the airtime (~250-400 ms at SF9)
    transmitting = false;
    if (st != RADIOLIB_ERR_NONE) { char e[32]; snprintf(e, sizeof e, "ERR tx %d", st); out(e); }
    else txCount++;
    radio.startReceive();
}

char line[2 * 128 + 16];
size_t lineN = 0;
void pollInput(Stream& in) {
    while (in.available()) {
        char c = char(in.read());
        if (c == '\n' || c == '\r') {
            line[lineN] = 0;
            if (lineN) handleLine(line);
            lineN = 0;
        } else if (lineN < sizeof line - 1) {
            line[lineN++] = c;
        }
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(VEXT, OUTPUT);
    digitalWrite(VEXT, HIGH);
    SPI.begin(SCK_, MISO_, MOSI_, NSS);
    int st = radio.begin(ms60::cfg::RF_FREQ_MHZ, ms60::cfg::LORA_BW_KHZ, ms60::cfg::LORA_SF, ms60::cfg::LORA_CR, 0x12,
                         int8_t(ms60::cfg::RF_TX_DBM), 8, TCXO_V);
    if (st != RADIOLIB_ERR_NONE) {
        char e[32]; snprintf(e, sizeof e, "ERR radio %d", st);
        for (;;) { out(e); delay(5000); }
    }
    radio.setCurrentLimit(140);
    radio.setCRC(true);
    radio.setDio1Action(onIrq);
    radio.startReceive();
#ifdef UPLINK_UDP
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    udp.begin(CENTRE_PORT);
#endif
    out("GW boot MS-60 gateway bridge v1");
}

void loop() {
    if (irq && !transmitting) {
        irq = false;
        uint8_t buf[ms60::cfg::MAX_FRAME];
        size_t n = radio.getPacketLength();
        if (n > 0 && n <= sizeof buf && radio.readData(buf, n) == RADIOLIB_ERR_NONE) {
            rxCount++;
            char s[2 * sizeof buf + 40];
            size_t k = snprintf(s, sizeof s, "RX ");
            for (size_t i = 0; i < n; i++) k += snprintf(s + k, sizeof s - k, "%02x", buf[i]);
            snprintf(s + k, sizeof s - k, " %.0f %.1f", radio.getRSSI(), radio.getSNR());
            out(s);
        }
        radio.startReceive();
    }
    pollInput(Serial);
#ifdef UPLINK_UDP
    int len = udp.parsePacket();
    if (len > 0) {
        static char pkt[300];
        int r = udp.read(pkt, sizeof pkt - 1);
        pkt[r > 0 ? r : 0] = 0;
        for (char* p = strtok(pkt, "\n"); p; p = strtok(nullptr, "\n")) handleLine(p);
    }
    if (WiFi.status() != WL_CONNECTED) {
        static uint32_t lastTry = 0;
        if (millis() - lastTry > 30000) { lastTry = millis(); WiFi.reconnect(); }
    }
#endif
    static uint32_t lastHb = 0;
    if (millis() - lastHb > 60000) {
        lastHb = millis();
        char s[80];
        snprintf(s, sizeof s, "GW %lu %lu %lu %lu", (unsigned long)(millis() / 1000), (unsigned long)airtimeLastHour(),
                 (unsigned long)rxCount, (unsigned long)txCount);
        out(s);
    }
}
