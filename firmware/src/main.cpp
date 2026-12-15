// MS-60 Qurm: ESP32-S3 entry point (Heltec WiFi LoRa 32 V3).
//
// Serial console (115200 baud, USB) for provisioning and bench work:
//   id <n>            set this boat's node id (1..65534)
//   key <32 hex>      set the 128-bit network key (same on every boat and the gateway)
//   magcal            60 s compass hard-iron calibration (turn the boat by hand)
//   dev <0|1|2> <deg> compass deviation at idle / cruise / full motor load (FW-12)
//   status            print mode, position, faults
//   reboot
#include <Arduino.h>
#include <esp_task_wdt.h>

#include "core/boat.h"
#include "platform/esp32/esp32_board.h"

using namespace ms60;

static Esp32Board board;
static Boat boat;
static constexpr uint8_t NET_ID = 1;   // one id per reserve / fleet

static bool parseHexKey(const String& s, uint8_t out[16]) {
    if (s.length() != 32) return false;
    for (int i = 0; i < 16; i++) {
        char b[3] = {s[2 * i], s[2 * i + 1], 0};
        char* end;
        long v = strtol(b, &end, 16);
        if (*end) return false;
        out[i] = uint8_t(v);
    }
    return true;
}

static void console() {
    if (!Serial.available()) return;
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("id ")) {
        long id = line.substring(3).toInt();
        if (id > 0 && id < 0xFFFF) { board.setNodeId(uint16_t(id)); Serial.println("ok, reboot to apply"); }
    } else if (line.startsWith("key ")) {
        uint8_t k[16];
        if (parseHexKey(line.substring(4), k)) { board.setNetworkKey(k); Serial.println("ok, reboot to apply"); }
        else Serial.println("need 32 hex digits");
    } else if (line == "magcal") {
        board.magCalibrate(60000);
    } else if (line.startsWith("dev ")) {
        int load = line.substring(4, 5).toInt();
        float deg = line.substring(6).toFloat();
        HeadingEstimator::Deviation d;
        board.storeLoad("compass_dev", &d, sizeof d);
        if (load >= 0 && load < 3) { d.offsetDeg[load] = deg; board.storeSave("compass_dev", &d, sizeof d); }
        Serial.println("ok, reboot to apply");
    } else if (line == "status") {
        Vec2 p = boat.position();
        Serial.printf("node %u mode %s pos %.1f,%.1f hdg %.0f v %.2f faults 0x%04x soc %.0f%% alerts %u route v%u wp %u\n",
                      board.nodeId(), Boat::modeName(boat.mode()), p.x, p.y, boat.heading(), boat.speed(),
                      boat.faults(), boat.energy().soc() * 100, boat.alerts().pending(), boat.route().hdr.version,
                      boat.waypointIndex());
    } else if (line == "reboot") {
        ESP.restart();
    }
}

void setup() {
    bool ok = board.begin();
    if (!board.provisioned()) board.log("NO NETWORK KEY: radio stays silent until 'key <hex>' is set");
    if (!ok) board.log("WARNING: a vital sensor did not answer; the boat will stay parked");
    boat.begin(&board, NET_ID);
    // Task watchdog: a hung loop resets the boat (state is in flash).
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    esp_task_wdt_config_t wdt = {.timeout_ms = 5000, .idle_core_mask = 0, .trigger_panic = true};
    esp_task_wdt_reconfigure(&wdt);
#else
    esp_task_wdt_init(5, true);
#endif
    esp_task_wdt_add(nullptr);
}

void loop() {
    board.service();
    boat.loop();
    console();
    esp_task_wdt_reset();
    // Status LED through the lid (dossier: read leak/humidity LED before opening):
    // fast blink = leak/SOS, slow blink = service flag, short flash = OK.
    uint32_t t = millis();
    bool leak = boat.mode() == BoatMode::LeakSos;
    bool service = boat.faults() & (F_DESICCANT | F_VENT_BLOCKED | F_WINDOW_DIRTY);
    bool on = leak ? (t / 150) % 2 : service ? (t / 1000) % 2 : (t % 4000) < 40;
    digitalWrite(pins::LED_STATUS, on);
}
