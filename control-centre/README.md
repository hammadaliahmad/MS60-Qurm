# MS-60 fleet control centre

One place to run the whole MS-60 Qurm fleet: a live satellite map
of the Marawah reserve with every boat, its sector, route, track and radio
relay path; live telemetry; oil and algae alerts grouped into incidents;
commands; and a route and sector editor with automatic planning and
optimisation. It talks to the boats through the gateway buoy over the same
encrypted LoRa mesh protocol the boat firmware uses (`../firmware/docs/PROTOCOL.md`),
byte for byte.

```
backend/                Python control centre (FastAPI)
  app.py                server: REST API, live WebSocket, serves the frontend
  ms60/protocol.py      MS-60 radio protocol v1: AES-128-CTR + CMAC frames, all messages, route chunks, CRC-32
  ms60/fleet.py         the gateway's brain: telemetry, alerts, incidents, FW-23 auto-verify, commands,
                        chunked route upload with selective resend, weather/tide beacons, duty-cycle budget, mesh paths
  ms60/planner.py       route planning on a water/mangrove map: snap to water (A*), shortest loop (2-opt),
                        sector auto-plan sized to the patrol budget, sector split, route stats and radio coverage
  ms60/simfleet.py      simulated fleet that speaks the real protocol (for demos and tests)
  ms60/links.py         gateway buoy links: USB serial or UDP (LTE-M / satellite)
  ms60/analysis.py      realistic path numbers: Monte Carlo loop times and consistency, oil-detection odds,
                        pods needed, and path suggestions for any area the user draws
  ms60/api.py           the API, shared by the server and the in-browser demo
  sites/marawah.json    site: gateway position, sectors, boats, park points, radio range, network key
  data/marawah_grid.npz water and mangrove map, 20 m grid, from Sentinel-2
  tests/                10 tests (protocol vectors from the firmware, planner, end-to-end fleet, lossy upload)
frontend/               the console (plain JS + Leaflet, no build step) and manual.html, the user manual
gateway-bridge/         gateway buoy firmware (Heltec V3): LoRa <-> serial/UDP bridge
tools/build_demo.py     builds dist/, the same console running the backend in the browser (Pyodide)
tools/xcheck_firmware.sh  re-derives the test vectors from the boat firmware's C++
```

## Run it

```
cd backend
pip install -r requirements.txt
python app.py --sim                          # simulated fleet of 5, no hardware
python app.py --serial /dev/ttyUSB0          # real fleet, gateway buoy on USB
python app.py --udp 1700                     # real fleet, buoy sends over LTE-M / satellite
```

Open http://localhost:8060. For a real fleet, set the fleet key (the one given
to every boat with `key ...` on its serial console):

```
MS60_KEY=00112233445566778899aabbccddeeff MS60_TOKEN=some-long-secret python app.py --serial /dev/ttyUSB0
```

`MS60_TOKEN` makes every change (commands, routes, sectors) need
`Authorization: Bearer <token>`; enter it in the console under Log > Settings.
`--webhook URL` posts every alert as JSON in the dossier's alert format
(pod_id, utc, lat, lon, hdop, blue_445, red_680, oil_algae_ratio, status,
confidence_pct, depth_cm, battery_pct, drift) to the EAD portal or any other
dashboard; the same feed is at `/api/alerts.json`.

Tests: `cd backend && python -m pytest -q tests`

## Sectors and relaying

Each boat has its own sector (FW-19) with a park point. Boats out of the
gateway's range are not lost: the firmware already relays every frame it
hears (managed flooding, TTL 4, duplicate suppression), so a far boat reaches
the gateway through its neighbours. The console shows each boat's path to the
gateway (white: direct, yellow: through relays) and the hop count the gateway
actually measured on its last frame. The route editor warns when a route
leaves radio reach of both the gateway and the neighbouring sectors; alerts
raised there wait in the boat's flash (FW-22) until it is back in range.

The planning range is set in the site file (6 km) and in the console. The
dossier gives 5 to 15 km line of sight; set what a site survey measures. With
the gateway in the south bay, West islet, North shore and East point reach it
through a neighbour.

## Route planning

* **Auto-plan sector**: a loop along the sector's mangrove fringe (40 to 80 m
  off the roots), starting at the park point, with a held optical reading every
  third point, sized to the patrol budget (120 min a day by default, about 2.5
  km at 0.40 m/s).
* **Optimize order**: shortest loop over water (distances by A* round the
  land, then 2-opt), then snap legs to water.
* **Snap to water**: moves waypoints off land and inserts detours where a leg
  crosses land or mangrove.
* Waypoints within 25 m of mangrove are flagged sensitive (FW-20: 0.15 m/s);
  flags, speed caps and loiter times are editable per waypoint.
* Stats per loop: length, time with stops, energy (propulsion ~ v³ plus
  electronics), budget fit, radio coverage, legs over land.
* Upload: RouteBegin, chunks of 6 waypoints, RouteCommit; the gateway resends
  only the chunks a boat reports missing, every 20 s, up to 8 tries. The boat
  switches now or at its next waypoint.
* **Split the reserve**: divides the mangrove fringe into N compact sectors of
  similar size (balanced k-means) and assigns the nearest boat to each.

## Round 2 additions

* **Add and remove boats** from the console (Fleet › Add Boat): name, node id,
  sector, park point picked on the map (refused on land), optional route
  planned and uploaded at once. The fleet is saved in the database. On the boat,
  set the same id with the console command `id N` and reboot.
* **Pod-failure alarms**: every fault the firmware reports (leak, capsize,
  stuck, clogged thruster, overheating ESC, GPS lost or poor, sonar faults,
  vent, desiccant, dirty optical window, low battery, charge temperature, lost
  gateway, rendezvous), plus humid dry bay, battery under 30 %, lost contact,
  failed route upload and unanswered commands. Severity levels, one alarm per
  condition, self-clearing, acknowledge, history. `POST /api/alarms/{id}/ack`.
* **Realistic path numbers** in the route editor (`POST /api/analyse/route`):
  typical loop time with the 10th-90th percentile spread and a consistency
  label, loops a day, chance a spill is seen within 2/6/24 h, typical time to
  find, chance of a confirming second pass, energy, and pods needed. All are
  model estimates with editable assumptions (sensor hit rate 85 % per pass is
  an assumption: the dossier says accuracy can only be proven on a prototype).
* **Plan an area** (`POST /api/plan/area`, `/api/plan/apply-area`): draw any
  area, get 2 or 3 options (pods, paths, detection odds), apply one to create
  sectors, assign free boats and add new ones.
* **Water only**: routes are checked on upload and land legs rerouted; trips to
  check a spot or confirm oil carry water-only via points (new `Via` command,
  id 11); returning boats follow their route home. The firmware change is in
  `firmware_water_only.patch` (77/77 firmware tests pass).
* **Redesigned console** following Apple's Human Interface Guidelines (system
  font, HIG text styles, grouped lists, segmented controls, light and dark), a
  clean chart basemap next to a denoised satellite one, a welcome tour and a
  user manual (`frontend/manual.html`).

## The map

The water/mangrove grid and the bundled basemap come from a cloud-free
Copernicus Sentinel-2 L2A scene of 25 Jan 2025 (tile 39QYG): water from NDWI,
mangrove from NDVI, at 20 m. Creeks narrower than ~20 m do not show, so it is
a planning aid: the boats' sonar logic (FW-6 to FW-8) still handles roots and
banks. The default **Chart** view is drawn from the same grid (smoothed coast,
depth tint, mangrove); **Satellite** is the scene with edge-preserving
denoising. When the control room has internet the console switches to live
high-resolution Esri imagery and falls back to the bundled scene if it can't
load it.

## Gateway buoy

`gateway-bridge/` is the buoy firmware for a Heltec WiFi LoRa 32 V3. It takes
the radio settings from the boat firmware's own `config.h`, does no
decryption, and passes raw frames both ways as text lines (`RX <hex> <rssi>
<snr>` / `TX <hex>`) over USB or, built with `-DUPLINK_UDP`, over WiFi to a
cellular router. It also refuses a transmission that would break the 1 % duty
cycle. The control centre sends the 5-minute weather beacon that the boats
treat as the gateway heartbeat.

## What was tested, and what was not

* The Python protocol produces the same bytes as the firmware's
  `encodeFrame()` and the same route CRC as `Route::seal()` (vectors in
  tests, re-derived by `tools/xcheck_firmware.sh`).
* End to end with the simulated fleet: routes uploaded to all 5 boats over the
  mesh, boats out of range reaching the gateway through relays, a route upload
  completing with 35 % frame loss, an oil alert acknowledged, a second boat
  sent to confirm and the incident upgraded to high confidence, a command
  acknowledged.
* The console was click-tested in Chrome against the server: oil incident,
  auto-verify, route optimise and upload, sector split, SOS banner, adding,
  renaming and removing boats, leak/capsize/clog alarms, acknowledge, area
  planning and applying it with new boats, dark mode and a phone-sized screen.
* The detection and loop-time figures are model output, not field data.
* The gateway bridge was checked against RadioLib's API with a host compiler
  but **not built for the ESP32 or run on hardware** (the ESP32 toolchain
  could not be downloaded here). Nothing here has run against real boats.
* The tide table is a placeholder (M2 harmonic, 1.1 m range) until the real
  table is loaded with `PUT /api/tide`.

## Assumptions to confirm

1. Radio range for planning (6 km) and the gateway position: set from a site survey.
2. Network id 1 and the example key from the firmware simulator: replace with the fleet key.
3. Electronics load while patrolling (0.9 W) for the energy estimate.
4. Where the gateway's uplink goes (EAD portal URL for `--webhook`).
