# MS-60 radio protocol (v1)

Boats, the gateway buoy and the control centre all speak this protocol over
LoRa at 868.1 MHz (SF9, BW 125 kHz, CR 4/5, sync word 0x12). Every boat relays
frames for the others, so a boat out of the gateway's range still gets through
via a neighbour. The reference implementation is `src/core/protocol.*` and
`src/core/mesh.*`. The simulated control centre in `sim/gateway.cpp` shows the
gateway side.

## Frame

| Bytes | Field |
|---|---|
| 0 | `0xA0 \| version` (version = 1) |
| 1 | network id (one per fleet) |
| 2–3 | origin node (gateway = `0x0000`) |
| 4–5 | destination node (`0x0000` gateway, `0xFFFF` everyone) |
| 6–7 | origin sequence number (never repeats; persisted across reboots) |
| 8 | TTL (high nibble) and hop count (low nibble); relays rewrite this byte |
| 9 | message type |
| 10…n-5 | payload, AES-128-CTR encrypted |
| n-4…n-1 | AES-CMAC tag, first 4 bytes, over bytes 0…n-5 with byte 8 set to 0 |

* CTR nonce: `net | src(2) | seq(2) | type | 0…0`, the last 4 bytes count blocks.
* Maximum frame 115 bytes (SF9 limit), so payloads are at most 101 bytes.
* All numbers are little-endian; structs are packed (`src/core/protocol.h`).
* The network key is 16 bytes, the same on all boats and the gateway, set
  over the serial console (`key <32 hex digits>`).

## Mesh rules

* Managed flooding: every node relays a frame it has not seen before when the
  TTL is above 1 and the frame is not addressed to it alone. Relays wait a
  random 50–450 ms to avoid collisions.
* Duplicate suppression by (origin, sequence), last 64 frames.
* Duty cycle (FW-21): rolling one-hour airtime budget (1 % by default). Relayed
  frames may use at most 70 % of it, so a boat's own alerts and SOS always have
  airtime.
* Queue priority: SOS, then alerts, then normal traffic, then relays.

## Messages

| Type | Name | Direction | Purpose |
|---|---|---|---|
| 0x01 | Status | boat → gw | Heartbeat every 5 min (15 min in low power): position, heading, speed, mode, fault bits, SoC, depth, route version and waypoint, queued alerts, bay humidity, HDOP, patrol minutes left |
| 0x02 | Alert | boat → gw | Oil or algae alert (FW-4): id, UTC, lat/lon, HDOP, blue 445, red 680, ratio, status, confidence, depth, battery, drift direction and speed (FW-24), slick edge radius, detections, tide phase, confirmations |
| 0x03 | AlertAck | gw → boat | Removes the alert from the boat's flash queue (FW-22) |
| 0x04 | Sos | boat → all | Flooding (FW-25), sent 3 times |
| 0x05 | Event | boat → gw | Capsize, righted, clog purge, clog failed, stuck, overheat, service flags, GNSS lost, route activated, low battery |
| 0x10 | RouteBegin | gw → boat | Route header: version, sector, waypoint count, loop or out-and-back, park point count, CRC-32 |
| 0x11 | RouteChunk | gw → boat | Up to 6 waypoints (12 bytes each), or the park points |
| 0x12 | RouteCommit | gw → boat | Switch now, or at the next waypoint |
| 0x13 | RouteStatus | boat → gw | 0 receiving (with a bitmap of missing chunks), 1 stored and waiting for the next waypoint, 2 running, 3 refused |
| 0x20 | Command | gw → boat | See below |
| 0x21 | CommandAck | boat → gw | Accepted or refused |
| 0x30 | Tide | gw → all | Up to 8 high and low water events (UTC, height in cm) |
| 0x31 | Weather | gw → all | Wind speed and direction from the gateway's station (FW-13). Send every 5 min: it is also the gateway heartbeat the boats listen for |
| 0x40 | Confirm | boat → gw, gw → boat | A second boat's verdict on another boat's alert (FW-23) |

### Waypoint (12 bytes)

`lat_e7 (int32)`, `lon_e7 (int32)`, `speed_cms (uint8, 0 = cruise)`,
`flags (uint8)`, `loiter_s (uint16)`.

Flags: `1` sensitive zone (FW-20: max 0.15 m/s, 1 W per side), `2` stop and
take a held optical reading here, `4` sheltered spot (used as a park point in
wind above 6 m/s), `8` no reversing on this leg.

### Commands

| Cmd | Name | Arguments |
|---|---|---|
| 1 | Hold | stop and hold until Resume |
| 2 | Resume | continue |
| 3 | ReturnToPark | go to the nearest park point |
| 4 | GoToVerify | lat/lon of a neighbour's alert; `param` = node that raised it, `cmd_id` = its alert id. The boat goes there, holds and reads, maps the edge, and answers with Confirm |
| 5 | PatrolNow | start a patrol leg outside the tide window |
| 6 | RequestStatus | send a Status now |
| 7 | ClearFaults | clears stuck and thruster-disabled faults after a service |
| 8 | PurgeThrusters | re-enable thrusters and retry |
| 9 | SetPatrolBudget | `param` = patrol minutes per day (0 = automatic, FW-18) |
| 10 | Reboot | reserved |
| 11 | Via | a water via point for the next GoToVerify: `param` = index, 0 clears the list and starts a new one (max 16, in order). The boat follows them, then goes to the target; after verifying it retraces them. The control centre plans them over water so a boat never cuts across land or mangrove |

Returning to the park point (end of the tide window, low battery,
ReturnToPark, clogged thruster) walks back along the active route, which is
known water, to the waypoint nearest the park point, then makes the last
short leg to the park point.

## Route update sequence

1. Control centre sends RouteBegin, all RouteChunks, then RouteCommit.
2. If chunks were lost, the boat answers RouteStatus 0 with a bitmap; resend
   only those chunks and RouteCommit again.
3. The boat checks the CRC, stores the route in the spare flash slot (the old
   route stays intact), and answers 1 (switches at its next waypoint) or 2
   (running now). It then joins the new route at the nearest leg.
4. Resending the same version is harmless: the boat answers with its state.
