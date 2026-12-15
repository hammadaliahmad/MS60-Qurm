"""MS-60 radio protocol v1, control-centre side.

Byte-for-byte the same as the boat firmware (src/core/protocol.h, protocol.cpp,
route.h, aes128.cpp) and docs/PROTOCOL.md:

  [0] 0xA0|ver  [1] net  [2..3] src  [4..5] dst  [6..7] seq  [8] ttl<<4|hops
  [9] type  [10..n-5] AES-128-CTR payload  [n-4..n-1] AES-CMAC (4 bytes) over
  bytes 0..n-5 with byte 8 zeroed.

All integers little-endian, structs packed.
"""
from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass, field

from cryptography.hazmat.primitives import cmac
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

PROTOCOL_VERSION = 1
MAX_FRAME = 115
FRAME_HDR = 10
FRAME_MIC = 4
MAX_PAYLOAD = MAX_FRAME - FRAME_HDR - FRAME_MIC  # 101
GATEWAY_ADDR = 0x0000
BROADCAST_ADDR = 0xFFFF
MESH_TTL = 4
WAYPOINTS_PER_CHUNK = 6
MAX_WAYPOINTS = 256
MAX_PARK_POINTS = 4

# ---------------------------------------------------------------- enums
class MsgType:
    Status, Alert, AlertAck, Sos, Event = 0x01, 0x02, 0x03, 0x04, 0x05
    RouteBegin, RouteChunk, RouteCommit, RouteStatus = 0x10, 0x11, 0x12, 0x13
    Command, CommandAck = 0x20, 0x21
    Tide, Weather = 0x30, 0x31
    Confirm = 0x40

MSG_NAMES = {v: k for k, v in vars(MsgType).items() if not k.startswith("_")}

MODES = ["BOOT", "PARKED", "PATROL", "VERIFY", "AVOID", "RETURNING", "HOLD", "LOW_POWER",
         "CAPSIZED", "LEAK_SOS", "STUCK", "RENDEZVOUS", "GOTO"]

FAULTS = ["GNSS_POOR", "GNSS_LOST", "FLS_INVALID", "DEPTH_INVALID", "CLOG_PORT", "CLOG_STBD",
          "ESC_HOT", "LEAK", "VENT_BLOCKED", "DESICCANT", "WINDOW_DIRTY", "GATEWAY_LOST",
          "LOW_BATTERY", "CHARGE_TEMP", "ULTRA_INVALID", "STUCK"]
F = {name: 1 << i for i, name in enumerate(FAULTS)}

OIL_STATUS = ["CLEAN", "OIL_SUSPECTED", "HIGH_CONFIDENCE", "ALGAE_BLOOM"]

EVENTS = {1: "CAPSIZED", 2: "RIGHTED", 3: "CLOG_PURGE", 4: "CLOG_FAILED", 5: "STUCK", 6: "OVERHEAT",
          7: "SERVICE_VENT", 8: "SERVICE_DESICCANT", 9: "WINDOW_DIRTY", 10: "HAZARD_STOP",
          11: "GNSS_LOST", 12: "ROUTE_ACTIVATED", 13: "LOW_BATTERY"}
EV = {v: k for k, v in EVENTS.items()}

class Cmd:
    Hold, Resume, ReturnToPark, GoToVerify, PatrolNow = 1, 2, 3, 4, 5
    RequestStatus, ClearFaults, PurgeThrusters, SetPatrolBudget, Reboot = 6, 7, 8, 9, 10
    Via = 11  # water via point for the next GoToVerify (firmware: boat.cpp, docs/PROTOCOL.md)

CMD_NAMES = {v: k for k, v in vars(Cmd).items() if not k.startswith("_")}
CMD_BY_NAME = {k.lower(): v for k, v in vars(Cmd).items() if not k.startswith("_")}

WP_SENSITIVE, WP_SENSE, WP_SHELTER, WP_NO_REVERSE = 1, 2, 4, 8

def e7(deg: float) -> int:
    return int(round(deg * 1e7))

def from_e7(v: int) -> float:
    return v / 1e7

# ---------------------------------------------------------------- crypto
def _ctr(key: bytes, hdr: bytes, data: bytes) -> bytes:
    nonce = bytearray(16)
    nonce[0] = hdr[1]
    nonce[1:3] = hdr[2:4]
    nonce[3:5] = hdr[6:8]
    nonce[5] = hdr[9]
    # Firmware counts in the last 4 bytes; a payload is at most 7 blocks, so a
    # full 128-bit counter gives the same keystream.
    enc = Cipher(algorithms.AES(key), modes.CTR(bytes(nonce))).encryptor()
    return enc.update(data) + enc.finalize()

def _cmac4(key: bytes, data: bytes) -> bytes:
    c = cmac.CMAC(algorithms.AES(key))
    c.update(data)
    return c.finalize()[:4]

@dataclass
class Frame:
    src: int
    dst: int
    seq: int
    type: int
    payload: bytes = b""
    net: int = 1
    ttl: int = MESH_TTL
    hops: int = 0

def encode_frame(f: Frame, key: bytes) -> bytes:
    if len(f.payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    hdr = bytearray(struct.pack("<BBHHHBB", 0xA0 | PROTOCOL_VERSION, f.net, f.src, f.dst, f.seq & 0xFFFF, 0, f.type))
    body = _ctr(key, hdr, f.payload)
    tag = _cmac4(key, bytes(hdr) + body)
    hdr[8] = ((f.ttl & 0xF) << 4) | (f.hops & 0xF)
    return bytes(hdr) + body + tag

def decode_frame(buf: bytes, key: bytes) -> Frame | None:
    n = len(buf)
    if n < FRAME_HDR + FRAME_MIC or n > MAX_FRAME:
        return None
    if buf[0] & 0xF0 != 0xA0 or buf[0] & 0x0F != PROTOCOL_VERSION:
        return None
    b = bytearray(buf)
    ttlhops = b[8]
    b[8] = 0
    plen = n - FRAME_HDR - FRAME_MIC
    if _cmac4(key, bytes(b[: FRAME_HDR + plen])) != bytes(b[FRAME_HDR + plen :]):
        return None
    _, net, src, dst, seq, _, typ = struct.unpack_from("<BBHHHBB", b)
    payload = _ctr(key, bytes(b[:FRAME_HDR]), bytes(b[FRAME_HDR : FRAME_HDR + plen]))
    return Frame(src, dst, seq, typ, payload, net, ttlhops >> 4, ttlhops & 0xF)

def relay(buf: bytes) -> bytes | None:
    """What a mesh node does with a frame it relays: ttl-1, hops+1, no re-encryption."""
    ttl, hops = buf[8] >> 4, buf[8] & 0xF
    if ttl <= 1:
        return None
    b = bytearray(buf)
    b[8] = ((ttl - 1) << 4) | min(hops + 1, 15)
    return bytes(b)

# ---------------------------------------------------------------- messages
def _codec(fmt: str, names: str):
    names = names.split()
    s = struct.Struct("<" + fmt)
    def pack(**kw) -> bytes:
        return s.pack(*(kw.get(n, 0) for n in names))
    def unpack(b: bytes) -> dict:
        return dict(zip(names, s.unpack_from(b)))
    return s, pack, unpack

STATUS, pack_status, unpack_status = _codec(
    "IiiHBBHBBHHBBBB",
    "utc lat_e7 lon_e7 heading_d10 speed_cms mode faults soc_pct depth_cm route_version wp_index "
    "pending_alerts bay_rh_pct hdop_d10 patrol_min_left")
ALERT, pack_alert, unpack_alert = _codec(
    "HIiiBHHHBBBBHBBBBB",
    "alert_id utc lat_e7 lon_e7 hdop_d10 blue_445 red_680 ratio_e3 status confidence_pct depth_cm "
    "battery_pct drift_dir_deg drift_cms edge_radius_m detections tide_phase confirmed_by")
ACK, pack_alert_ack, unpack_alert_ack = _codec("H", "alert_id")
SOS, pack_sos, unpack_sos = _codec("IiiBB", "utc lat_e7 lon_e7 reason repeat")
EVENT, pack_event, unpack_event = _codec("IiiBH", "utc lat_e7 lon_e7 code detail")
ROUTE_HDR, pack_route_hdr, unpack_route_hdr = _codec("HHHBBI", "version sector count loop park_count crc")
CHUNK_HDR, pack_chunk_hdr, unpack_chunk_hdr = _codec("HHBB", "version first park n")
COMMIT, pack_commit, unpack_commit = _codec("HB", "version activate_now")
ROUTE_STATUS, pack_route_status, unpack_route_status = _codec("HBQ", "version state missing")
COMMAND, pack_command, unpack_command = _codec("BHiiH", "cmd cmd_id lat_e7 lon_e7 param")
CMD_ACK, pack_command_ack, unpack_command_ack = _codec("HB", "cmd_id accepted")
WEATHER, pack_weather, unpack_weather = _codec("BH", "wind_dms wind_from_deg")
CONFIRM, pack_confirm, unpack_confirm = _codec("HHBii", "orig_node orig_alert status lat_e7 lon_e7")
WAYPOINT = struct.Struct("<iiBBH")
TIDE_EV = struct.Struct("<IhB")

assert STATUS.size == 28 and ALERT.size == 32 and ROUTE_HDR.size == 12 and WAYPOINT.size == 12

def pack_tide(events: list[tuple[int, int, bool]]) -> bytes:
    events = events[:8]
    return bytes([len(events)]) + b"".join(TIDE_EV.pack(u, h, 1 if hi else 0) for u, h, hi in events)

def unpack_tide(b: bytes) -> list[dict]:
    return [dict(zip(("utc", "height_cm", "high"), TIDE_EV.unpack_from(b, 1 + i * 7))) for i in range(b[0])]

UNPACK = {MsgType.Status: unpack_status, MsgType.Alert: unpack_alert, MsgType.AlertAck: unpack_alert_ack,
          MsgType.Sos: unpack_sos, MsgType.Event: unpack_event, MsgType.RouteBegin: unpack_route_hdr,
          MsgType.RouteCommit: unpack_commit, MsgType.RouteStatus: unpack_route_status,
          MsgType.Command: unpack_command, MsgType.CommandAck: unpack_command_ack,
          MsgType.Weather: unpack_weather, MsgType.Confirm: unpack_confirm, MsgType.Tide: unpack_tide}

# ---------------------------------------------------------------- routes
@dataclass
class Waypoint:
    lat: float
    lon: float
    speed_cms: int = 0
    flags: int = 0
    loiter_s: int = 0

    def pack(self) -> bytes:
        return WAYPOINT.pack(e7(self.lat), e7(self.lon), self.speed_cms, self.flags, self.loiter_s)

    @staticmethod
    def unpack(b: bytes, off: int = 0) -> "Waypoint":
        la, lo, sp, fl, lt = WAYPOINT.unpack_from(b, off)
        return Waypoint(from_e7(la), from_e7(lo), sp, fl, lt)

    def as_dict(self) -> dict:
        return {"lat": self.lat, "lon": self.lon, "speed_cms": self.speed_cms, "flags": self.flags, "loiter_s": self.loiter_s}

@dataclass
class Route:
    version: int
    sector: int
    waypoints: list[Waypoint]
    park: list[Waypoint] = field(default_factory=list)
    loop: bool = True

    def crc(self) -> int:
        """Route::computeCrc(): CRC-32 over waypoints, park points, then version/sector/loop/park_count."""
        c = zlib.crc32(b"".join(w.pack() for w in self.waypoints))
        c = zlib.crc32(b"".join(w.pack() for w in self.park), c)
        meta = struct.pack("<HHBB", self.version & 0xFFFF, self.sector & 0xFFFF, 1 if self.loop else 0, len(self.park))
        return zlib.crc32(meta, c)

    def header(self) -> bytes:
        return pack_route_hdr(version=self.version, sector=self.sector, count=len(self.waypoints),
                              loop=1 if self.loop else 0, park_count=len(self.park), crc=self.crc())

    def n_chunks(self) -> int:
        return (len(self.waypoints) + WAYPOINTS_PER_CHUNK - 1) // WAYPOINTS_PER_CHUNK

    def chunk(self, i: int) -> bytes:
        first = i * WAYPOINTS_PER_CHUNK
        wps = self.waypoints[first : first + WAYPOINTS_PER_CHUNK]
        return pack_chunk_hdr(version=self.version, first=first, park=0, n=len(wps)) + b"".join(w.pack() for w in wps)

    def park_chunk(self) -> bytes:
        return pack_chunk_hdr(version=self.version, first=0, park=1, n=len(self.park)) + b"".join(w.pack() for w in self.park)

    def validate(self) -> list[str]:
        errs = []
        if not 1 <= len(self.waypoints) <= MAX_WAYPOINTS:
            errs.append(f"a route needs 1 to {MAX_WAYPOINTS} waypoints")
        if len(self.park) > MAX_PARK_POINTS:
            errs.append(f"at most {MAX_PARK_POINTS} park points")
        return errs

def decode_payload(typ: int, payload: bytes) -> dict:
    fn = UNPACK.get(typ)
    if not fn:
        return {"raw": payload.hex()}
    return fn(payload) if typ == MsgType.Tide else fn(payload.ljust(_SIZES.get(typ, len(payload)), b"\0"))

_SIZES = {MsgType.Status: STATUS.size, MsgType.Alert: ALERT.size, MsgType.AlertAck: ACK.size, MsgType.Sos: SOS.size,
          MsgType.Event: EVENT.size, MsgType.RouteBegin: ROUTE_HDR.size, MsgType.RouteCommit: COMMIT.size,
          MsgType.RouteStatus: ROUTE_STATUS.size, MsgType.Command: COMMAND.size, MsgType.CommandAck: CMD_ACK.size,
          MsgType.Weather: WEATHER.size, MsgType.Confirm: CONFIRM.size}

def lora_airtime_ms(n_bytes: int, sf: int = 9, bw: float = 125e3, cr: int = 1, preamble: int = 8) -> float:
    """Semtech AN1200.13 airtime, SF9/BW125/CR4/5, explicit header, CRC on."""
    import math
    ts = (2 ** sf) / bw * 1000
    de = 1 if ts > 16 else 0
    n = 8 + max(math.ceil((8 * n_bytes - 4 * sf + 28 + 16) / (4 * (sf - 2 * de))) * (cr + 4), 0)
    return (preamble + 4.25) * ts + n * ts
