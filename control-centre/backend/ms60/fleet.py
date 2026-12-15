"""Fleet control core: everything the control centre knows and does.

Transport-agnostic and tick-driven (no threads), so the same code runs under
FastAPI (app.py) and in the browser demo. A link delivers raw LoRa frames:
`core.on_frame(bytes, rssi, snr)` in, `link.send(bytes)` out.

Gateway duties (same as sim/gateway.cpp, which the firmware was tested with):
  * decode and authenticate every frame, drop duplicates (origin, seq)
  * Status -> live telemetry; Alert -> ack + incident + FW-23 verify request
  * route upload: RouteBegin, RouteChunks, RouteCommit; resend only the chunks
    a boat reports missing; retry every 20 s, give up after 8 tries
  * Weather every 5 min (it is also the heartbeat boats listen for, FW-22)
  * Tide table on start and every 6 h
  * gateway duty-cycle budget (1 % per rolling hour, FW-21)
"""
from __future__ import annotations

import collections
import json
import math
import time

from . import protocol as P
from .planner import CRUISE_MS, WaterMap, flag_waypoints, haversine, mesh_paths, route_stats, snap_to_water

PALETTE = ["#ff5a36", "#2ec4ff", "#ffd23f", "#b47cff", "#3ddc84", "#ff7ac6", "#ffffff", "#ff9f1c"]


class Clock:
    """Wall clock. The simulator swaps in a warped clock."""
    def now(self) -> float:
        return time.time()


class Store:
    """SQLite persistence. path=':memory:' keeps nothing between runs."""
    def __init__(self, path: str = ":memory:"):
        try:
            import sqlite3
        except ImportError:  # some browser builds of Python ship without it
            from . import memdb as sqlite3
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.db.executescript(
            """
            CREATE TABLE IF NOT EXISTS telemetry(boat INT, t REAL, j TEXT);
            CREATE INDEX IF NOT EXISTS tel_bt ON telemetry(boat, t);
            CREATE TABLE IF NOT EXISTS alerts(key TEXT PRIMARY KEY, j TEXT);
            CREATE TABLE IF NOT EXISTS events(t REAL, boat INT, kind TEXT, j TEXT);
            CREATE TABLE IF NOT EXISTS routes(boat INT, version INT, t REAL, j TEXT, PRIMARY KEY(boat, version));
            CREATE TABLE IF NOT EXISTS kv(k TEXT PRIMARY KEY, j TEXT);
            """
        )

    def put(self, k, v):
        self.db.execute("REPLACE INTO kv VALUES(?,?)", (k, json.dumps(v)))
        self.db.commit()

    def get(self, k, default=None):
        r = self.db.execute("SELECT j FROM kv WHERE k=?", (k,)).fetchone()
        return json.loads(r[0]) if r else default

    def telemetry(self, boat, t, d):
        self.db.execute("INSERT INTO telemetry VALUES(?,?,?)", (boat, t, json.dumps(d)))

    def history(self, boat, since):
        rows = self.db.execute("SELECT t, j FROM telemetry WHERE boat=? AND t>=? ORDER BY t", (boat, since)).fetchall()
        return [dict(json.loads(j), t=t) for t, j in rows]

    def alert(self, key, d):
        self.db.execute("REPLACE INTO alerts VALUES(?,?)", (key, json.dumps(d)))

    def event(self, t, boat, kind, d):
        self.db.execute("INSERT INTO events VALUES(?,?,?,?)", (t, boat, kind, json.dumps(d)))

    def route(self, boat, version, t, d):
        self.db.execute("REPLACE INTO routes VALUES(?,?,?,?)", (boat, version, t, json.dumps(d)))

    def routes(self, boat):
        rows = self.db.execute("SELECT version, t, j FROM routes WHERE boat=? ORDER BY version DESC", (boat,)).fetchall()
        return [dict(json.loads(j), version=v, t=t) for v, t, j in rows]

    def commit(self):
        self.db.commit()


def tide_table(t0: float, mean_cm=110, amp_cm=55, phase_h=2.0):
    """ASSUMED semi-diurnal tide (M2, 12.42 h) until the operator loads the real table.

    Returns the next 8 high/low events as (utc, height_cm, high)."""
    T = 12.42 * 3600
    out = []
    k = math.floor((t0 - phase_h * 3600) / (T / 2))
    while len(out) < 8:
        t = phase_h * 3600 + k * T / 2
        high = k % 2 == 0
        if t >= t0 - T / 2:
            out.append((int(t), int(mean_cm + (amp_cm if high else -amp_cm)), high))
        k += 1
    return out


def tide_height(t: float, table) -> float | None:
    for (t1, h1, _), (t2, h2, _) in zip(table, table[1:]):
        if t1 <= t <= t2:
            x = (t - t1) / (t2 - t1)
            return h1 + (h2 - h1) * (1 - math.cos(math.pi * x)) / 2
    return None


class FleetCore:
    def __init__(self, cfg: dict, link=None, clock: Clock | None = None, store: Store | None = None, watermap: WaterMap | None = None):
        self.cfg = cfg
        self.key = bytes.fromhex(cfg["network_key"])
        self.net = cfg.get("network_id", 1)
        self.link = link
        self.clock = clock or Clock()
        self.store = store or Store()
        self.map = watermap
        self.listeners = []
        self.seq = int(self.store.get("gw_seq", 1))
        self.seen = collections.OrderedDict()
        self.txq = collections.deque()
        self.airtime = collections.deque()   # (t, ms)
        self.gateway = dict(cfg["gateway"])  # lat, lon, name
        self.radio_range_m = cfg.get("radio_range_m", 3000)
        self.weather = {"wind_ms": 3.0, "from_deg": 315}
        self.tide = tide_table(self.clock.now())
        self.last_weather = 0.0
        self.last_tide = 0.0
        self.cmd_id = 1
        self.commands = {}
        self.uploads = {}
        self.alerts = {}
        self.incidents = []
        self.events = collections.deque(maxlen=400)
        self.sos = {}
        self.rx_count = 0
        self.rx_bad = 0
        self.started = self.clock.now()
        self.boats = {}
        self.sectors = {}
        for s in self.store.get("sectors", cfg.get("sectors", [])):
            self.sectors[s["id"]] = dict(s)
        for i, b in enumerate(cfg.get("boats", [])):
            self._boat(b["id"], b.get("name"), b.get("sector"))
        self.drafts = self.store.get("drafts", {}) or {}
        self.alarms = []
        for b in self.store.get("fleet", []) or []:
            if b["id"] not in self.boats:
                self._boat(b["id"], b.get("name"), b.get("sector"))

    # ------------------------------------------------------------ helpers
    def on(self, fn):
        self.listeners.append(fn)

    def emit(self, kind, data):
        for fn in self.listeners:
            try:
                fn(kind, data)
            except Exception as e:  # a broken listener must not stop the gateway
                print("listener error", e)

    def log(self, text, level="info", boat=None, kind="log", **extra):
        e = {"t": self.clock.now(), "level": level, "text": text, "boat": boat, "kind": kind, **extra}
        self.events.appendleft(e)
        self.store.event(e["t"], boat, kind, e)
        self.emit("log", e)
        return e

    def _boat(self, node, name=None, sector=None):
        b = self.boats.get(node)
        if b is None:
            b = {
                "id": node, "name": name or f"MS-60 #{node}", "sector": sector,
                "color": PALETTE[(len(self.boats)) % len(PALETTE)],
                "online": False, "last_seen": None, "status": None, "lat": None, "lon": None,
                "hops": None, "rssi": None, "snr": None, "path": [], "route": None, "route_version": 0,
                "track": collections.deque(maxlen=720), "transit": None, "park": None,
            }
            self.boats[node] = b
            if sector and sector in self.sectors:
                self.sectors[sector]["boat"] = node
        return b

    def add_boat(self, node=None, name=None, sector=None, park=None):
        if node is None:
            node = max([0] + list(self.boats)) + 1
        node = int(node)
        if not 1 <= node <= 0xFFFE:
            raise ValueError("node id must be 1 to 65534")
        if node in self.boats:
            raise ValueError(f"node {node} is already in the fleet")
        b = self._boat(node, name or f"Qurm {node:02d}", sector)
        b["park"] = list(park) if park else None
        if sector and sector in self.sectors:
            for o in self.boats.values():
                if o["id"] != node and o.get("sector") == sector:
                    o["sector"] = None
            self.sectors[sector]["boat"] = node
            if park and not self.sectors[sector].get("park"):
                self.sectors[sector]["park"] = list(park)
        self._save_fleet()
        self.log(f"{b['name']} (node {node}) added to the fleet", kind="fleet", boat=node)
        self.emit("boat", self.boat_view(b))
        return b

    def remove_boat(self, node):
        b = self.boats.pop(int(node), None)
        if not b:
            raise ValueError("no such boat")
        for s in self.sectors.values():
            if s.get("boat") == b["id"]:
                s["boat"] = None
        self.uploads.pop(b["id"], None)
        for a in self.alarms:
            if a["boat"] == b["id"] and not a["resolved"]:
                a["resolved"] = self.clock.now()
        self._save_fleet()
        self.log(f"{b['name']} removed from the fleet", kind="fleet")
        self.emit("removed", {"id": b["id"]})
        return b

    def _save_fleet(self):
        self.store.put("fleet", [{"id": b["id"], "name": b["name"], "sector": b["sector"], "park": b.get("park")} for b in self.boats.values()])
        self.store.put("sectors", list(self.sectors.values()))

    # ------------------------------------------------------------ alarms (pod health)
    FAULT_ALARM = {
        "LEAK": ("critical", "Water in the dry bay", "Boat stops, sends SOS x3 and arms its beacon. Recover it."),
        "STUCK": ("critical", "Stuck", "Repeated hazards: boat holds and calls. Check the spot, then Clear faults."),
        "CLOG_PORT": ("warning", "Port thruster clogged", "Purged 3 times; limping home on one thruster. Service the intake."),
        "CLOG_STBD": ("warning", "Starboard thruster clogged", "Purged 3 times; limping home on one thruster. Service the intake."),
        "ESC_HOT": ("warning", "Motor controller overheating", "Power derated; stops if it keeps rising."),
        "GNSS_LOST": ("warning", "GPS lost", "Dead-reckons up to 30 s, then stops."),
        "GNSS_POOR": ("info", "Poor GPS", "Slowed to 0.15 m/s until HDOP recovers."),
        "FLS_INVALID": ("warning", "Forward sonar not working", "Running at 0.15 m/s on the ultrasonics."),
        "DEPTH_INVALID": ("warning", "Depth sonar not working", "Running slow; shallow water can't be seen."),
        "ULTRA_INVALID": ("warning", "Ultrasonic sensors not working", "Above-water obstacles can't be seen."),
        "VENT_BLOCKED": ("warning", "Vent blocked", "Bay pressure off for 1 h: service the vent."),
        "DESICCANT": ("warning", "Desiccant spent", "Bay humidity high or rising: replace the desiccant."),
        "WINDOW_DIRTY": ("warning", "Optical window dirty", "Oil readings drifting: clean the window."),
        "GATEWAY_LOST": ("warning", "Boat can't hear the gateway", "Alerts queue in flash; after 6 h it goes to the rendezvous point."),
        "LOW_BATTERY": ("warning", "Low battery", "Sensing only, returns to park and charges."),
        "CHARGE_TEMP": ("warning", "Battery too hot or cold to charge", "Charging derated or stopped."),
    }
    MODE_ALARM = {
        "CAPSIZED": ("critical", "Capsized", "Motors off; self-righting kick at 20 s, then a soft restart."),
        "LEAK_SOS": ("critical", "Leak SOS", "Boat has stopped and armed its beacon. Recover it."),
        "LOW_POWER": ("warning", "Low-power mode", "Below 25 % battery: 0.45 W, sensing only."),
        "RENDEZVOUS": ("warning", "Gone to rendezvous", "Lost the gateway for 6 h."),
    }
    EVENT_ALARM = {
        "OVERHEAT": ("warning", "Overheat event", "Derating; check the CuNi heat plate and ESCs."),
        "CLOG_FAILED": ("warning", "Clog purge failed", "Limping home on one thruster."),
        "HAZARD_STOP": ("info", "Hazard stop", "Braked for an obstacle and re-planned."),
        "CAPSIZED": ("critical", "Capsized", "Motors off; self-righting kick at 20 s."),
        "STUCK": ("critical", "Stuck", "Repeated hazards; holding and calling."),
    }

    ALARM_KEY = {"fault:LEAK": "leak", "mode:LEAK_SOS": "leak", "mode:CAPSIZED": "capsized", "event:CAPSIZED": "capsized",
                 "fault:STUCK": "stuck", "event:STUCK": "stuck", "fault:LOW_BATTERY": "lowbatt", "mode:LOW_POWER": "lowbatt"}

    def alarm(self, boat, key, severity, title, detail, auto_resolve=True, bump=True, **extra):
        for a in self.alarms:
            if a["boat"] == boat and a["key"] == key and not a["resolved"]:
                a["last"] = self.clock.now()
                if bump:
                    a["count"] += 1
                    self.emit("alarm", a)
                return a
        a = {"id": len(self.alarms) + 1, "boat": boat, "key": key, "severity": severity, "title": title, "detail": detail,
             "opened": self.clock.now(), "last": self.clock.now(), "resolved": None, "acked": None, "count": 1,
             "auto": auto_resolve and key not in ("leak", "sos"), **extra}
        self.alarms.append(a)
        name = self.boats[boat]["name"] if boat in self.boats else "Gateway"
        self.log(f"{name}: {title}", {"critical": "alarm", "warning": "warn"}.get(severity, "info"), boat=boat, kind="alarm")
        self.emit("alarm", a)
        return a

    def resolve(self, boat, key):
        for a in self.alarms:
            if a["boat"] == boat and a["key"] == key and not a["resolved"]:
                a["resolved"] = self.clock.now()
                self.emit("alarm", a)

    def ack_alarm(self, aid):
        a = self.alarms[int(aid) - 1]
        a["acked"] = self.clock.now()
        if not a["auto"]:
            a["resolved"] = a["resolved"] or self.clock.now()
        self.emit("alarm", a)
        return a

    def boat_view(self, b):
        v = {k: b[k] for k in b if k != "track"}
        v["track"] = list(b["track"])[-240:]
        v["upload"] = self.upload_view(b["id"])
        v["age_s"] = (self.clock.now() - b["last_seen"]) if b["last_seen"] else None
        return v

    # ------------------------------------------------------------ radio out
    def _airtime_used(self):
        now = self.clock.now()
        while self.airtime and now - self.airtime[0][0] > 3600:
            self.airtime.popleft()
        return sum(ms for _, ms in self.airtime)

    def send(self, dst, typ, payload, urgent=False):
        f = P.Frame(P.GATEWAY_ADDR, dst, self.seq, typ, payload, self.net, P.MESH_TTL, 0)
        self.seq = (self.seq + 1) & 0xFFFF or 1
        raw = P.encode_frame(f, self.key)
        self.seen[(0, f.seq)] = True
        (self.txq.appendleft if urgent else self.txq.append)(raw)
        return raw

    def _pump_tx(self):
        budget = self.cfg.get("duty_cycle", 0.01) * 3600 * 1000
        while self.txq:
            raw = self.txq[0]
            ms = P.lora_airtime_ms(len(raw))
            if self._airtime_used() + ms > budget:
                break
            self.txq.popleft()
            self.airtime.append((self.clock.now(), ms))
            if self.link:
                self.link.send(raw)

    # ------------------------------------------------------------ radio in
    def on_frame(self, raw: bytes, rssi=None, snr=None):
        f = P.decode_frame(raw, self.key)
        if f is None:
            self.rx_bad += 1
            return
        k = (f.src, f.seq)
        if k in self.seen:
            return
        self.seen[k] = True
        while len(self.seen) > 4096:
            self.seen.popitem(last=False)
        if f.dst not in (P.GATEWAY_ADDR, P.BROADCAST_ADDR) or f.src == P.GATEWAY_ADDR:
            return
        self.rx_count += 1
        b = self._boat(f.src)
        b["hops"], b["rssi"], b["snr"] = f.hops, rssi, snr
        b["last_seen"] = self.clock.now()
        if not b["online"] and b["status"] is not None:
            self.log(f"{b['name']} back in contact ({f.hops} hop(s))", boat=b["id"], kind="link")
            self.resolve(b["id"], "silent")
        b["online"] = True
        d = P.decode_payload(f.type, f.payload)
        h = getattr(self, "_rx_" + P.MSG_NAMES.get(f.type, "x"), None)
        if h:
            h(b, d, f)

    def _rx_Status(self, b, s, f):
        lat, lon = P.from_e7(s["lat_e7"]), P.from_e7(s["lon_e7"])
        st = {
            "utc": s["utc"], "lat": lat, "lon": lon, "heading": s["heading_d10"] / 10, "speed": s["speed_cms"] / 100,
            "mode": P.MODES[s["mode"]] if s["mode"] < len(P.MODES) else str(s["mode"]),
            "faults": [n for i, n in enumerate(P.FAULTS) if s["faults"] >> i & 1], "fault_bits": s["faults"],
            "soc": s["soc_pct"], "depth_cm": None if s["depth_cm"] == 255 else s["depth_cm"],
            "route_version": s["route_version"], "wp_index": s["wp_index"], "pending_alerts": s["pending_alerts"],
            "bay_rh": s["bay_rh_pct"], "hdop": s["hdop_d10"] / 10, "patrol_min_left": s["patrol_min_left"],
            "hops": f.hops,
        }
        prev = b["status"]
        b["status"] = st
        b["lat"], b["lon"] = lat, lon
        b["route_version"] = st["route_version"]
        b["track"].append([round(lat, 6), round(lon, 6), self.clock.now()])
        self.store.telemetry(b["id"], self.clock.now(), {k: st[k] for k in ("lat", "lon", "soc", "speed", "mode", "depth_cm", "heading", "hdop", "bay_rh")})
        if prev and prev["mode"] != st["mode"]:
            self.log(f"{b['name']}: {prev['mode']} to {st['mode']}", boat=b["id"], kind="mode")
        # One alarm per condition: a leak, say, is reported as a fault, a mode and an SOS,
        # so all three share the key "leak" and show up once.
        want = {}
        for f_ in st["faults"]:
            if f_ in self.FAULT_ALARM:
                want.setdefault(self.ALARM_KEY.get("fault:" + f_, "fault:" + f_), self.FAULT_ALARM[f_])
        if st["mode"] in self.MODE_ALARM:
            want.setdefault(self.ALARM_KEY.get("mode:" + st["mode"], "mode:" + st["mode"]), self.MODE_ALARM[st["mode"]])
        managed = {self.ALARM_KEY.get("fault:" + f_, "fault:" + f_) for f_ in self.FAULT_ALARM} | {self.ALARM_KEY.get("mode:" + m_, "mode:" + m_) for m_ in self.MODE_ALARM}
        for k in managed:
            if k in want:
                self.alarm(b["id"], k, *want[k], bump=False)
            elif k not in ("leak",):   # a leak stays until someone acknowledges it
                self.resolve(b["id"], k)
        if st["bay_rh"] and st["bay_rh"] > 30:
            self.alarm(b["id"], "rh", "warning", "Dry bay humid", f"Bay humidity {st['bay_rh']} %: check the seals and desiccant.", bump=False)
        elif st["bay_rh"]:
            self.resolve(b["id"], "rh")
        if st["soc"] < 30:
            self.alarm(b["id"], "soc", "warning", "Battery under 30 %", "Patrol minutes are cut (FW-18).", bump=False)
        elif st["soc"] > 35:
            self.resolve(b["id"], "soc")
        if st["mode"] == "PATROL" and b.get("_last_move") and st["speed"] < 0.02:
            pass
        if b.get("transit") and st["mode"] not in ("VERIFY", "GOTO"):
            b["transit"] = None
        self._update_mesh()
        self.emit("boat", self.boat_view(b))

    def _alert_key(self, node, aid):
        return f"{node}-{aid}"

    def _rx_Alert(self, b, a, f):
        self.send(b["id"], P.MsgType.AlertAck, P.pack_alert_ack(alert_id=a["alert_id"]), urgent=True)
        key = self._alert_key(b["id"], a["alert_id"])
        lat, lon = P.from_e7(a["lat_e7"]), P.from_e7(a["lon_e7"])
        status = P.OIL_STATUS[a["status"] & 3]
        al = self.alerts.get(key, {"key": key, "boat": b["id"], "alert_id": a["alert_id"], "first_t": self.clock.now(),
                                   "resolved": False, "verify": None, "confirmations": []})
        al.update({
            "t": self.clock.now(), "utc": a["utc"], "lat": lat, "lon": lon, "hdop": a["hdop_d10"] / 10,
            "blue_445": a["blue_445"], "red_680": a["red_680"], "ratio": a["ratio_e3"] / 1000, "status": status,
            "confidence": a["confidence_pct"], "depth_cm": a["depth_cm"], "battery": a["battery_pct"],
            "drift_dir": None if a["drift_dir_deg"] == 0xFFFF else a["drift_dir_deg"], "drift_cms": a["drift_cms"],
            "edge_m": a["edge_radius_m"], "detections": a["detections"], "tide_phase": ["unknown", "flood", "ebb", "slack"][a["tide_phase"] & 3],
            "confirmed_by": a["confirmed_by"],
        })
        if a["confirmed_by"] and status == "OIL_SUSPECTED":
            al["status"] = "HIGH_CONFIDENCE"
        self.alerts[key] = al
        inc = self._incident_for(al)
        self.store.alert(key, al)
        lvl = "alarm" if status in ("OIL_SUSPECTED", "HIGH_CONFIDENCE") else "info"
        self.log(f"{b['name']} alert #{a['alert_id']}: {status.replace('_', ' ').lower()} {a['confidence_pct']}%", lvl, boat=b["id"], kind="alert", alert=key)
        # FW-23: one boat's suspicion -> ask the nearest other boat to confirm
        if (self.cfg.get("auto_verify", True) and status == "OIL_SUSPECTED" and not a["confirmed_by"]
                and not inc.get("verify_requested")):
            self.request_verify(inc["id"])
        self.emit("alert", al)
        self.emit("incident", inc)

    def _incident_for(self, al):
        for inc in self.incidents:
            if haversine((inc["lat"], inc["lon"]), (al["lat"], al["lon"])) < 30 and not inc["closed"]:
                break
        else:
            inc = {"id": len(self.incidents) + 1, "lat": al["lat"], "lon": al["lon"], "opened": self.clock.now(),
                   "alerts": [], "status": al["status"], "closed": False, "verify_requested": None, "kind":
                   "algae" if al["status"] == "ALGAE_BLOOM" else "oil"}
            self.incidents.append(inc)
        if al["key"] not in inc["alerts"]:
            inc["alerts"].append(al["key"])
        rank = {"CLEAN": 0, "ALGAE_BLOOM": 1, "OIL_SUSPECTED": 2, "HIGH_CONFIDENCE": 3}
        if rank.get(al["status"], 0) > rank.get(inc["status"], 0):
            inc["status"] = al["status"]
        inc["edge_m"] = max(inc.get("edge_m") or 0, al.get("edge_m") or 0)
        if al.get("drift_dir") is not None:
            inc["drift_dir"], inc["drift_cms"] = al["drift_dir"], al["drift_cms"]
        al["incident"] = inc["id"]
        return inc

    def request_verify(self, inc_id, boat_id=None):
        inc = self.incidents[inc_id - 1]
        first = self.alerts[inc["alerts"][0]]
        if boat_id is None:
            cands = [b for b in self.boats.values() if b["id"] != first["boat"] and b["lat"] is not None and b["online"]
                     and (b["status"] or {}).get("mode") not in ("CAPSIZED", "LEAK_SOS", "STUCK", "LOW_POWER")]
            if not cands:
                self.log(f"Incident {inc_id}: no other boat available to confirm", "warn", kind="incident")
                return None
            boat_id = min(cands, key=lambda b: haversine((b["lat"], b["lon"]), (inc["lat"], inc["lon"])))["id"]
        dist = None
        bb = self.boats[boat_id]
        if bb["lat"] is not None:
            dist = haversine((bb["lat"], bb["lon"]), (inc["lat"], inc["lon"]))
        self.send_vias(boat_id, (inc["lat"], inc["lon"]))
        cid = self.command(boat_id, P.Cmd.GoToVerify, inc["lat"], inc["lon"], param=first["boat"], cmd_id=first["alert_id"])
        inc["verify_requested"] = {"boat": boat_id, "t": self.clock.now(), "cmd_id": cid}
        self.log(f"Incident {inc_id}: asked {bb['name']}" + (f" ({dist:.0f} m away)" if dist else "") +
                 f" to confirm {self.boats[first['boat']]['name']}'s alert", "warn", boat=boat_id, kind="incident")
        self.emit("incident", inc)
        return boat_id

    def _rx_Confirm(self, b, c, f):
        key = self._alert_key(c["orig_node"], c["orig_alert"])
        st = P.OIL_STATUS[c["status"] & 3]
        al = self.alerts.get(key)
        self.log(f"{b['name']} checked alert {key}: {st.replace('_', ' ').lower()}", "alarm" if st in ("OIL_SUSPECTED", "HIGH_CONFIDENCE") else "info",
                 boat=b["id"], kind="confirm")
        if al:
            al["confirmations"].append({"boat": b["id"], "status": st, "t": self.clock.now()})
            if st in ("OIL_SUSPECTED", "HIGH_CONFIDENCE"):
                al["status"] = "HIGH_CONFIDENCE"
                inc = self.incidents[al["incident"] - 1]
                inc["status"] = "HIGH_CONFIDENCE"
                self.log(f"Incident {inc['id']} upgraded to HIGH CONFIDENCE: two boats agree", "alarm", kind="incident")
                self.emit("incident", inc)
            self.store.alert(key, al)
            self.emit("alert", al)
        # pass it on so the reporting boat upgrades its queued alert (FW-23)
        self.send(c["orig_node"], P.MsgType.Confirm, P.pack_confirm(**c))

    def _rx_Sos(self, b, s, f):
        lat, lon = P.from_e7(s["lat_e7"]), P.from_e7(s["lon_e7"])
        reason = {1: "leak", 2: "humidity jump"}.get(s["reason"], "unknown")
        self.sos[b["id"]] = {"boat": b["id"], "lat": lat, "lon": lon, "reason": reason, "repeat": s["repeat"], "t": self.clock.now(), "cleared": False}
        self.log(f"SOS {s['repeat']}/3 from {b['name']}: {reason}", "sos", boat=b["id"], kind="sos")
        self.alarm(b["id"], "leak" if reason == "leak" else "sos", "critical", f"SOS: {reason}",
                   "Boat stopped and armed its recovery beacon (position every 10 min). Send a crew.", auto_resolve=False, lat=lat, lon=lon)
        self.emit("sos", self.sos[b["id"]])

    def _rx_Event(self, b, e, f):
        name = P.EVENTS.get(e["code"], f"EVENT_{e['code']}")
        lvl = "alarm" if name in ("CAPSIZED", "CLOG_FAILED", "STUCK", "OVERHEAT") else "warn" if name in (
            "CLOG_PURGE", "LOW_BATTERY", "GNSS_LOST", "SERVICE_VENT", "SERVICE_DESICCANT", "WINDOW_DIRTY", "HAZARD_STOP") else "info"
        self.log(f"{b['name']}: {name.replace('_', ' ').lower()}" + (f" ({e['detail']})" if e["detail"] else ""), lvl, boat=b["id"], kind="event",
                 code=name, lat=P.from_e7(e["lat_e7"]), lon=P.from_e7(e["lon_e7"]))
        if name in self.EVENT_ALARM:
            sev, title, detail = self.EVENT_ALARM[name]
            self.alarm(b["id"], self.ALARM_KEY.get("event:" + name, "event:" + name), sev, title, detail, auto_resolve=False,
                       lat=P.from_e7(e["lat_e7"]), lon=P.from_e7(e["lon_e7"]))
        if name == "RIGHTED":
            for a in self.alarms:
                if a["boat"] == b["id"] and a["key"] == "capsized" and not a["resolved"]:
                    a["resolved"] = self.clock.now()
                    a["detail"] += " Righted itself."
                    self.emit("alarm", a)

    def _rx_RouteStatus(self, b, s, f):
        u = self.uploads.get(b["id"])
        if not u or s["version"] != u["route"].version:
            return
        if s["state"] == 2:
            u["stage"] = "running"
            b["route_version"] = s["version"]
            self.log(f"{b['name']} is running route v{s['version']}", boat=b["id"], kind="route")
        elif s["state"] == 1:
            u["stage"] = "stored"
            self.log(f"{b['name']} stored route v{s['version']}; switches at its next waypoint", boat=b["id"], kind="route")
        elif s["state"] == 0:
            u["missing"] = s["missing"]
            u["last"] = 0
            u["stage"] = "resending"
            n = bin(s["missing"] & ((1 << u["route"].n_chunks()) - 1)).count("1")
            what = f"{n} chunk(s)" if n else "the park points"
            self.log(f"{b['name']} is missing {what} of route v{s['version']}: resending", "warn", boat=b["id"], kind="route")
        elif s["state"] == 3:
            u["stage"] = "begin"
            u["last"] = 0
            self.log(f"{b['name']} refused route v{s['version']}: restarting upload", "warn", boat=b["id"], kind="route")
        self.emit("boat", self.boat_view(b))

    def _rx_CommandAck(self, b, a, f):
        if a["cmd_id"] >= 0xFFF0:  # via points: only a refusal matters
            if not a["accepted"]:
                self.log(f"{b['name']} refused a water via point", "warn", boat=b["id"], kind="route")
            return
        c = self.commands.get((b["id"], a["cmd_id"]))
        if c:
            c["state"] = "accepted" if a["accepted"] else "refused"
            c["ack_t"] = self.clock.now()
            self.log(f"{b['name']} {c['state']} {c['name']}", "info" if a["accepted"] else "warn", boat=b["id"], kind="command")
            self.emit("command", c)

    # ------------------------------------------------------------ commands
    def command(self, node, cmd, lat=0.0, lon=0.0, param=0, cmd_id=None):
        if cmd_id is None:
            cmd_id = self.cmd_id
            self.cmd_id = self.cmd_id % 0xFFFF + 1
        name = P.CMD_NAMES.get(cmd, str(cmd))
        self.send(node, P.MsgType.Command, P.pack_command(cmd=cmd, cmd_id=cmd_id, lat_e7=P.e7(lat), lon_e7=P.e7(lon), param=param),
                  urgent=cmd in (P.Cmd.Hold, P.Cmd.ReturnToPark))
        c = {"boat": node, "cmd": cmd, "name": name, "cmd_id": cmd_id, "t": self.clock.now(), "state": "sent", "lat": lat, "lon": lon, "param": param}
        self.commands[(node, cmd_id)] = c
        self.log(f"Sent {name} to {self.boats[node]['name'] if node in self.boats else node}", boat=node, kind="command")
        self.emit("command", c)
        return cmd_id

    def water_path(self, node, target):
        """Via points that keep a boat's trip to `target` on water (empty if the straight line is clear)."""
        b = self.boats.get(node)
        if not self.map or not b or b["lat"] is None:
            return []
        pts = self.map.water_leg((b["lat"], b["lon"]), tuple(target))
        if len(pts) > 16:  # firmware holds 16: keep evenly spaced ones (line of sight between them is re-checked)
            step = len(pts) / 16
            pts = [pts[int(i * step)] for i in range(16)]
        return pts

    def send_vias(self, node, target):
        vias = self.water_path(node, target)
        for i, (la, lo) in enumerate(vias):
            self.send(node, P.MsgType.Command, P.pack_command(cmd=P.Cmd.Via, cmd_id=0xFFF0 + i, lat_e7=P.e7(la), lon_e7=P.e7(lo), param=i), urgent=False)
        if vias:
            self.log(f"Planned a {len(vias)}-point water path for {self.boats[node]['name']} round the land", boat=node, kind="route")
        b = self.boats[node]
        b["transit"] = [[la, lo] for la, lo in vias] + [list(target)] if vias or target else None
        return vias

    # ------------------------------------------------------------ routes
    def upload_route(self, node, waypoints, park=None, loop=True, activate_now=False, sector=None):
        b = self._boat(node)
        prev = max([b["route_version"] or 0, (self.uploads.get(node) or {}).get("version", 0)] +
                   [r["version"] for r in self.store.routes(node)[:1]])
        sec_num = 0
        if sector or b["sector"]:
            sid = sector or b["sector"]
            sec_num = list(self.sectors).index(sid) + 1 if sid in self.sectors else 0
        wps = [P.Waypoint(**w) for w in waypoints]
        if self.map:
            n0 = len(wps)
            land = sum(1 for i in range(len(wps)) if (i + 1 < len(wps) or loop) and
                       self.map.land_crossing_m((wps[i].lat, wps[i].lon), (wps[(i + 1) % len(wps)].lat, wps[(i + 1) % len(wps)].lon)) > 25)
            onland = sum(1 for w in wps if not self.map.is_water(w.lat, w.lon))
            if land or onland:
                wps = flag_waypoints(self.map, snap_to_water(self.map, wps, loop))
                self.log(f"Route for {b['name']}: kept on water ({onland} waypoint(s) moved off land, {land} leg(s) rerouted, {len(wps) - n0} via point(s) added)",
                         "warn", boat=node, kind="route")
        r = P.Route(prev + 1, sec_num, wps, [P.Waypoint(**w) for w in (park or [])], loop)
        errs = r.validate()
        if errs:
            raise ValueError("; ".join(errs))
        self.uploads[node] = {"route": r, "now": activate_now, "stage": "begin", "missing": (1 << r.n_chunks()) - 1,
                              "tries": 0, "last": 0, "version": r.version, "t": self.clock.now()}
        rd = {"waypoints": [w.as_dict() for w in r.waypoints], "park": [w.as_dict() for w in r.park], "loop": loop, "crc": r.crc()}
        self.store.route(node, r.version, self.clock.now(), rd)
        b["route"] = dict(rd, version=r.version)
        self.log(f"Uploading route v{r.version} ({len(r.waypoints)} waypoints, {r.n_chunks()} chunks) to {b['name']}", boat=node, kind="route")
        self.emit("boat", self.boat_view(b))
        return r.version

    def upload_view(self, node):
        u = self.uploads.get(node)
        if not u:
            return None
        n = u["route"].n_chunks()
        missing = bin(u["missing"] & ((1 << n) - 1)).count("1") if u["stage"] not in ("running", "stored") else 0
        return {"version": u["version"], "stage": u["stage"], "chunks": n, "missing": missing, "tries": u["tries"]}

    def _pump_uploads(self):
        now = self.clock.now()
        for node, u in self.uploads.items():
            if u["stage"] in ("running", "stored", "failed"):
                continue
            if u["last"] and now - u["last"] < 20:
                continue
            u["tries"] += 1
            if u["tries"] > 8:
                u["stage"] = "failed"
                self.log(f"Route v{u['version']} upload to {self.boats[node]['name']} failed after 8 tries", "alarm", boat=node, kind="route")
                self.alarm(node, "upload", "warning", "Route upload failed", f"Route v{u['version']} did not get through after 8 tries. The boat keeps its old route.", auto_resolve=False)
                continue
            u["last"] = now
            r = u["route"]
            if u["stage"] == "begin":
                self.send(node, P.MsgType.RouteBegin, r.header())
                u["missing"] = (1 << r.n_chunks()) - 1
                u["stage"] = "sending"
            for i in range(r.n_chunks()):
                if u["missing"] >> i & 1:
                    self.send(node, P.MsgType.RouteChunk, r.chunk(i))
            if r.park:
                self.send(node, P.MsgType.RouteChunk, r.park_chunk())
            self.send(node, P.MsgType.RouteCommit, P.pack_commit(version=r.version, activate_now=1 if u["now"] else 0))

    # ------------------------------------------------------------ broadcasts
    def set_weather(self, wind_ms, from_deg):
        self.weather = {"wind_ms": float(wind_ms), "from_deg": int(from_deg) % 360}
        self.last_weather = 0

    def set_tide(self, events):
        self.tide = [(int(e["utc"]), int(e["height_cm"]), bool(e["high"])) for e in events][:8]
        self.last_tide = 0

    # ------------------------------------------------------------ mesh
    def _update_mesh(self):
        nodes = {b["id"]: (b["lat"], b["lon"]) for b in self.boats.values() if b["lat"] is not None}
        paths, links = mesh_paths((self.gateway["lat"], self.gateway["lon"]), nodes, self.radio_range_m)
        for i, p in paths.items():
            self.boats[i]["path"] = p
        self.mesh_links = links

    def mesh_view(self):
        if not hasattr(self, "mesh_links"):
            self._update_mesh()
        return {"links": self.mesh_links, "range_m": self.radio_range_m,
                "paths": {b["id"]: b["path"] for b in self.boats.values()},
                "observed_hops": {b["id"]: b["hops"] for b in self.boats.values()}}

    def coverage(self, waypoints, node=None):
        """For each waypoint: reached directly, via another boat's sector, or not at all."""
        gw = (self.gateway["lat"], self.gateway["lon"])
        others = {}
        for b in self.boats.values():
            if b["id"] == node:
                continue
            pts = (b.get("route") or {}).get("waypoints") or []
            if b["lat"] is not None:
                pts = pts + [{"lat": b["lat"], "lon": b["lon"]}]
            if pts:
                others[b["id"]] = pts
        out = []
        for w in waypoints:
            p = (w["lat"], w["lon"])
            if haversine(p, gw) <= self.radio_range_m:
                out.append({"link": "direct"})
                continue
            via = None
            for bid, pts in others.items():
                near = min(haversine(p, (q["lat"], q["lon"])) for q in pts)
                if near <= self.radio_range_m and min(haversine((q["lat"], q["lon"]), gw) for q in pts) <= self.radio_range_m:
                    via = bid
                    break
            out.append({"link": "relay", "via": via} if via else {"link": "none"})
        return out

    # ------------------------------------------------------------ tick
    def tick(self):
        now = self.clock.now()
        if now - self.last_weather >= 300:
            self.last_weather = now
            self.send(P.BROADCAST_ADDR, P.MsgType.Weather, P.pack_weather(wind_dms=min(int(self.weather["wind_ms"] * 10), 255), wind_from_deg=self.weather["from_deg"]))
        if now - self.last_tide >= 6 * 3600:
            self.last_tide = now
            if not self.tide or self.tide[2][0] < now:
                self.tide = tide_table(now)
            self.send(P.BROADCAST_ADDR, P.MsgType.Tide, P.pack_tide(self.tide))
        self._pump_uploads()
        self._pump_tx()
        offline_after = self.cfg.get("offline_after_s", 1200)
        for b in self.boats.values():
            if b["online"] and b["last_seen"] and now - b["last_seen"] > offline_after:
                b["online"] = False
                self.log(f"{b['name']} silent for {offline_after // 60} min", "warn", boat=b["id"], kind="link")
                self.alarm(b["id"], "silent", "warning", "Lost contact", f"No report for {offline_after // 60} min. It may be out of range of the gateway and the other boats; alerts wait in its flash.")
                self.emit("boat", self.boat_view(b))
        for c in self.commands.values():
            if c["state"] == "sent" and now - c["t"] > 180:
                c["state"] = "no answer"
                self.emit("command", c)
                if c["boat"] in self.boats:
                    self.alarm(c["boat"], f"cmd:{c['cmd_id']}", "info", f"No answer to {c['name']}", "The command got no acknowledgement in 3 min. Send it again if it still matters.", auto_resolve=False)
        self.store.commit()
        self.store.put("gw_seq", self.seq)

    # ------------------------------------------------------------ views
    def snapshot(self):
        now = self.clock.now()
        th = tide_height(now, self.tide)
        return {
            "now": now, "started": self.started,
            "gateway": self.gateway, "weather": self.weather,
            "tide": {"events": [{"utc": t, "height_cm": h, "high": hi} for t, h, hi in self.tide], "height_cm": th},
            "boats": [self.boat_view(b) for b in self.boats.values()],
            "sectors": list(self.sectors.values()),
            "alerts": list(self.alerts.values()), "incidents": self.incidents,
            "sos": list(self.sos.values()),
            "alarms": self.alarms[-300:],
            "events": list(self.events)[:150],
            "mesh": self.mesh_view(),
            "radio": {"rx": self.rx_count, "bad": self.rx_bad, "queued": len(self.txq),
                      "airtime_ms_hour": round(self._airtime_used()), "budget_ms_hour": self.cfg.get("duty_cycle", 0.01) * 3600 * 1000},
            "commands": sorted(self.commands.values(), key=lambda c: -c["t"])[:30],
            "drafts": self.drafts,
            "config": {"cruise_ms": CRUISE_MS, "patrol_budget_min": self.cfg.get("patrol_budget_min", 110),
                       "radio_range_m": self.radio_range_m, "auto_verify": self.cfg.get("auto_verify", True),
                       "sim": bool(self.cfg.get("sim"))},
        }

    def stats_for(self, waypoints, loop=True, node=None):
        wps = [P.Waypoint(**w) for w in waypoints]
        st = route_stats(self.map, wps, loop, (self.gateway["lat"], self.gateway["lon"]), self.radio_range_m,
                         self.cfg.get("patrol_budget_min", 110))
        cov = self.coverage(waypoints, node)
        st["coverage"] = cov
        dead = sum(1 for c in cov if c["link"] == "none")
        if dead:
            st["warnings"].append(f"{dead} waypoint(s) out of radio reach of the gateway and other sectors: alerts wait in flash until the boat comes back in range")
        return st
