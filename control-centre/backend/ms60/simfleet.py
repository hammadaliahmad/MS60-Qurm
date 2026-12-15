"""Simulated MS-60 fleet that speaks the real radio protocol.

Every boat encodes and decodes real AES-CTR + CMAC frames, relays other
boats' frames (managed flooding, TTL, duplicate suppression, 50-450 ms relay
jitter), stores and re-sends alerts until acknowledged, receives routes in
chunks and checks their CRC, answers commands, and follows its route on the
water map. The radio has a range limit and a small loss rate, so a boat far
from the gateway reaches it through its neighbours and the control centre
sees real hop counts and resend requests.

This is a stand-in for hardware, much simpler than the firmware's own
desktop simulator (ms60-firmware/sim): no sonar physics, no hull dynamics.
"""
from __future__ import annotations

import heapq
import math
import random

from . import protocol as P
from .planner import CRUISE_MS, SLOW_MS, W_PER_SIDE_CRUISE, WaterMap, haversine

BATTERY_WH = 154.0       # dossier: 4S2P LiFePO4, 12.8 V 12 Ah
HOTEL_W = 1.3            # 38.1 Wh/day load minus ~2 h of propulsion (dossier power budget)
SOLAR_WH_DAY = 50.0      # December harvest (dossier)
UTC_OFFSET_H = 4         # Gulf Standard Time


class SimClock:
    def __init__(self, t0: float, warp: float = 1.0):
        self.t = t0
        self.warp = warp

    def now(self):
        return self.t


def _bearing(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    y = math.sin(lo2 - lo1) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(lo2 - lo1)
    return (math.degrees(math.atan2(y, x)) + 360) % 360


def _move(p, brg, d):
    la = p[0] + d * math.cos(math.radians(brg)) / 111320
    lo = p[1] + d * math.sin(math.radians(brg)) / (111320 * math.cos(math.radians(p[0])))
    return la, lo


class Medium:
    """Shared 868 MHz channel: range-limited, lossy, with airtime delay."""
    def __init__(self, sim, range_m, loss=0.03):
        self.sim = sim
        self.range_m = range_m
        self.loss = loss
        self.frames = 0

    def transmit(self, sender, raw):
        self.frames += 1
        at = P.lora_airtime_ms(len(raw)) / 1000
        for node in self.sim.nodes():
            if node is sender:
                continue
            d = haversine(sender.pos(), node.pos())
            if d > self.range_m or random.random() < self.loss:
                continue
            rssi = -40 - 20 * math.log10(max(d, 10) / 10) - random.uniform(0, 6)
            snr = 10 - (d / self.range_m) * 18 + random.uniform(-1.5, 1.5)
            self.sim.at(self.sim.clock.t + at, node.receive, raw, round(rssi), round(snr, 1))


class GatewayNode:
    def __init__(self, sim, core):
        self.sim = sim
        self.core = core
        self.lat, self.lon = core.gateway["lat"], core.gateway["lon"]

    def pos(self):
        return self.lat, self.lon

    def send(self, raw):  # the core's link
        self.sim.medium.transmit(self, raw)

    def receive(self, raw, rssi, snr):
        self.core.on_frame(raw, rssi, snr)


class SimBoat:
    def __init__(self, sim, node, lat, lon, park, soc=86):
        self.sim, self.id = sim, node
        self.key = sim.key
        self.lat, self.lon = lat, lon
        self.heading = random.uniform(0, 360)
        self.speed = 0.0
        self.soc = soc
        self.mode = "PARKED"
        self.faults = 0
        self.seq = random.randint(1, 30000)
        self.seen = {}
        self.route: P.Route | None = None
        self.pending: P.Route | None = None
        self.stage = None
        self.stage_have = set()
        self.stage_park = False
        self.wp = 0
        self.park = park
        self.loiter_until = 0
        self.target = None
        self.verify = None
        self.alerts = {}          # id -> (payload, next_try)
        self.alert_id = 0
        self.seen_slicks = set()
        self.next_status = sim.clock.t + random.uniform(4, 40)
        self.last_gw = sim.clock.t
        self.patrol_left = 110.0
        self.budget_override = 0
        self.manual_patrol = False
        self.timers = {}
        self.tries = {}
        self.vias = []          # Cmd.Via points (firmware: via_[])
        self.via_i = 0
        self.back_i = -1
        self.ret = None         # return-along-route plan: [index, step, goal]
        self.own_slick = None
        self.rh = random.randint(14, 22)

    def pos(self):
        return self.lat, self.lon

    # ------------------------------------------------------------ radio
    def _send(self, dst, typ, payload, ttl=P.MESH_TTL):
        f = P.Frame(self.id, dst, self.seq, typ, payload, self.sim.core.net, ttl, 0)
        self.seq = (self.seq + 1) & 0xFFFF or 1
        raw = P.encode_frame(f, self.key)
        self.seen[(self.id, f.seq)] = self.sim.clock.t
        self.sim.medium.transmit(self, raw)

    def receive(self, raw, rssi, snr):
        f = P.decode_frame(raw, self.key)
        if not f or (f.src, f.seq) in self.seen:
            return
        self.seen[(f.src, f.seq)] = self.sim.clock.t
        if len(self.seen) > 300:
            for k in sorted(self.seen, key=self.seen.get)[:100]:
                del self.seen[k]
        if f.dst == self.id or f.dst == P.BROADCAST_ADDR:
            self._handle(f)
        if f.dst != self.id and f.ttl > 1 and self.mode != "CAPSIZED":
            r = P.relay(raw)
            if r:
                self.sim.at(self.sim.clock.t + random.uniform(0.05, 0.45), lambda r=r: self.sim.medium.transmit(self, r))

    def _handle(self, f):
        d = P.decode_payload(f.type, f.payload)
        t = f.type
        if f.src == P.GATEWAY_ADDR:
            self.last_gw = self.sim.clock.t
            self.faults &= ~P.F["GATEWAY_LOST"]
        if t == P.MsgType.AlertAck:
            self.alerts.pop(d["alert_id"], None)
        elif t == P.MsgType.Command:
            self._command(d)
        elif t == P.MsgType.RouteBegin:
            if 0 < d["count"] <= P.MAX_WAYPOINTS:
                self.stage = {"hdr": d, "wp": [None] * d["count"], "park": [None] * d["park_count"]}
                self.stage_park = d["park_count"] == 0
        elif t == P.MsgType.RouteChunk and self.stage:
            h = P.unpack_chunk_hdr(f.payload)
            if h["version"] != self.stage["hdr"]["version"]:
                return
            wps = [P.Waypoint.unpack(f.payload, 6 + 12 * i) for i in range(h["n"])]
            if h["park"]:
                self.stage["park"] = wps
                self.stage_park = True
            else:
                self.stage["wp"][h["first"] : h["first"] + h["n"]] = wps
        elif t == P.MsgType.RouteCommit:
            self._commit(d)
        elif t == P.MsgType.Confirm and d["orig_node"] == self.id:
            for aid, (pl, nt) in list(self.alerts.items()):
                if aid == d["orig_alert"]:
                    a = P.unpack_alert(pl)
                    a["confirmed_by"] += 1
                    a["status"] = 2
                    self.alerts[aid] = (P.pack_alert(**a), 0)

    def _commit(self, c):
        s = self.stage
        if not s or s["hdr"]["version"] != c["version"]:
            if self.route and self.route.version == c["version"]:
                self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=c["version"], state=2, missing=0))
            return
        n = len(s["wp"])
        missing = 0
        for i in range(0, n, P.WAYPOINTS_PER_CHUNK):
            if any(w is None for w in s["wp"][i : i + P.WAYPOINTS_PER_CHUNK]):
                missing |= 1 << (i // P.WAYPOINTS_PER_CHUNK)
        if missing or not self.stage_park:
            self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=c["version"], state=0, missing=missing))
            return
        r = P.Route(s["hdr"]["version"], s["hdr"]["sector"], s["wp"], s["park"], bool(s["hdr"]["loop"]))
        if r.crc() != s["hdr"]["crc"]:
            self.stage = None
            self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=c["version"], state=3, missing=0))
            return
        self.stage = None
        if c["activate_now"] or not self.route:
            self._activate(r)
            self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=r.version, state=2, missing=0))
        else:
            self.pending = r
            self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=r.version, state=1, missing=0))

    def _activate(self, r):
        self.route = r
        if r.park:
            self.park = (r.park[0].lat, r.park[0].lon)
        # join at the nearest leg
        if r.waypoints:
            self.wp = min(range(len(r.waypoints)), key=lambda i: haversine(self.pos(), (r.waypoints[i].lat, r.waypoints[i].lon)))
        self._event(P.EV["ROUTE_ACTIVATED"], r.version)

    def _command(self, c):
        cmd = c["cmd"]
        ok = True
        tgt = (P.from_e7(c["lat_e7"]), P.from_e7(c["lon_e7"]))
        if self.mode in ("CAPSIZED", "LEAK_SOS") and cmd not in (P.Cmd.RequestStatus,):
            ok = False
        elif cmd == P.Cmd.Hold:
            self._set_mode("HOLD")
        elif cmd == P.Cmd.Resume:
            self._set_mode("PATROL" if self._window() or self.manual_patrol else "RETURNING")
        elif cmd == P.Cmd.ReturnToPark:
            self.manual_patrol = False
            self._set_mode("RETURNING")
        elif cmd == P.Cmd.GoToVerify:
            self.verify = {"target": tgt, "node": c["param"], "alert": c["cmd_id"], "arrived": None}
            self._set_mode("VERIFY")
        elif cmd == P.Cmd.PatrolNow:
            if self.soc < 40 or not self.route:
                ok = False
            else:
                self.manual_patrol = True
                self.patrol_left = max(self.patrol_left, 30)
                self._set_mode("PATROL")
        elif cmd == P.Cmd.RequestStatus:
            self.next_status = self.sim.clock.t + 0.5
        elif cmd == P.Cmd.ClearFaults:
            self.faults &= ~(P.F["STUCK"] | P.F["CLOG_PORT"] | P.F["CLOG_STBD"])
            if self.mode == "STUCK":
                self._set_mode("HOLD")
        elif cmd == P.Cmd.PurgeThrusters:
            self.faults &= ~(P.F["CLOG_PORT"] | P.F["CLOG_STBD"])
            self._event(P.EV["CLOG_PURGE"], 1)
        elif cmd == P.Cmd.Via:
            i = c["param"] & 0xFF
            if i == 0:
                self.vias, self.via_i, self.back_i = [], 0, -1
            ok = i == len(self.vias) and len(self.vias) < 16
            if ok:
                self.vias.append(tgt)
                self.via_i = 0
        elif cmd == P.Cmd.SetPatrolBudget:
            self.budget_override = c["param"]
            self.patrol_left = c["param"] or 110
        else:
            ok = False
        self._send(0, P.MsgType.CommandAck, P.pack_command_ack(cmd_id=c["cmd_id"], accepted=1 if ok else 0))

    def _event(self, code, detail=0):
        self._send(0, P.MsgType.Event, P.pack_event(utc=int(self.sim.clock.t), lat_e7=P.e7(self.lat), lon_e7=P.e7(self.lon), code=code, detail=detail))

    def _status(self):
        depth = self.sim.depth_cm(self.lat, self.lon)
        mode_i = P.MODES.index(self.mode)
        self._send(0, P.MsgType.Status, P.pack_status(
            utc=int(self.sim.clock.t), lat_e7=P.e7(self.lat), lon_e7=P.e7(self.lon), heading_d10=int(self.heading * 10) % 3600,
            speed_cms=int(self.speed * 100), mode=mode_i, faults=self.faults, soc_pct=int(self.soc), depth_cm=depth,
            route_version=self.route.version if self.route else 0, wp_index=self.wp, pending_alerts=len(self.alerts),
            bay_rh_pct=self.rh, hdop_d10=int(random.uniform(7, 13)), patrol_min_left=int(max(self.patrol_left, 0))))

    def _raise_alert(self, status, conf, slick, detections=1, edge=0):
        self.alert_id += 1
        drift = slick.get("drift")
        payload = P.pack_alert(
            alert_id=self.alert_id, utc=int(self.sim.clock.t), lat_e7=P.e7(self.lat), lon_e7=P.e7(self.lon),
            hdop_d10=9, blue_445=random.randint(2100, 2600) if status != 3 else random.randint(900, 1200),
            red_680=random.randint(600, 800) if status != 3 else random.randint(1800, 2200),
            ratio_e3=int((3.1 if status != 3 else 0.55) * 1000 * random.uniform(0.9, 1.1)), status=status,
            confidence_pct=conf, depth_cm=self.sim.depth_cm(self.lat, self.lon), battery_pct=int(self.soc),
            drift_dir_deg=drift[0] if (drift and detections >= 3) else 0xFFFF, drift_cms=drift[1] if (drift and detections >= 3) else 0,
            edge_radius_m=edge, detections=detections, tide_phase=self.sim.tide_phase(), confirmed_by=0)
        self.alerts[self.alert_id] = (payload, self.sim.clock.t)
        return self.alert_id

    # ------------------------------------------------------------ behaviour
    def _set_mode(self, m):
        if m != self.mode:
            self.mode = m
            if m == "RETURNING":
                self.ret = None
            self.next_status = min(self.next_status, self.sim.clock.t + 2)  # status on mode change

    def _window(self):
        h = self.sim.tide_rel()
        return h is not None and h >= 0

    def _goto(self, tgt, v, dt, radius=3):
        d = haversine(self.pos(), tgt)
        if d < radius:
            self.speed = 0
            return True
        brg = _bearing(self.pos(), tgt)
        turn = ((brg - self.heading + 540) % 360) - 180
        self.heading = (self.heading + max(-25 * dt, min(25 * dt, turn))) % 360
        self.speed += (v - self.speed) * min(1, dt / 4)
        step = min(d, self.speed * dt)
        self.lat, self.lon = _move(self.pos(), self.heading, step)
        return False

    def step(self, dt):
        t = self.sim.clock.t
        # energy
        p_prop = 2 * W_PER_SIDE_CRUISE * (self.speed / CRUISE_MS) ** 3 if self.speed > 0.02 else 0
        self.soc += (self.sim.solar_w() - HOTEL_W - p_prop) * dt / 3600 / BATTERY_WH * 100
        self.soc = max(0.0, min(100.0, self.soc))
        if self.soc < 25 and self.mode not in ("LOW_POWER", "LEAK_SOS", "CAPSIZED"):
            self.faults |= P.F["LOW_BATTERY"]
            self._event(P.EV["LOW_BATTERY"], int(self.soc))
            self._set_mode("LOW_POWER")
        if t - self.last_gw > 1800:
            self.faults |= P.F["GATEWAY_LOST"]
        # timers from scenarios
        for k, until in list(self.timers.items()):
            if t >= until:
                del self.timers[k]
                if k == "capsize":
                    self._event(P.EV["RIGHTED"], 25)
                    self._set_mode("PATROL" if self._window() or self.manual_patrol else "RETURNING")
                if k.startswith("sos"):
                    n = int(k[3:])
                    self._send(P.BROADCAST_ADDR, P.MsgType.Sos, P.pack_sos(utc=int(t), lat_e7=P.e7(self.lat), lon_e7=P.e7(self.lon), reason=1, repeat=n))
        m = self.mode
        if m == "PARKED":
            self.speed = 0
            if self.park and haversine(self.pos(), self.park) > 8:
                self._goto(self.park, SLOW_MS, dt)
            if self.route and self._window() and self.patrol_left > 0 and self.soc >= 40:
                self._set_mode("PATROL")
        elif m == "PATROL":
            self.patrol_left -= dt / 60
            if self.patrol_left <= 0 or (not self._window() and not self.manual_patrol):
                self.manual_patrol = False
                self._set_mode("RETURNING")
            elif self.back_i >= 0:
                self._backtrack(dt)
            elif self.route:
                if t < self.loiter_until:
                    self.speed = 0
                else:
                    w = self.route.waypoints[self.wp]
                    v = (w.speed_cms / 100 or CRUISE_MS)
                    if w.flags & P.WP_SENSITIVE:
                        v = min(v, SLOW_MS)
                    if self._goto((w.lat, w.lon), v, dt):
                        self.loiter_until = t + w.loiter_s + (20 if w.flags & P.WP_SENSE else 0)
                        if self.pending:
                            self._activate(self.pending)
                            self.pending = None
                            self._send(0, P.MsgType.RouteStatus, P.pack_route_status(version=self.route.version, state=2, missing=0))
                        else:
                            self.wp = (self.wp + 1) % len(self.route.waypoints)
                self._detect()
        elif m == "RETURNING":
            if self._return(dt):
                self._set_mode("PARKED")
        elif m == "HOLD" or m == "LOW_POWER" or m == "STUCK" or m == "LEAK_SOS":
            self.speed = max(0, self.speed - 0.1 * dt)
            if m == "LOW_POWER" and self.soc > 45:
                self.faults &= ~P.F["LOW_BATTERY"]
                self._set_mode("RETURNING")
        elif m == "CAPSIZED":
            self.speed = 0
        elif m == "VERIFY":
            v = self.verify
            if v is None:  # own alert: hold 45 s and map the edge
                self.speed = 0
                if t >= self.loiter_until:
                    self._finish_own_verify()
            else:
                if v["arrived"] is None:
                    if self.via_i < len(self.vias):
                        if self._goto(self.vias[self.via_i], CRUISE_MS, dt):
                            self.via_i += 1
                    elif self._goto(v["target"], CRUISE_MS, dt):
                        v["arrived"] = t
                elif t - v["arrived"] > 45:
                    sl = self.sim.slick_at(self.pos(), 15)
                    st = 0 if not sl else (3 if sl["kind"] == "algae" else 1)
                    self._send(0, P.MsgType.Confirm, P.pack_confirm(orig_node=v["node"], orig_alert=v["alert"], status=st, lat_e7=P.e7(self.lat), lon_e7=P.e7(self.lon)))
                    self.verify = None
                    self.back_i = len(self.vias) - 1   # retrace the water path home
                    self._set_mode("PATROL" if self._window() or self.manual_patrol else "RETURNING")
        # store and forward (FW-22): resend unacked alerts at 1, 2, 5, 10, 15 min
        for aid, (pl, nt) in list(self.alerts.items()):
            if t >= nt:
                self._send(0, P.MsgType.Alert, pl)
                tries = self.tries.get(aid, 0)
                self.tries[aid] = tries + 1
                self.alerts[aid] = (pl, t + [60, 120, 300, 600, 900][min(tries, 4)])
        if t >= self.next_status:
            self._status()
            low = self.soc < 25
            self.next_status = t + (900 if low else 300) + random.uniform(-8, 8)

    def _backtrack(self, dt):
        if self._goto(self.vias[self.back_i], CRUISE_MS, dt):
            self.back_i -= 1
            if self.back_i < 0:
                self.vias, self.via_i = [], 0
                if self.route:  # rejoin at the nearest waypoint
                    w = self.route.waypoints
                    self.wp = min(range(len(w)), key=lambda i: haversine(self.pos(), (w[i].lat, w[i].lon)))

    def _return(self, dt):
        """Firmware runReturn(): retrace vias, walk the route to the waypoint nearest the park point, then park."""
        if self.back_i >= 0:
            self._backtrack(dt)
            return False
        r = self.route
        if self.ret is None:
            self.ret = [-1, 1, -1]
            if r and len(r.waypoints) >= 2:
                n = len(r.waypoints)
                goal = min(range(n), key=lambda i: haversine(self.park, (r.waypoints[i].lat, r.waypoints[i].lon)))
                idx = self.wp % n
                prev = (idx - 1) % n
                if r.loop:
                    fwd, bwd = (goal - idx) % n, (prev - goal) % n
                    self.ret = [idx, 1, goal] if fwd <= bwd else [prev, -1, goal]
                else:
                    self.ret = [idx, 1, goal] if goal >= idx else [max(idx - 1, 0), -1, goal]
        i, step, goal = self.ret
        if i >= 0:
            w = r.waypoints[i]
            if self._goto((w.lat, w.lon), CRUISE_MS, dt, radius=5):
                self.ret[0] = -1 if i == goal else (i + step) % len(r.waypoints)
            return False
        return self._goto(self.park, CRUISE_MS, dt)

    def _detect(self):
        sl = self.sim.slick_at(self.pos(), 0)
        if not sl or sl["id"] in self.seen_slicks:
            return
        self.seen_slicks.add(sl["id"])
        if sl["kind"] == "algae":
            self._raise_alert(3, 70, sl)
            return
        # FW-23: OIL SUSPECTED goes out at once, then hold 30-60 s and map the edge
        self._raise_alert(1, random.randint(62, 74), sl)
        self.own_slick = sl
        self.loiter_until = self.sim.clock.t + 45
        self._set_mode("VERIFY")

    def _finish_own_verify(self):
        sl = getattr(self, "own_slick", None)
        if sl:
            self._raise_alert(1, random.randint(78, 86), sl, detections=3, edge=int(sl["r"]))
        self.own_slick = None
        self._set_mode("PATROL" if self._window() or self.manual_patrol else "RETURNING")


class SimFleet:
    """Runs the boats, the radio channel and the world around one FleetCore."""
    def __init__(self, core, wm: WaterMap, boats: list[dict], range_m=3000, loss=0.03, seed=1):
        random.seed(seed)
        self.core = core
        self.key = core.key
        self.clock = core.clock
        self.map = wm
        self.queue = []
        self.qn = 0
        self.medium = Medium(self, range_m, loss)
        self.gw = GatewayNode(self, core)
        core.link = self.gw
        self.boats = {}
        for b in boats:
            park = tuple(b["park"])
            self.boats[b["id"]] = SimBoat(self, b["id"], park[0], park[1], park, b.get("soc", random.randint(72, 92)))
        self.slicks = []
        self.slick_n = 0

    def add_boat(self, node, park, soc=None):
        self.boats[node] = SimBoat(self, node, park[0], park[1], tuple(park), soc or random.randint(80, 95))

    def remove_boat(self, node):
        self.boats.pop(node, None)

    def nodes(self):
        return [self.gw] + list(self.boats.values())

    def at(self, t, fn, *args):
        self.qn += 1
        heapq.heappush(self.queue, (t, self.qn, fn, args))

    # ------------------------------------------------------------ world
    def solar_w(self):
        hour = ((self.clock.t / 3600) + UTC_OFFSET_H) % 24
        if 6.5 <= hour <= 17.5:
            peak = SOLAR_WH_DAY / (11 * 2 / math.pi)
            return peak * math.sin(math.pi * (hour - 6.5) / 11)
        return 0.0

    def tide_rel(self):
        from .fleet import tide_height
        h = tide_height(self.clock.t, self.core.tide)
        if h is None:
            return None
        mean = sum(e[1] for e in self.core.tide) / len(self.core.tide)
        return h - mean

    def tide_phase(self):
        a = self.tide_rel()
        self.clock.t += 600
        b = self.tide_rel()
        self.clock.t -= 600
        if a is None or b is None:
            return 0
        return 3 if abs(b - a) < 2 else (1 if b > a else 2)

    def depth_cm(self, lat, lon):
        if not self.map.inside(lat, lon):
            return 200
        r, c = self.map.cell(lat, lon)
        d = int(self.map.land_dist[r, c])
        rel = self.tide_rel() or 0
        return int(max(15, min(254, 35 + d * 30 + rel)))

    def slick_at(self, p, margin):
        for s in self.slicks:
            if self.clock.t >= s["t"] and haversine(p, (s["lat"], s["lon"])) <= s["r"] + margin:
                return s
        return None

    def add_slick(self, lat, lon, kind="oil", r=None):
        self.slick_n += 1
        s = {"id": self.slick_n, "lat": lat, "lon": lon, "r": r or (14 if kind == "oil" else 22), "kind": kind,
             "t": self.clock.t, "drift": (random.randint(0, 359), random.randint(3, 9))}
        self.slicks.append(s)
        return s

    # ------------------------------------------------------------ scenarios
    def scenario(self, kind, boat=None, lat=None, lon=None):
        b = self.boats.get(boat) if boat is not None else None
        if kind in ("oil", "algae"):
            if lat is None:
                # put it ahead of a patrolling boat, on its route
                cand = [x for x in self.boats.values() if x.mode == "PATROL" and x.route] or [x for x in self.boats.values() if x.route]
                if not cand:
                    raise ValueError("no boat with a route")
                x = b if (b and b.route) else random.choice(cand)
                w = x.route.waypoints[x.wp % len(x.route.waypoints)]
                d = haversine(x.pos(), (w.lat, w.lon))
                lat, lon = _move(x.pos(), _bearing(x.pos(), (w.lat, w.lon)), min(35.0, d)) if d > 1 else (w.lat, w.lon)
            s = self.add_slick(lat, lon, kind)
            self.core.log(f"Simulator: {kind} patch placed", "info", kind="sim")
            return s
        if b is None:
            raise ValueError("pick a boat")
        if kind == "capsize":
            b._set_mode("CAPSIZED")
            b.speed = 0
            b._event(P.EV["CAPSIZED"], 0)
            b.timers["capsize"] = self.clock.t + 25
        elif kind == "leak":
            b.faults |= P.F["LEAK"]
            b._set_mode("LEAK_SOS")
            for i in range(3):
                b.timers[f"sos{i + 1}"] = self.clock.t + 1 + i * 20
        elif kind == "clog":
            b.faults |= P.F["CLOG_PORT"]
            b._event(P.EV["CLOG_PURGE"], 3)
            b._event(P.EV["CLOG_FAILED"], 0)
            b._set_mode("RETURNING")
        elif kind == "low_battery":
            b.soc = 24
        elif kind == "stuck":
            b.faults |= P.F["STUCK"]
            b._event(P.EV["STUCK"], 3)
            b._set_mode("STUCK")
        else:
            raise ValueError("unknown scenario")
        self.core.log(f"Simulator: {kind} on {self.core.boats.get(b.id, {}).get('name', b.id)}", "info", kind="sim")
        return {"ok": True}

    # ------------------------------------------------------------ run
    def advance(self, sim_seconds, step=1.0):
        end = self.clock.t + sim_seconds
        while self.clock.t < end - 1e-9:
            dt = min(step, end - self.clock.t)
            t1 = self.clock.t + dt
            while self.queue and self.queue[0][0] <= t1:
                tq, _, fn, args = heapq.heappop(self.queue)
                self.clock.t = max(self.clock.t, tq)
                fn(*args)
            self.clock.t = t1
            for b in self.boats.values():
                b.step(dt)
            self.core.tick()
        self.slicks = [s for s in self.slicks if self.clock.t - s["t"] < 4 * 3600]

    def view(self):
        return {"slicks": [{k: s[k] for k in ("id", "lat", "lon", "r", "kind")} for s in self.slicks],
                "warp": self.clock.warp, "frames": self.medium.frames}
