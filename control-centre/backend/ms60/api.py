"""HTTP-style API over FleetCore, shared by the FastAPI server and the browser demo.

handle(method, path, body) -> (status_code, json_able)
"""
from __future__ import annotations

import re

from . import protocol as P
from .planner import optimize, partition, plan_sector, snap_to_water, flag_waypoints


class ApiError(Exception):
    def __init__(self, code, msg):
        super().__init__(msg)
        self.code = code


def _wps(body, key="waypoints"):
    try:
        out = []
        for w in body.get(key) or []:
            out.append(P.Waypoint(float(w["lat"]), float(w["lon"]), int(w.get("speed_cms", 0)) & 0xFF,
                                  int(w.get("flags", 0)) & 0xFF, int(w.get("loiter_s", 0)) & 0xFFFF))
        return out
    except (KeyError, TypeError, ValueError):
        raise ApiError(400, f"bad {key}")


class Api:
    def __init__(self, core, sim=None):
        self.core = core
        self.sim = sim
        self.routes = [
            ("GET", r"/api/state$", self.state),
            ("GET", r"/api/boats/(\d+)/history$", self.history),
            ("GET", r"/api/boats/(\d+)/routes$", self.route_versions),
            ("POST", r"/api/boats/(\d+)/command$", self.command),
            ("POST", r"/api/boats/(\d+)/route$", self.upload),
            ("PUT", r"/api/boats/(\d+)/draft$", self.save_draft),
            ("PUT", r"/api/boats/(\d+)$", self.edit_boat),
            ("POST", r"/api/boats$", self.add_boat),
            ("DELETE", r"/api/boats/(\d+)$", self.remove_boat),
            ("POST", r"/api/alarms/(\d+)/ack$", self.ack_alarm),
            ("POST", r"/api/alarms/ack-all$", self.ack_all),
            ("POST", r"/api/analyse/route$", self.analyse_route),
            ("POST", r"/api/plan/area$", self.plan_area),
            ("POST", r"/api/plan/apply-area$", self.apply_area),
            ("POST", r"/api/plan/sector$", self.plan_sector),
            ("POST", r"/api/plan/optimize$", self.optimize),
            ("POST", r"/api/plan/snap$", self.snap),
            ("POST", r"/api/plan/stats$", self.stats),
            ("POST", r"/api/plan/partition$", self.partition),
            ("POST", r"/api/plan/fleet$", self.plan_fleet),
            ("PUT", r"/api/sectors$", self.put_sectors),
            ("PUT", r"/api/sectors/([\w-]+)$", self.put_sector),
            ("POST", r"/api/incidents/(\d+)/verify$", self.verify),
            ("POST", r"/api/incidents/(\d+)/close$", self.close_incident),
            ("POST", r"/api/sos/(\d+)/clear$", self.clear_sos),
            ("PUT", r"/api/weather$", self.weather),
            ("PUT", r"/api/tide$", self.tide),
            ("PUT", r"/api/config$", self.config),
            ("POST", r"/api/sim/scenario$", self.scenario),
            ("PUT", r"/api/sim/warp$", self.warp),
        ]

    def handle(self, method, path, body=None):
        path = path.split("?")[0]
        for m, pat, fn in self.routes:
            if m != method:
                continue
            mt = re.match(pat, path)
            if mt:
                try:
                    return 200, fn(*mt.groups(), body or {})
                except ApiError as e:
                    return e.code, {"error": str(e)}
                except ValueError as e:
                    return 400, {"error": str(e)}
        return 404, {"error": "not found"}

    def _boat(self, i):
        i = int(i)
        if i not in self.core.boats:
            raise ApiError(404, "no such boat")
        return i

    # ---------------------------------------------------------------- reads
    def state(self, body):
        s = self.core.snapshot()
        if self.sim:
            s["sim"] = self.sim.view()
        return s

    def history(self, i, body):
        i = self._boat(i)
        minutes = float(body.get("minutes", 360))
        return self.core.store.history(i, self.core.clock.now() - minutes * 60)

    def route_versions(self, i, body):
        return self.core.store.routes(self._boat(i))

    # ---------------------------------------------------------------- boats
    def command(self, i, body):
        i = self._boat(i)
        name = str(body.get("cmd", "")).lower().replace("_", "")
        names = {k.replace("_", ""): v for k, v in P.CMD_BY_NAME.items()}
        if name not in names:
            raise ApiError(400, "unknown command; one of " + ", ".join(P.CMD_BY_NAME))
        cmd = names[name]
        if cmd == P.Cmd.Reboot:
            raise ApiError(400, "Reboot is reserved in firmware v1")
        lat, lon = float(body.get("lat", 0) or 0), float(body.get("lon", 0) or 0)
        if cmd == P.Cmd.GoToVerify and not (lat and lon):
            raise ApiError(400, "GoToVerify needs lat and lon")
        if cmd == P.Cmd.GoToVerify:
            self.core.send_vias(i, (lat, lon))
        cid = self.core.command(i, cmd, lat, lon, int(body.get("param", 0)) & 0xFFFF)
        return {"cmd_id": cid}

    def upload(self, i, body):
        i = self._boat(i)
        wps = _wps(body)
        park = _wps(body, "park")
        v = self.core.upload_route(i, [w.as_dict() for w in wps], [w.as_dict() for w in park], bool(body.get("loop", True)),
                                   bool(body.get("activate_now", False)))
        self.core.drafts.pop(str(i), None)
        self.core.store.put("drafts", self.core.drafts)
        return {"version": v}

    def save_draft(self, i, body):
        i = self._boat(i)
        self.core.drafts[str(i)] = {"waypoints": [w.as_dict() for w in _wps(body)], "park": [w.as_dict() for w in _wps(body, "park")],
                                    "loop": bool(body.get("loop", True))}
        self.core.store.put("drafts", self.core.drafts)
        return {"ok": True}

    def edit_boat(self, i, body):
        i = self._boat(i)
        b = self.core.boats[i]
        if "name" in body:
            b["name"] = str(body["name"])[:40]
        if "sector" in body:
            sid = body["sector"]
            for s in self.core.sectors.values():
                if s.get("boat") == i:
                    s["boat"] = None
            for o in self.core.boats.values():
                if o is not b and sid and o.get("sector") == sid:
                    o["sector"] = None
            b["sector"] = sid
            if sid in self.core.sectors:
                self.core.sectors[sid]["boat"] = i
        self.core._save_fleet()
        self.core.emit("boat", self.core.boat_view(b))
        self.core.emit("sectors", list(self.core.sectors.values()))
        return {"ok": True}

    def add_boat(self, body):
        park = body.get("park")
        sector = body.get("sector") or None
        if not park and sector in self.core.sectors:
            park = self.core.sectors[sector].get("park")
        if not park:
            raise ApiError(400, "pick a park point (deeper water or a tidal choke point) or a sector that has one")
        park = [float(park[0]), float(park[1])]
        if self.core.map and not self.core.map.is_water(*park):
            raise ApiError(400, "the park point is on land: pick a spot on water")
        b = self.core.add_boat(body.get("id"), body.get("name"), sector, park)
        if self.sim:
            self.sim.add_boat(b["id"], park)
        if body.get("plan") and sector:
            out = self.plan_sector({"sector": sector, "boat": b["id"]})
            self.core.upload_route(b["id"], out["waypoints"], [{"lat": park[0], "lon": park[1], "flags": P.WP_SHELTER}], True, True, sector)
        return self.core.boat_view(b)

    def remove_boat(self, i, body):
        i = self._boat(i)
        self.core.remove_boat(i)
        if self.sim:
            self.sim.remove_boat(i)
        return {"ok": True}

    def ack_alarm(self, aid, body):
        aid = int(aid)
        if not 1 <= aid <= len(self.core.alarms):
            raise ApiError(404, "no such alarm")
        return self.core.ack_alarm(aid)

    def ack_all(self, body):
        for a in self.core.alarms:
            if not a["acked"] and (a["resolved"] or body.get("include_active")):
                self.core.ack_alarm(a["id"])
        return {"ok": True}

    def analyse_route(self, body):
        from .analysis import analyse_route
        wm = self._need_map()
        wps = _wps(body)
        if len(wps) < 2:
            raise ApiError(400, "need at least 2 waypoints")
        params = dict(self.core.cfg.get("model", {}), **(body.get("assumptions") or {}))
        params.setdefault("budget_min", self.core.cfg.get("patrol_budget_min", 120))
        return analyse_route(wm, wps, bool(body.get("loop", True)), params, body.get("area"))

    def plan_area(self, body):
        from .analysis import suggest_for_area
        wm = self._need_map()
        poly = body.get("polygon")
        if not poly or len(poly) < 3:
            raise ApiError(400, "draw an area with 3 or more corners")
        params = dict(self.core.cfg.get("model", {}), **(body.get("assumptions") or {}))
        params.setdefault("budget_min", self.core.cfg.get("patrol_budget_min", 120))
        out = suggest_for_area(wm, poly, params)
        free = [b["id"] for b in self.core.boats.values() if not b.get("sector")]
        out["free_boats"] = free
        out["fleet_size"] = len(self.core.boats)
        return out

    def apply_area(self, body):
        """Turn an area suggestion into sectors; assign free boats (nearest first), add new ones if asked,
        and upload each plan."""
        plans = body.get("plans") or []
        name = str(body.get("name") or "Area")[:30]
        add_missing = bool(body.get("add_boats"))
        free = [b for b in self.core.boats.values() if not b.get("sector")]
        made = []
        for k, pl in enumerate(plans):
            sid = f"{name.lower().replace(' ', '-')}-{k + 1}-{int(self.core.clock.now()) % 100000}"
            first = pl["waypoints"][0]
            park = [first["lat"], first["lon"]]
            boat = None
            if free:
                free.sort(key=lambda b: (b["lat"] - park[0]) ** 2 + (b["lon"] - park[1]) ** 2 if b["lat"] is not None else 1e9)
                boat = free.pop(0)["id"]
            elif add_missing:
                nb = self.core.add_boat(None, None, None, park)
                if self.sim:
                    self.sim.add_boat(nb["id"], park)
                boat = nb["id"]
            self._sector_in(sid, {"name": f"{name} {k + 1}", "polygon": pl["polygon"], "boat": boat, "park": park})
            if boat is not None:
                self.core.boats[boat]["sector"] = sid
                if body.get("upload", True):
                    self.core.upload_route(boat, pl["waypoints"], [{"lat": park[0], "lon": park[1], "flags": P.WP_SHELTER}], True,
                                           bool(body.get("activate_now", True)), sid)
            made.append({"sector": sid, "boat": boat})
        self.core._save_fleet()
        self.core.emit("sectors", list(self.core.sectors.values()))
        unassigned = sum(1 for m in made if m["boat"] is None)
        if unassigned:
            self.core.log(f"{unassigned} new sector(s) have no boat yet: add boats or reassign", "warn", kind="fleet")
        return {"made": made}

    # ---------------------------------------------------------------- planning
    def _need_map(self):
        if not self.core.map:
            raise ApiError(503, "no water map loaded")
        return self.core.map

    def _out(self, wps, loop=True, node=None):
        d = [w.as_dict() for w in wps]
        return {"waypoints": d, "stats": self.core.stats_for(d, loop, node)}

    def plan_sector(self, body):
        wm = self._need_map()
        poly = body.get("polygon")
        if not poly and body.get("sector") in self.core.sectors:
            poly = self.core.sectors[body["sector"]]["polygon"]
        if not poly or len(poly) < 3:
            raise ApiError(400, "need a sector or a polygon")
        budget = float(body.get("budget_min") or self.core.cfg.get("patrol_budget_min", 110))
        start = body.get("start")
        if not start and body.get("sector") in self.core.sectors:
            start = self.core.sectors[body["sector"]].get("park")
        wps, st = plan_sector(wm, poly, budget, body.get("spacing_m"), start)
        out = self._out(wps, True, body.get("boat"))
        out["stats"].update({k: st[k] for k in ("source", "spacing_m", "radius_m")})
        return out

    def optimize(self, body):
        wm = self._need_map()
        wps = _wps(body)
        if len(wps) < 2:
            raise ApiError(400, "need at least 2 waypoints")
        loop = bool(body.get("loop", True))
        before = self.core.stats_for([w.as_dict() for w in wps], loop, body.get("boat"))
        out = self._out(optimize(wm, wps, loop, bool(body.get("fix_first", True))), loop, body.get("boat"))
        out["before"] = before
        return out

    def snap(self, body):
        wm = self._need_map()
        loop = bool(body.get("loop", True))
        return self._out(flag_waypoints(wm, snap_to_water(wm, _wps(body), loop)), loop, body.get("boat"))

    def stats(self, body):
        return self.core.stats_for([w.as_dict() for w in _wps(body)], bool(body.get("loop", True)), body.get("boat"))

    def partition(self, body):
        wm = self._need_map()
        n = int(body.get("n") or len(self.core.boats) or 3)
        if not 1 <= n <= 20:
            raise ApiError(400, "n must be 1 to 20")
        return partition(wm, n, body.get("area"))

    def plan_fleet(self, body):
        """Plan every sector's loop and (optionally) upload to its boat."""
        res = {}
        for sid, s in self.core.sectors.items():
            if s.get("boat") is None:
                continue
            try:
                out = self.plan_sector({"sector": sid, "budget_min": body.get("budget_min"), "boat": s["boat"]})
            except ValueError as e:
                res[sid] = {"error": str(e)}
                continue
            res[sid] = out
            park = [{"lat": s["park"][0], "lon": s["park"][1], "flags": P.WP_SHELTER}] if s.get("park") else []
            if body.get("upload"):
                self.core.upload_route(s["boat"], out["waypoints"], park, True, bool(body.get("activate_now", True)), sid)
            else:
                self.core.drafts[str(s["boat"])] = {"waypoints": out["waypoints"], "park": park, "loop": True}
        self.core.store.put("drafts", self.core.drafts)
        return res

    def put_sectors(self, body):
        secs = body.get("sectors")
        if not isinstance(secs, list):
            raise ApiError(400, "sectors must be a list")
        self.core.sectors = {}
        for i, s in enumerate(secs):
            self._sector_in(s.get("id") or f"S{i + 1}", s)
        self.core.store.put("sectors", list(self.core.sectors.values()))
        self.core.emit("sectors", list(self.core.sectors.values()))
        return {"ok": True}

    def put_sector(self, sid, body):
        self._sector_in(sid, {**self.core.sectors.get(sid, {}), **body})
        self.core.store.put("sectors", list(self.core.sectors.values()))
        self.core.emit("sectors", list(self.core.sectors.values()))
        return self.core.sectors[sid]

    def _sector_in(self, sid, s):
        poly = s.get("polygon") or []
        if len(poly) < 3:
            raise ApiError(400, "a sector polygon needs 3 or more points")
        boat = s.get("boat")
        if boat is not None:
            boat = int(boat)
            for o in self.core.sectors.values():
                if o.get("boat") == boat and o["id"] != sid:
                    o["boat"] = None
            if boat in self.core.boats:
                self.core.boats[boat]["sector"] = sid
        self.core.sectors[sid] = {"id": sid, "name": str(s.get("name") or sid)[:40], "polygon": [[float(a), float(b)] for a, b in poly],
                                  "boat": boat, "park": s.get("park"), "color": s.get("color")}

    # ---------------------------------------------------------------- incidents
    def verify(self, inc, body):
        inc = int(inc)
        if not 1 <= inc <= len(self.core.incidents):
            raise ApiError(404, "no such incident")
        b = self.core.request_verify(inc, int(body["boat"]) if body.get("boat") is not None else None)
        if b is None:
            raise ApiError(409, "no boat available")
        return {"boat": b}

    def close_incident(self, inc, body):
        inc = int(inc)
        if not 1 <= inc <= len(self.core.incidents):
            raise ApiError(404, "no such incident")
        i = self.core.incidents[inc - 1]
        i["closed"] = True
        i["note"] = str(body.get("note", ""))[:200]
        self.core.log(f"Incident {inc} closed" + (f": {i['note']}" if i["note"] else ""), kind="incident")
        self.core.emit("incident", i)
        return i

    def clear_sos(self, boat, body):
        s = self.core.sos.get(int(boat))
        if not s:
            raise ApiError(404, "no SOS from that boat")
        s["cleared"] = True
        self.core.log(f"SOS from {self.core.boats[int(boat)]['name']} cleared by operator", kind="sos")
        self.core.emit("sos", s)
        for k in ("leak", "sos"):
            self.core.resolve(int(boat), k)
        return s

    # ---------------------------------------------------------------- environment
    def weather(self, body):
        self.core.set_weather(float(body["wind_ms"]), int(body["from_deg"]))
        return self.core.weather

    def tide(self, body):
        self.core.set_tide(body.get("events") or [])
        return {"ok": True}

    def config(self, body):
        if "radio_range_m" in body:
            self.core.radio_range_m = max(100.0, float(body["radio_range_m"]))
            self.core._update_mesh()
        for k in ("patrol_budget_min", "auto_verify"):
            if k in body:
                self.core.cfg[k] = body[k]
        return self.core.snapshot()["config"]

    # ---------------------------------------------------------------- simulator
    def scenario(self, body):
        if not self.sim:
            raise ApiError(409, "not running the simulator")
        r = self.sim.scenario(body.get("kind"), int(body["boat"]) if body.get("boat") is not None else None, body.get("lat"), body.get("lon"))
        return r

    def warp(self, body):
        if not self.sim:
            raise ApiError(409, "not running the simulator")
        self.sim.clock.warp = max(0.0, min(600.0, float(body.get("warp", 1))))
        return {"warp": self.sim.clock.warp}
