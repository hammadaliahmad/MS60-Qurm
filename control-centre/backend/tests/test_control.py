"""Control-centre tests. Run: python -m pytest -q tests  (from backend/)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ms60 import protocol as P
from ms60.planner import WaterMap, plan_sector, route_stats, optimize
from ms60.site import build

HERE = os.path.dirname(__file__)
SITE = os.path.join(HERE, "..", "sites", "marawah.json")
KEY = bytes(range(0x30, 0x40))

# Produced by the boat firmware's own encodeFrame() / Route::seal()
# (ms60-firmware/src/core/protocol.cpp, route.cpp), see tools/xcheck_firmware.sh
FW_STATUS_FRAME = "a10107000000d204420114d6b55138098d437c217ebe4f4ab2ad3614f729b9af0c9cf61f15547369a668"
FW_ROUTE_CRC = 0xC3F9AE2D


def test_frame_matches_firmware():
    p = P.pack_status(utc=1765000000, lat_e7=242900000, lon_e7=533000000, heading_d10=1234, speed_cms=40, mode=2,
                      faults=0x1001, soc_pct=77, depth_cm=60, route_version=3, wp_index=5)
    assert P.encode_frame(P.Frame(7, 0, 1234, P.MsgType.Status, p, ttl=4, hops=2), KEY).hex() == FW_STATUS_FRAME
    f = P.decode_frame(bytes.fromhex(FW_STATUS_FRAME), KEY)
    assert f and f.src == 7 and f.hops == 2 and P.unpack_status(f.payload)["soc_pct"] == 77


def test_tamper_and_wrong_key_rejected():
    raw = bytearray.fromhex(FW_STATUS_FRAME)
    raw[12] ^= 1
    assert P.decode_frame(bytes(raw), KEY) is None
    assert P.decode_frame(bytes.fromhex(FW_STATUS_FRAME), bytes(16)) is None
    # relays rewrite ttl/hops only; the tag still verifies
    assert P.decode_frame(P.relay(bytes.fromhex(FW_STATUS_FRAME)), KEY).hops == 3


def test_route_crc_matches_firmware():
    r = P.Route(9, 2, [P.Waypoint((242900000 + i * 1000) / 1e7, (533000000 - i * 777) / 1e7, i * 10, i, i * 30) for i in range(3)],
                [P.Waypoint(24.28, 53.29, 0, 4, 0)])
    assert r.crc() == FW_ROUTE_CRC


def test_struct_sizes_match_firmware():
    assert (P.STATUS.size, P.ALERT.size, P.ROUTE_HDR.size, P.COMMAND.size, P.CONFIRM.size, P.ROUTE_STATUS.size, P.EVENT.size) == (28, 32, 12, 13, 13, 11, 15)


def test_planner_loops_on_water_and_in_budget():
    import json
    wm = WaterMap(os.path.join(HERE, "..", "data", "marawah_grid.npz"))
    site = json.load(open(SITE))
    for s in site["sectors"]:
        wps, st = plan_sector(wm, s["polygon"], 120, start=s["park"])
        assert st["time_min"] <= 125, (s["id"], st["time_min"])
        assert not st["land_legs"], (s["id"], st["land_legs"])
        assert all(wm.is_water(w.lat, w.lon) for w in wps)


def test_optimize_never_longer():
    wm = WaterMap(os.path.join(HERE, "..", "data", "marawah_grid.npz"))
    pts = [(24.2700, 53.2600), (24.2750, 53.2700), (24.2690, 53.2650), (24.2760, 53.2620), (24.2720, 53.2690)]
    wps = [P.Waypoint(a, b, 0, 2) for a, b in pts]
    before = route_stats(wm, wps)["length_m"]
    after = route_stats(wm, optimize(wm, wps, snap=False))["length_m"]
    assert after <= before + 1


def test_fleet_end_to_end():
    core, api, sim = build(SITE, sim=True, warp=30)
    sim.advance(1800)
    boats = core.boats.values()
    assert all(b["online"] for b in boats)
    assert all((core.upload_view(b["id"]) or {}).get("stage") in ("running", "stored") for b in boats)
    assert any((b["hops"] or 0) >= 1 for b in boats), "some boats should reach the gateway through a relay"
    # oil on boat 2's route: alert, ack, FW-23 verify by another boat, confirmation, upgrade
    sim.scenario("oil", 2)
    sim.advance(400)
    inc = core.incidents[0]
    assert inc["kind"] == "oil" and inc["verify_requested"]
    helper = inc["verify_requested"]["boat"]
    assert helper != 2
    assert not sim.boats[2].alerts, "the gateway acknowledged every alert"
    sim.advance(4 * 3600)
    assert core.incidents[0]["status"] == "HIGH_CONFIDENCE"
    # command round trip
    code, r = api.handle("POST", "/api/boats/3/command", {"cmd": "hold"})
    assert code == 200
    sim.advance(120)
    assert core.commands[(3, r["cmd_id"])]["state"] == "accepted"
    assert core.boats[3]["status"]["mode"] == "HOLD"


def test_route_upload_survives_losses():
    core, api, sim = build(SITE, sim=True, warp=30, initial_routes=False)
    sim.medium.loss = 0.35
    sim.advance(60)
    code, out = api.handle("POST", "/api/plan/sector", {"sector": "south-bay"})
    assert code == 200
    code, r = api.handle("POST", "/api/boats/2/route", {"waypoints": out["waypoints"], "activate_now": True})
    assert code == 200
    sim.advance(600)
    assert core.upload_view(2)["stage"] == "running"
    rt = sim.boats[2].route
    assert rt and rt.version == r["version"] and len(rt.waypoints) == len(out["waypoints"])


def test_boats_stay_on_water_and_fleet_changes():
    core, api, sim = build(SITE, sim=True, warp=30)
    wm = core.map
    sim.advance(600)
    # add a boat in South bay, plan and upload its route
    park = core.sectors["south-bay"]["park"]
    code, b = api.handle("POST", "/api/boats", {"name": "Qurm 06", "park": [park[0] + 0.001, park[1]], "sector": "south-bay", "plan": True})
    assert code == 200, b
    new = b["id"]
    # send boat 1 (West islet) to check a spot on the far side of the island: needs a water path
    target = (24.2700, 53.2700)
    code, r = api.handle("POST", "/api/boats/1/command", {"cmd": "gotoverify", "lat": target[0], "lon": target[1]})
    assert code == 200
    assert core.boats[1]["transit"], "a via path should have been planned"
    on_land = 0
    for _ in range(int(3 * 3600 / 30)):
        sim.advance(30)
        for x in sim.boats.values():
            if wm.inside(x.lat, x.lon) and not wm.water[wm.cell(x.lat, x.lon)] and wm.land_dist[wm.cell(x.lat, x.lon)] >= 2:
                on_land += 1
    assert on_land == 0, f"{on_land} samples of a boat deep on land"
    assert core.boats[new]["online"] and core.boats[new]["route_version"] >= 1
    # alarms: capsize raises a critical alarm that resolves when righted
    sim.scenario("capsize", 3)
    sim.advance(10)
    assert any(a["boat"] == 3 and a["severity"] == "critical" for a in core.alarms)
    sim.advance(120)
    assert all(a["resolved"] for a in core.alarms if a["boat"] == 3 and "CAPSIZED" in a["key"])
    code, _ = api.handle("DELETE", f"/api/boats/{new}")
    assert code == 200 and new not in core.boats


def test_area_suggestion():
    core, api, sim = build(SITE, sim=False)
    code, out = api.handle("POST", "/api/plan/area", {"polygon": [[24.295, 53.27], [24.295, 53.33], [24.262, 53.33], [24.262, 53.27]]})
    assert code == 200, out
    rec = [o for o in out["options"] if o["recommended"]][0]
    assert rec["pods"] >= 1 and 0 <= rec["detection"]["p_found_24h"] <= 1
    for pl in rec["plans"]:
        st = core.stats_for(pl["waypoints"])
        assert not st["land_legs"]
