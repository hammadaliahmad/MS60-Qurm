"""Builds the control centre from a site file, live or simulated."""
from __future__ import annotations

import json
import os
import time

from .api import Api
from .fleet import Clock, FleetCore, Store
from .planner import WaterMap


def build(site_path: str, sim: bool = True, db: str = ":memory:", warp: float = 30.0, start_utc: float | None = None,
          initial_routes: bool = True, key_hex: str | None = None):
    cfg = json.load(open(site_path))
    base = os.path.dirname(os.path.abspath(site_path))
    if key_hex:
        cfg["network_key"] = key_hex
    grid = cfg.get("map", {}).get("grid")
    wm = WaterMap(os.path.join(base, "..", grid)) if grid else None
    simfleet = None
    if sim:
        from .fleet import tide_table
        from .simfleet import SimClock, SimFleet
        t0 = start_utc or time.time()
        # Start the demo at the beginning of a patrol window (tide rising through mid level)
        tt = tide_table(t0)
        lows = [t for t, h, hi in tt if not hi and t <= t0 + 13 * 3600]
        if lows and not start_utc:
            nxt = min((t for t in lows if t > t0 - 3 * 3600), default=lows[0])
            t0 = nxt + 3.2 * 3600
        cfg["sim"] = True
        clock = SimClock(t0, warp)
        core = FleetCore(cfg, None, clock, Store(db), wm)
        simfleet = SimFleet(core, wm, cfg["boats"], cfg.get("radio_range_m", 3000))
        core.log("Simulator started: boats, radio mesh and gateway speak the MS-60 v1 protocol", kind="sim")
        if initial_routes:
            api = Api(core, simfleet)
            api.plan_fleet({"upload": True, "activate_now": True})
    else:
        core = FleetCore(cfg, None, Clock(), Store(db), wm)
    return core, Api(core, simfleet), simfleet
