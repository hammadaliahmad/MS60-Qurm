"""Path analysis: how long a loop really takes, how steady that is, how likely
a spill is to be found, and how many pods an area needs.

Everything here is a Monte Carlo model built on the dossier's numbers. The
dossier is explicit that detection accuracy can only be proven on a prototype
(limits table), so every figure carries the assumptions it came from, and the
assumptions are editable (site file "model" section, or the API body).

Duration model, per simulated loop:
  * leg speed: 0.40 m/s cruise, 0.15 m/s sensitive (FW-20), 0.30 m/s in 12-15 cm
    water (FW-6), user caps
  * tidal / wind current along each leg: |c| ~ U(0, current_max), random direction
  * obstacle stops near roots (FW-6..8: brake, reverse 0.5 m, re-plan): Poisson
    per km, 20-60 s each, more along the mangrove fringe
  * poor-GNSS slowdowns (FW-11, 0.15 m/s) on a share of legs
  * held optical readings at Sense waypoints (20 s) and loiter times

Detection model, per simulated spill:
  * appears at a random time of day, somewhere along the mangrove fringe of the area
  * starting radius log-normal (median 25 m), spreading 0.5 m/min, capped at 150 m
  * a boat detects it on a pass that comes within the slick radius, with a
    per-pass sensor probability p_sensor (assumed 0.85; to be measured)
  * boats patrol only in the tide windows, budget split over the two daily windows
  * HIGH CONFIDENCE needs a second detection (repeat pass or a second boat, FW-4/FW-23)
"""
from __future__ import annotations

import math

import numpy as np

from .planner import CRUISE_MS, EARTH_R, SLOW_MS, WaterMap, haversine, partition, plan_sector, route_stats
from .protocol import WP_SENSE, WP_SENSITIVE, Waypoint

DEFAULTS = {
    "p_sensor": 0.85,            # chance one pass over oil reads it (ASSUMED until prototype tests)
    "current_max_ms": 0.12,      # tidal current in sheltered creeks (ASSUMED)
    "stops_per_km_fringe": 1.5,  # obstacle stops per km within 30 m of mangrove (from the firmware sim)
    "stops_per_km_open": 0.3,
    "stop_s": [20, 60],
    "gnss_slow_share": 0.05,
    "slick_r0_median_m": 25.0,       # a spill big enough to threaten the roots (ASSUMED)
    "slick_spread_m_min": 0.5,
    "slick_r_max_m": 150.0,
    "budget_min": 120,
    "windows_per_day": 2,
    "runs": 300,
}


def _m(params):
    out = dict(DEFAULTS)
    out.update({k: v for k, v in (params or {}).items() if k in DEFAULTS and v is not None})
    return out


def _legs(wm: WaterMap | None, wps: list[Waypoint], loop=True):
    n = len(wps)
    pairs = [(i, i + 1) for i in range(n - 1)] + ([(n - 1, 0)] if loop and n > 2 else [])
    out = []
    for i, j in pairs:
        a, b = (wps[i].lat, wps[i].lon), (wps[j].lat, wps[j].lon)
        d = haversine(a, b)
        v = wps[j].speed_cms / 100 if wps[j].speed_cms else CRUISE_MS
        if wps[j].flags & WP_SENSITIVE:
            v = min(v, SLOW_MS)
        fringe = shallow = 0.0
        if wm:
            mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            fringe = 1.0 if min(wm.near_mangrove_m(*a), wm.near_mangrove_m(*b), wm.near_mangrove_m(*mid)) <= 30 else 0.0
            if wm.inside(*mid):
                shallow = 1.0 if int(wm.land_dist[wm.cell(*mid)]) <= 1 else 0.0
        if shallow:
            v = min(v, 0.30)
        stop = (20 if wps[j].flags & WP_SENSE else 0) + wps[j].loiter_s
        out.append((d, v, fringe, stop))
    return out


def loop_durations(wm, wps, loop=True, params=None, rng=None):
    """Simulated loop times in minutes."""
    p = _m(params)
    rng = rng or np.random.default_rng(11)
    legs = _legs(wm, wps, loop)
    if not legs:
        return np.zeros(0)
    d = np.array([l[0] for l in legs]); v = np.array([l[1] for l in legs])
    fr = np.array([l[2] for l in legs]); st = np.array([l[3] for l in legs])
    R = int(p["runs"])
    c = rng.uniform(0, p["current_max_ms"], (R, len(legs))) * np.cos(rng.uniform(0, 2 * np.pi, (R, len(legs))))
    slow = rng.random((R, len(legs))) < p["gnss_slow_share"]
    vv = np.where(slow, np.minimum(v, SLOW_MS), v) + c
    vv = np.clip(vv, 0.08, None)
    t = (d / vv).sum(1)
    lam = (d / 1000) * np.where(fr > 0, p["stops_per_km_fringe"], p["stops_per_km_open"])
    nstops = rng.poisson(lam, (R, len(legs))).sum(1)
    t += np.array([rng.uniform(*p["stop_s"], k).sum() if k else 0 for k in nstops])
    t += st.sum()
    return t / 60


def _route_xy(wps, lat0, loop=True):
    k = math.pi / 180 * EARTH_R
    P = np.array([[w.lon * k * math.cos(math.radians(lat0)), w.lat * k] for w in wps])
    if loop and len(P) > 2:
        P = np.vstack([P, P[:1]])
    return P


def _seg_dist(pts, P):
    """Distance from each point to polyline P, and the along-track position (m) of the nearest point."""
    best = np.full(len(pts), 1e18)
    along = np.zeros(len(pts))
    acc = 0.0
    for i in range(len(P) - 1):
        a, b = P[i], P[i + 1]
        ab = b - a
        L2 = float(ab @ ab) or 1e-9
        t = np.clip(((pts - a) @ ab) / L2, 0, 1)
        q = a + t[:, None] * ab
        dd = np.sqrt(((pts - q) ** 2).sum(1))
        m = dd < best
        best[m] = dd[m]
        along[m] = acc + t[m] * math.sqrt(L2)
        acc += math.sqrt(L2)
    return best, along, acc


def _patrol_to_wall(tau, windows, win_len):
    """Patrol-time minutes -> wall-clock minutes, given window starts and length."""
    k = np.floor(tau / win_len).astype(int)
    k = np.clip(k, 0, len(windows) - 1)
    out = np.asarray(windows)[k] + (tau - k * win_len)
    return np.where(tau < len(windows) * win_len, out, np.inf)


def detection(wm, routes, area_lat, area_lon, params=None, rng=None, loop_min=None):
    """routes: list of waypoint lists (one per boat). area_lat/lon: candidate spill
    points. Returns detection statistics over a 24 h observation period."""
    p = _m(params)
    rng = rng or np.random.default_rng(5)
    R = max(int(p["runs"]), 200)
    if not routes or len(area_lat) == 0:
        return None
    lat0 = float(np.mean(area_lat))
    k = math.pi / 180 * EARTH_R
    idx = rng.integers(0, len(area_lat), R)
    pts = np.c_[np.asarray(area_lon)[idx] * k * math.cos(math.radians(lat0)), np.asarray(area_lat)[idx] * k]
    pts += rng.normal(0, 15, pts.shape)                   # anywhere in the fringe band, not just cell centres
    t0 = rng.uniform(0, 24 * 60, R)                       # spill start, minutes
    r0 = np.minimum(rng.lognormal(math.log(p["slick_r0_median_m"]), 0.7, R), p["slick_r_max_m"])
    budget = p["budget_min"]
    nwin = max(1, int(p["windows_per_day"]))
    win_len = budget / nwin
    phase = rng.uniform(0, 12.42 * 60)
    windows = sorted(phase + w * 24.84 * 60 / nwin for w in range(nwin * 3))  # tide windows over ~3 days
    windows = [w for w in windows if w < 60 * 60]
    first = np.full(R, np.inf)
    second = np.full(R, np.inf)
    for wps in routes:
        if len(wps) < 2:
            continue
        P = _route_xy(wps, lat0)
        dist, along, L = _seg_dist(pts, P)
        T = loop_min if loop_min else max(route_stats(None, wps)["time_min"], 1)
        s0 = rng.uniform(0, L)                            # where the boat is on its loop at the first window
        tau1 = ((along - s0) % L) / L * T                 # patrol minutes until the first pass
        kmax = int(len(windows) * win_len / T) + 2
        for kk in range(kmax):
            tp = _patrol_to_wall(tau1 + kk * T, windows, win_len)
            dt = tp - t0
            ok = (dt >= 0) & np.isfinite(tp)
            r = np.minimum(r0 + p["slick_spread_m_min"] * np.clip(dt, 0, None), p["slick_r_max_m"])
            hit = ok & (dist <= r) & (rng.random(R) < p["p_sensor"])
            later = hit & (tp > first) & (tp < second)
            second = np.where(later, tp, second)
            newfirst = hit & (tp < first)
            second = np.where(newfirst & np.isfinite(first), first, second)
            first = np.where(newfirst, tp, first)
    ttd = first - t0
    ttc = second - t0
    def pct(x, h):
        return float(np.mean(x <= h * 60))
    found = ttd <= 24 * 60
    return {
        "p_found_2h": round(pct(ttd, 2), 3), "p_found_6h": round(pct(ttd, 6), 3), "p_found_24h": round(pct(ttd, 24), 3),
        "median_hours_to_find": round(float(np.median(ttd[found])) / 60, 1) if found.any() else None,
        "p_confirmed_24h": round(pct(ttc, 24), 3),
        "runs": R,
    }


def fringe_length_m(wm: WaterMap, poly) -> float:
    """Length of mangrove edge inside the polygon, from the 20 m grid."""
    lat, lon = wm.fringe_cells(poly, near=(1, 1))
    return float(len(lat)) * wm.cell_m_y * 0.75


def analyse_route(wm, wps, loop=True, params=None, area_poly=None):
    p = _m(params)
    rng = np.random.default_rng(3)
    T = loop_durations(wm, wps, loop, p, rng)
    if len(T) == 0:
        return None
    med, p10, p90 = (float(np.percentile(T, q)) for q in (50, 10, 90))
    cv = float(np.std(T) / np.mean(T)) if np.mean(T) else 0
    consistency = "very steady" if cv < 0.05 else "steady" if cv < 0.10 else "variable" if cv < 0.2 else "unpredictable"
    loops_day = p["budget_min"] / med if med else 0
    # spills: along this route's own fringe (within 150 m of the route) unless an area is given
    if area_poly:
        lat, lon = wm.fringe_cells(area_poly)
    else:
        lat, lon = _corridor_fringe(wm, wps, 150)
    det = detection(wm, [wps], lat, lon, p, rng, loop_min=med)
    st = route_stats(wm, wps, loop)
    edge_m = _corridor_edge_m(wm, wps, 80)
    # pods needed to see every point of this route's fringe at least every `target` min of patrol time
    return {
        "loop_min": {"median": round(med, 1), "p10": round(p10, 1), "p90": round(p90, 1)},
        "spread_pct": round(cv * 100, 1), "consistency": consistency,
        "loops_per_day": round(loops_day, 2),
        "revisit_min_in_window": round(med, 0),
        "length_m": st["length_m"], "energy_wh": st["energy_wh"],
        "energy_share_of_day_pct": round(st["energy_wh"] * loops_day / 50 * 100, 0),  # 50 Wh/day December harvest
        "mangrove_edge_watched_m": round(edge_m),
        "detection": det,
        "pods_needed": pods_needed(edge_m, med, p),
        "assumptions": p,
    }


def pods_needed(edge_m, loop_min, p, target_revisits=2):
    """Two ways to size the fleet for a stretch of mangrove edge:
    by the patrol budget (enough pods that each covers what it can sweep in its
    daily budget, `target_revisits` times a day), and the dossier's rule of thumb
    (2 to 3 boats per 1 to 2 km of creek)."""
    budget = p["budget_min"]
    sweep_m_per_day = CRUISE_MS * 0.8 * budget * 60     # 0.8: stops and slow legs
    per_pod_edge = sweep_m_per_day / (2 * target_revisits)  # out along the edge and back, twice a day
    by_budget = max(1, math.ceil(edge_m / per_pod_edge)) if edge_m else 1
    km = edge_m / 1000
    rule_lo = max(1, math.ceil(km / 2 * 2)) if km else 1
    rule_hi = max(1, math.ceil(km * 3)) if km else 1
    return {"by_budget": by_budget, "rule_of_thumb": [rule_lo, rule_hi], "edge_km": round(km, 2),
            "per_pod_edge_m": round(per_pod_edge), "target_revisits_per_day": target_revisits}


def _corridor_fringe(wm, wps, radius_m):
    lat, lon = wm.fringe_cells(None)
    if len(lat) == 0 or not wps:
        return lat, lon
    lat0 = float(np.mean([w.lat for w in wps]))
    k = math.pi / 180 * EARTH_R
    pts = np.c_[lon * k * math.cos(math.radians(lat0)), lat * k]
    P = _route_xy(wps, lat0)
    # cheap bbox prefilter
    la = [w.lat for w in wps]; lo = [w.lon for w in wps]
    pad = radius_m / 111000 * 1.5
    m = (lat > min(la) - pad) & (lat < max(la) + pad) & (lon > min(lo) - pad * 1.2) & (lon < max(lo) + pad * 1.2)
    d, _, _ = _seg_dist(pts[m], P)
    keep = d <= radius_m
    return lat[m][keep], lon[m][keep]


def _corridor_edge_m(wm, wps, radius_m):
    lat, lon = wm.fringe_cells(None, near=(1, 1))
    if len(lat) == 0 or len(wps) < 2:
        return 0.0
    lat0 = float(np.mean([w.lat for w in wps]))
    k = math.pi / 180 * EARTH_R
    la = [w.lat for w in wps]; lo = [w.lon for w in wps]
    pad = radius_m / 111000 * 1.5
    m = (lat > min(la) - pad) & (lat < max(la) + pad) & (lon > min(lo) - pad * 1.2) & (lon < max(lo) + pad * 1.2)
    pts = np.c_[lon[m] * k * math.cos(math.radians(lat0)), lat[m] * k]
    d, _, _ = _seg_dist(pts, _route_xy(wps, lat0))
    return float((d <= radius_m).sum()) * wm.cell_m_y * 0.75


def suggest_for_area(wm: WaterMap, poly, params=None, start_points=None, max_pods=12):
    """For a selected area: how many pods, how to split it, and a path for each.
    Returns up to three options around the recommendation."""
    p = _m(params)
    edge = fringe_length_m(wm, poly)
    lat, lon = wm.fringe_cells(poly)
    if len(lat) < 10:
        lat, lon = wm.coast_cells(poly)
        if len(lat) < 10:
            raise ValueError("no usable water edge in this area: draw it over a shoreline or mangrove creek")
    need = pods_needed(edge, p["budget_min"], p)
    rec = min(max_pods, max(1, need["by_budget"]))
    options = []
    for n in sorted({max(1, rec - 1), rec, min(max_pods, rec + 1)}):
        try:
            secs = partition(wm, n, poly) if n > 1 else [{"polygon": poly, "center": [float(np.mean(lat)), float(np.mean(lon))]}]
        except ValueError:
            continue
        plans = []
        for s in secs:
            spoly = _clip_to(poly, s["polygon"])
            try:
                wps, st = plan_sector(wm, spoly, p["budget_min"])
            except ValueError:
                continue
            T = loop_durations(wm, wps, True, dict(p, runs=120))
            plans.append({"polygon": spoly, "center": s.get("center"), "waypoints": [w.as_dict() for w in wps],
                          "length_m": st["length_m"], "loop_min": round(float(np.median(T)), 1) if len(T) else None,
                          "loop_p90": round(float(np.percentile(T, 90)), 1) if len(T) else None})
        if not plans:
            continue
        routes = [[Waypoint(**w) for w in pl["waypoints"]] for pl in plans]
        det = detection(wm, routes, lat, lon, dict(p, runs=400), np.random.default_rng(9),
                        loop_min=float(np.median([pl["loop_min"] or 60 for pl in plans])))
        options.append({"pods": len(plans), "plans": plans, "detection": det, "recommended": n == rec})
    return {"edge_km": round(edge / 1000, 2), "pods_needed": need, "options": options, "assumptions": p}


def _clip_to(area, sector):
    """Keep the sector polygon but pull vertices that lie outside the area onto the area's bbox.
    (Good enough for planning; fringe selection itself is masked by both.)"""
    la = [q[0] for q in area]; lo = [q[1] for q in area]
    return [[min(max(a, min(la)), max(la)), min(max(b, min(lo)), max(lo))] for a, b in sector]
