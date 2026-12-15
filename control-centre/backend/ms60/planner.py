"""Route planning on a water / mangrove map of the reserve.

The map is a 0.0002 deg (~20 m) grid made from Sentinel-2 (water from NDWI,
mangrove from NDVI). It is a planning aid: creeks narrower than ~20 m do not
show, and the boats' own sonar logic (FW-6..8) still handles roots and banks.

  * snap a leg to water: straight if the line stays on water, otherwise A*
    round the land, then line-of-sight smoothing
  * order waypoints for the shortest loop (nearest neighbour + 2-opt)
  * plan a patrol loop for a sector along its mangrove fringe, sized to the
    boat's patrol-time budget
  * split the reserve's mangrove fringe into N balanced sectors
  * route statistics: length, time with per-leg speed caps, energy, land
    crossings, radio coverage
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .protocol import WP_SENSE, WP_SENSITIVE, Waypoint

CRUISE_MS = 0.40          # config.h CRUISE_SPEED_MS
SLOW_MS = 0.15            # FW-20 sensitive zone
W_PER_SIDE_CRUISE = 1.15  # config.h W_PER_SIDE_AT_CRUISE
HOTEL_W = 0.9             # ASSUMED electronics + sonar duty while patrolling
EARTH_R = 6371000.0


def haversine(a, b) -> float:
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(h))


def point_in_poly(lat, lon, poly) -> np.ndarray:
    """Vectorised ray casting. lat/lon arrays, poly = [[lat, lon], ...]."""
    lat = np.asarray(lat, float)
    lon = np.asarray(lon, float)
    inside = np.zeros(lat.shape, bool)
    n = len(poly)
    for i in range(n):
        y1, x1 = poly[i]
        y2, x2 = poly[(i + 1) % n]
        cond = (y1 > lat) != (y2 > lat)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = (x2 - x1) * (lat - y1) / (y2 - y1) + x1
        inside ^= cond & (lon < xint)
    return inside


def convex_hull(pts):
    pts = sorted(set(map(tuple, pts)))
    if len(pts) < 3:
        return [list(p) for p in pts]
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return [list(p) for p in lo[:-1] + hi[:-1]]


def _dilate_dist(mask: np.ndarray, steps: int) -> np.ndarray:
    """Chebyshev distance in cells to the nearest True cell, capped at steps+1."""
    dist = np.full(mask.shape, steps + 1, np.int16)
    cur = mask.copy()
    dist[cur] = 0
    for d in range(1, steps + 1):
        nxt = cur.copy()
        nxt[1:, :] |= cur[:-1, :]; nxt[:-1, :] |= cur[1:, :]
        nxt[:, 1:] |= nxt[:, :-1].copy(); nxt[:, :-1] |= nxt[:, 1:].copy()
        dist[nxt & ~cur] = d
        cur = nxt
    return dist


class WaterMap:
    def __init__(self, path: str):
        d = np.load(path)
        h, w = (int(v) for v in d["shape"])
        self.h, self.w = h, w
        self.water = np.unpackbits(d["water"])[: h * w].reshape(h, w).astype(bool)
        self.mangrove = np.unpackbits(d["mangrove"])[: h * w].reshape(h, w).astype(bool)
        self.west, self.south, self.east, self.north = (float(v) for v in d["bounds"])
        self.res = float(d["res"][0])
        self.mangrove_dist = _dilate_dist(self.mangrove, 6)
        self.land_dist = _dilate_dist(~self.water, 2)
        # Cell cost: open water 1, hugging land 1.6 (keeps legs off the bank)
        self.cost = np.where(self.land_dist <= 1, 1.6, 1.0)
        # Open water reachable from the map edge: boats are launched from the sea,
        # so ponds cut off inside the mangrove (at this resolution) are left out.
        self.sea = self._sea()
        lat0 = (self.north + self.south) / 2
        self.cell_m_x = self.res * math.pi / 180 * EARTH_R * math.cos(math.radians(lat0))
        self.cell_m_y = self.res * math.pi / 180 * EARTH_R

    def _sea(self):
        wat = self.water
        cur = np.zeros_like(wat)
        cur[0, :] = wat[0, :]; cur[-1, :] = wat[-1, :]; cur[:, 0] = wat[:, 0]; cur[:, -1] = wat[:, -1]
        for _ in range(5000):
            nxt = cur.copy()
            nxt[1:] |= cur[:-1]; nxt[:-1] |= cur[1:]; nxt[:, 1:] |= cur[:, :-1]; nxt[:, :-1] |= cur[:, 1:]
            nxt &= wat
            if (nxt == cur).all():
                break
            cur = nxt
        return cur

    # ------------------------------------------------------------ geometry
    def cell(self, lat, lon):
        r = int((self.north - lat) / self.res)
        c = int((lon - self.west) / self.res)
        return min(max(r, 0), self.h - 1), min(max(c, 0), self.w - 1)

    def center(self, r, c):
        return self.north - (r + 0.5) * self.res, self.west + (c + 0.5) * self.res

    def inside(self, lat, lon) -> bool:
        return self.south <= lat <= self.north and self.west <= lon <= self.east

    def is_water(self, lat, lon) -> bool:
        if not self.inside(lat, lon):
            return True  # off the map: open sea
        return bool(self.water[self.cell(lat, lon)])

    def near_mangrove_m(self, lat, lon) -> float:
        if not self.inside(lat, lon):
            return 1e9
        d = int(self.mangrove_dist[self.cell(lat, lon)])
        return d * self.cell_m_y if d <= 6 else 1e9

    def _line_cells(self, a, b):
        (r0, c0), (r1, c1) = a, b
        n = max(abs(r1 - r0), abs(c1 - c0), 1)
        rr = np.rint(np.linspace(r0, r1, n + 1)).astype(int)
        cc = np.rint(np.linspace(c0, c1, n + 1)).astype(int)
        return rr, cc

    def line_clear(self, a, b) -> bool:
        rr, cc = self._line_cells(a, b)
        return bool(self.water[rr, cc].all())

    def land_crossing_m(self, p, q) -> float:
        if not (self.inside(*p) and self.inside(*q)):
            return 0.0
        rr, cc = self._line_cells(self.cell(*p), self.cell(*q))
        frac = 1 - self.water[rr, cc].mean()
        return frac * haversine(p, q)

    # ------------------------------------------------------------ A*
    def _nearest_water(self, r, c, max_r=40):
        if self.water[r, c]:
            return r, c
        for rad in range(1, max_r):
            r0, r1 = max(r - rad, 0), min(r + rad + 1, self.h)
            c0, c1 = max(c - rad, 0), min(c + rad + 1, self.w)
            sub = self.water[r0:r1, c0:c1]
            if sub.any():
                ys, xs = np.nonzero(sub)
                k = np.argmin((ys + r0 - r) ** 2 + (xs + c0 - c) ** 2)
                return int(ys[k] + r0), int(xs[k] + c0)
        return r, c

    def astar(self, a, b, margin=60):
        """Cells from a to b over water. None if no path."""
        a = self._nearest_water(*a)
        b = self._nearest_water(*b)
        if a == b:
            return [a]
        r0 = max(min(a[0], b[0]) - margin, 0); r1 = min(max(a[0], b[0]) + margin, self.h - 1)
        c0 = max(min(a[1], b[1]) - margin, 0); c1 = min(max(a[1], b[1]) + margin, self.w - 1)
        W = c1 - c0 + 1
        water = self.water[r0 : r1 + 1, c0 : c1 + 1].ravel()
        cost = self.cost[r0 : r1 + 1, c0 : c1 + 1].ravel()
        H = r1 - r0 + 1
        sa = (a[0] - r0) * W + (a[1] - c0)
        sb = (b[0] - r0) * W + (b[1] - c0)
        br, bc = divmod(sb, W)
        g = {sa: 0.0}
        came = {}
        openh = [(0.0, sa)]
        SQ2 = 1.41421356
        nbrs = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2))
        closed = set()
        while openh:
            _, cur = heapq.heappop(openh)
            if cur == sb:
                break
            if cur in closed:
                continue
            closed.add(cur)
            cr, cc = divmod(cur, W)
            gc = g[cur]
            for dr, dc, step in nbrs:
                nr, nc = cr + dr, cc + dc
                if nr < 0 or nc < 0 or nr >= H or nc >= W:
                    continue
                n = nr * W + nc
                if not water[n] or n in closed:
                    continue
                ng = gc + step * cost[n]
                if ng < g.get(n, 1e18):
                    g[n] = ng
                    came[n] = cur
                    dy, dx = abs(br - nr), abs(bc - nc)
                    heapq.heappush(openh, (ng + (dx + dy) + (SQ2 - 2) * min(dx, dy), n))
        else:
            return None
        if sb not in came and sb != sa:
            return None
        path = [sb]
        while path[-1] != sa:
            path.append(came[path[-1]])
        path.reverse()
        return [(p // W + r0, p % W + c0) for p in path]

    def component(self, anchor, poly=None, pad_m=400):
        """Water cells connected to anchor, inside the polygon's bounding box (+pad)."""
        if not self.inside(*anchor):
            return None
        r, c = self._nearest_water(*self.cell(*anchor))
        if poly:
            la = [p[0] for p in poly]; lo = [p[1] for p in poly]
            pad = pad_m / self.cell_m_y
            r0, c0 = self.cell(max(la), min(lo)); r1, c1 = self.cell(min(la), max(lo))
            r0, c0 = max(int(r0 - pad), 0), max(int(c0 - pad), 0)
            r1, c1 = min(int(r1 + pad), self.h - 1), min(int(c1 + pad), self.w - 1)
        else:
            r0, c0, r1, c1 = 0, 0, self.h - 1, self.w - 1
        r0, r1 = min(r0, r), max(r1, r); c0, c1 = min(c0, c), max(c1, c)
        wat = self.water[r0 : r1 + 1, c0 : c1 + 1]
        cur = np.zeros_like(wat)
        cur[r - r0, c - c0] = True
        for _ in range(4000):
            nxt = cur.copy()
            nxt[1:] |= cur[:-1]; nxt[:-1] |= cur[1:]; nxt[:, 1:] |= cur[:, :-1]; nxt[:, :-1] |= cur[:, 1:]
            nxt &= wat
            if (nxt == cur).all():
                break
            cur = nxt
        full = np.zeros_like(self.water)
        full[r0 : r1 + 1, c0 : c1 + 1] = cur
        return full

    def smooth(self, cells):
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.line_clear(cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def water_leg(self, p, q):
        """Intermediate points (excluding p and q) that keep the leg p->q on water."""
        if not (self.inside(*p) and self.inside(*q)):
            return []
        a, b = self.cell(*p), self.cell(*q)
        if self.line_clear(a, b):
            return []
        cells = self.astar(a, b) or self.astar(a, b, margin=300)
        if not cells:
            return []
        cells = self.smooth(cells)
        return [self.center(r, c) for r, c in cells[1:-1]]

    def water_dist(self, p, q) -> float:
        pts = [p] + self.water_leg(p, q) + [q]
        return sum(haversine(pts[i], pts[i + 1]) for i in range(len(pts) - 1))

    # ------------------------------------------------------------ sectors
    def fringe_cells(self, poly=None, near=(2, 4)):
        """Water cells 20-80 m from mangrove: where a patrol sees the roots."""
        m = self.sea & (self.mangrove_dist >= near[0]) & (self.mangrove_dist <= near[1])
        rs, cs = np.nonzero(m)
        lat = self.north - (rs + 0.5) * self.res
        lon = self.west + (cs + 0.5) * self.res
        if poly:
            k = point_in_poly(lat, lon, poly)
            lat, lon = lat[k], lon[k]
        return lat, lon

    def coast_cells(self, poly):
        m = self.sea & (self.land_dist >= 2) & (self.land_dist <= 3)
        rs, cs = np.nonzero(m)
        lat = self.north - (rs + 0.5) * self.res
        lon = self.west + (cs + 0.5) * self.res
        k = point_in_poly(lat, lon, poly)
        return lat[k], lon[k]


# ---------------------------------------------------------------- ordering
def _tour_len(order, D, loop):
    s = sum(D[order[i], order[i + 1]] for i in range(len(order) - 1))
    return s + (D[order[-1], order[0]] if loop and len(order) > 2 else 0)


def two_opt(pts, loop=True, fix_first=True, D=None):
    """Nearest neighbour then 2-opt. pts = [(lat, lon)], returns an index order."""
    n = len(pts)
    if n <= 3:
        return list(range(n))
    if D is None:
        P = np.array(pts)
        lat0 = math.radians(P[:, 0].mean())
        xy = np.c_[P[:, 1] * math.cos(lat0), P[:, 0]] * (math.pi / 180 * EARTH_R)
        D = np.sqrt(((xy[:, None, :] - xy[None, :, :]) ** 2).sum(-1))
    start = 0
    order = [start]
    left = set(range(n)) - {start}
    while left:
        last = order[-1]
        nxt = min(left, key=lambda j: D[last, j])
        order.append(nxt)
        left.remove(nxt)
    improved = True
    it = 0
    while improved and it < 200:
        improved = False
        it += 1
        lo = 1 if fix_first else 0
        for i in range(lo, n - 1):
            for k in range(i + 1, n if loop else n):
                a, b = order[i - 1], order[i]
                c = order[k]
                d = order[(k + 1) % n] if (k + 1 < n or loop) else None
                if i == 0 and not loop:
                    continue
                old = D[a, b] + (D[c, d] if d is not None else 0)
                new = D[a, c] + (D[b, d] if d is not None else 0)
                if new < old - 1e-6:
                    order[i : k + 1] = reversed(order[i : k + 1])
                    improved = True
    return order


# ---------------------------------------------------------------- stats
def leg_speed(w: Waypoint, cruise=CRUISE_MS):
    v = w.speed_cms / 100 if w.speed_cms else cruise
    if w.flags & WP_SENSITIVE:
        v = min(v, SLOW_MS)
    return max(v, 0.05)


def route_stats(wm: WaterMap | None, wps: list[Waypoint], loop=True, gateway=None, radio_range_m=None, budget_min=None):
    pts = [(w.lat, w.lon) for w in wps]
    n = len(pts)
    legs = []
    if n >= 2:
        pairs = [(i, i + 1) for i in range(n - 1)] + ([(n - 1, 0)] if loop and n > 2 else [])
        for i, j in pairs:
            d = haversine(pts[i], pts[j])
            v = leg_speed(wps[j])
            land = wm.land_crossing_m(pts[i], pts[j]) if wm else 0.0
            legs.append({"from": i, "to": j, "m": d, "speed": v, "s": d / v, "land_m": land})
    length = sum(l["m"] for l in legs)
    t_move = sum(l["s"] for l in legs)
    t_loiter = sum(w.loiter_s for w in wps)
    # thrust power ~ v^3 (drag ~ v^2), 2 sides at W_PER_SIDE_CRUISE at cruise
    e_prop = sum(2 * W_PER_SIDE_CRUISE * (l["speed"] / CRUISE_MS) ** 3 * l["s"] for l in legs) / 3600
    e_hotel = HOTEL_W * (t_move + t_loiter) / 3600
    warnings = []
    bad = [l for l in legs if l["land_m"] > 25]
    if bad:
        warnings.append(f"{len(bad)} leg(s) cross land or mangrove: use Snap to water")
    for i, w in enumerate(wps):
        if wm and not wm.is_water(w.lat, w.lon):
            warnings.append(f"waypoint {i + 1} is on land")
    total_min = (t_move + t_loiter) / 60
    if budget_min and total_min > budget_min:
        warnings.append(f"loop takes {total_min:.0f} min, over the {budget_min:.0f} min patrol budget")
    far = None
    if gateway and radio_range_m:
        far = max((haversine(p, gateway) for p in pts), default=0)
    return {
        "length_m": round(length, 1), "time_min": round(total_min, 1), "loiter_min": round(t_loiter / 60, 1),
        "energy_wh": round(e_prop + e_hotel, 2), "propulsion_wh": round(e_prop, 2),
        "sensitive_legs": sum(1 for l in legs if l["speed"] <= SLOW_MS + 1e-6),
        "land_legs": [l["from"] for l in bad], "max_gateway_m": round(far, 0) if far is not None else None,
        "waypoints": n, "warnings": warnings,
        "legs": [{k: round(v, 1) if isinstance(v, float) else v for k, v in l.items()} for l in legs],
    }


# ---------------------------------------------------------------- planners
def flag_waypoints(wm: WaterMap, wps: list[Waypoint], sensitive_m=25.0):
    for w in wps:
        if wm.near_mangrove_m(w.lat, w.lon) <= sensitive_m:
            w.flags |= WP_SENSITIVE
        else:
            w.flags &= ~WP_SENSITIVE
    return wps


def snap_to_water(wm: WaterMap, wps: list[Waypoint], loop=True) -> list[Waypoint]:
    """Move waypoints off land and insert detours where a leg crosses land."""
    fixed = []
    for w in wps:
        if wm.inside(w.lat, w.lon) and not wm.is_water(w.lat, w.lon):
            r, c = wm._nearest_water(*wm.cell(w.lat, w.lon))
            w = Waypoint(*wm.center(r, c), w.speed_cms, w.flags, w.loiter_s)
        fixed.append(w)
    out = []
    n = len(fixed)
    for i, w in enumerate(fixed):
        out.append(w)
        if i + 1 < n or (loop and n > 2):
            q = fixed[(i + 1) % n]
            for la, lo in wm.water_leg((w.lat, w.lon), (q.lat, q.lon)):
                out.append(Waypoint(la, lo, q.speed_cms, 0, 0))
    return out[:256]


def optimize(wm: WaterMap, wps: list[Waypoint], loop=True, fix_first=True, snap=True):
    """Reorder for the shortest water distance, then snap legs to water."""
    core = [w for w in wps if w.flags or w.loiter_s] or wps
    # Drop pure "via" points (no flags, no loiter) only if the user had flagged some;
    # otherwise every point is a patrol point.
    pts = [(w.lat, w.lon) for w in core]
    n = len(pts)
    if n > 2:
        D = np.zeros((n, n))
        for i in range(n):
            for j in range(i + 1, n):
                D[i, j] = D[j, i] = wm.water_dist(pts[i], pts[j]) if n <= 40 else haversine(pts[i], pts[j])
        order = two_opt(pts, loop, fix_first, D)
        core = [core[k] for k in order]
    out = snap_to_water(wm, [Waypoint(w.lat, w.lon, w.speed_cms, w.flags, w.loiter_s) for w in core], loop) if snap else core
    return flag_waypoints(wm, out)


def _spaced(lat, lon, spacing_m, start=None, cap=60):
    """Greedy Poisson-disc pick of points at least spacing_m apart."""
    if len(lat) == 0:
        return []
    lat0 = math.radians(float(np.mean(lat)))
    k = math.pi / 180 * EARTH_R
    x = np.asarray(lon) * k * math.cos(lat0)
    y = np.asarray(lat) * k
    rng = np.random.default_rng(7)
    idx = rng.permutation(len(lat))
    picked = []
    px, py = [], []
    for i in idx:
        if px:
            d2 = (np.array(px) - x[i]) ** 2 + (np.array(py) - y[i]) ** 2
            if d2.min() < spacing_m ** 2:
                continue
        picked.append(i); px.append(x[i]); py.append(y[i])
        if len(picked) >= cap:
            break
    return [(float(lat[i]), float(lon[i])) for i in picked]


def plan_sector(wm: WaterMap, poly, budget_min=110.0, spacing_m=None, start=None, cruise=CRUISE_MS):
    """Patrol loop for one sector along its mangrove fringe, sized to the patrol-time budget.

    Starts from `start` (park point) or the densest stretch of fringe, keeps to the
    water body connected to it, and shrinks the patrolled stretch until the loop fits."""
    lat, lon = wm.fringe_cells(poly)
    source = "mangrove fringe"
    if len(lat) < 10:
        lat, lon = wm.coast_cells(poly)
        source = "shoreline (no mangrove found in sector)"
    if len(lat) == 0:
        raise ValueError("no water in this sector")
    if start:
        anchor = tuple(start)
    else:
        pick = _spaced(lat, lon, 120, cap=400)
        P = np.array(pick)
        k = math.pi / 180 * EARTH_R
        xy = np.c_[P[:, 1] * k * math.cos(math.radians(P[:, 0].mean())), P[:, 0] * k]
        dens = (((xy[:, None] - xy[None]) ** 2).sum(-1) < 400 ** 2).sum(1)
        anchor = tuple(P[int(dens.argmax())])
    comp = wm.component(anchor, poly)
    if comp is not None:
        keep = np.array([comp[wm.cell(a, b)] for a, b in zip(lat, lon)])
        if keep.sum() >= 3:
            lat, lon = lat[keep], lon[keep]
    d = np.array([haversine(anchor, (a, b)) for a, b in zip(lat, lon)])
    R = float(d.max()) + 1
    best = None
    for _ in range(12):
        m = d <= R
        spacing = spacing_m or max(110.0, R / 5)
        pts = _spaced(lat[m], lon[m], spacing, cap=40)
        pts = [anchor] + [p for p in pts if haversine(p, anchor) > spacing / 2]
        if len(pts) >= 3:
            order = two_opt(pts, True, True)
            wps = [Waypoint(*pts[i]) for i in order]
            for i, w in enumerate(wps):
                if i % 3 == 1:
                    w.flags |= WP_SENSE  # held optical reading every third point
            wps = flag_waypoints(wm, snap_to_water(wm, wps, True))
            st = route_stats(wm, wps, True)
            best = (wps, st, spacing, R)
            # nominal time + 20 %: real loops lose time to obstacle stops, currents and GNSS slow-downs
            if st["time_min"] * 1.2 <= budget_min:
                break
        R *= 0.78
    if not best:
        raise ValueError("sector too small to plan a loop")
    wps, st, spacing, R = best
    st.update(source=source, spacing_m=round(spacing), radius_m=round(R), anchor=list(anchor))
    if st["time_min"] * 1.2 > budget_min:
        st["warnings"].append("could not fit the budget: shrink the sector or raise the budget")
    return wps, st


def partition(wm: WaterMap, n: int, area=None, iters=25):
    """Split the mangrove fringe into n compact sectors of similar size (balanced k-means)."""
    lat, lon = wm.fringe_cells(area)
    if len(lat) < n:
        raise ValueError("not enough mangrove fringe to split")
    step = max(1, len(lat) // 6000)
    lat, lon = lat[::step], lon[::step]
    k = math.pi / 180 * EARTH_R
    X = np.c_[lon * k * math.cos(math.radians(float(lat.mean()))), lat * k]
    # farthest-point init
    cent = [X[np.argmin(X[:, 0])]]
    for _ in range(1, n):
        d = np.min([((X - c) ** 2).sum(1) for c in cent], axis=0)
        cent.append(X[np.argmax(d)])
    C = np.array(cent)
    target = len(X) / n
    for _ in range(iters):
        D = np.sqrt(((X[:, None, :] - C[None]) ** 2).sum(-1))
        lab = D.argmin(1)
        counts = np.bincount(lab, minlength=n)
        # Balance: penalise big clusters
        pen = (counts / target) ** 0.5
        lab = (D * pen[None]).argmin(1)
        C = np.array([X[lab == j].mean(0) if (lab == j).any() else C[j] for j in range(n)])
    sectors = []
    pad = 150 / k
    for j in range(n):
        m = lab == j
        if not m.any():
            continue
        pts = np.c_[lat[m], lon[m]]
        hull = convex_hull([tuple(np.round(p, 5)) for p in pts])
        cy, cx = pts[:, 0].mean(), pts[:, 1].mean()
        poly = []
        for la, lo in hull:
            dy, dx = la - cy, lo - cx
            d = math.hypot(dy, dx) or 1
            poly.append([round(la + dy / d * pad, 6), round(lo + dx / d * pad / math.cos(math.radians(cy)), 6)])
        sectors.append({"polygon": poly, "fringe_cells": int(m.sum() * step), "center": [float(cy), float(cx)]})
    return sectors


# ---------------------------------------------------------------- mesh
def mesh_paths(gateway, nodes: dict, range_m: float):
    """Fewest-hop path from each node to the gateway over links shorter than range_m.

    nodes = {id: (lat, lon)}. Returns {id: [id, relay..., 0]} or [] if cut off."""
    ids = [0] + list(nodes)
    pos = {0: tuple(gateway), **{i: tuple(p) for i, p in nodes.items()}}
    adj = {i: [j for j in ids if j != i and haversine(pos[i], pos[j]) <= range_m] for i in ids}
    prev = {0: None}
    q = [0]
    while q:
        nq = []
        for u in q:
            for v in adj[u]:
                if v not in prev:
                    prev[v] = u
                    nq.append(v)
        q = nq
    out = {}
    for i in nodes:
        if i not in prev:
            out[i] = []
            continue
        p = [i]
        while p[-1] != 0:
            p.append(prev[p[-1]])
        out[i] = p
    links = [[i, j] for i in ids for j in adj[i] if i < j]
    return out, links
