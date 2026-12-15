"""MS-60 fleet control centre server.

    python app.py --sim                      # simulated fleet, no hardware
    python app.py --serial /dev/ttyUSB0      # gateway buoy on USB
    python app.py --udp 1700                 # gateway buoy over LTE-M / satellite

Then open http://localhost:8060. Set MS60_TOKEN to require a bearer token for
every request that changes something (commands, routes, sectors).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import time

import uvicorn
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from ms60.links import SerialLink, UdpLink
from ms60.site import build

HERE = os.path.dirname(os.path.abspath(__file__))
FRONTEND = os.path.join(HERE, "..", "frontend")

ap = argparse.ArgumentParser()
ap.add_argument("--site", default=os.path.join(HERE, "sites", "marawah.json"))
ap.add_argument("--sim", action="store_true", help="run a simulated fleet")
ap.add_argument("--warp", type=float, default=20, help="simulator speed-up")
ap.add_argument("--serial", help="gateway buoy serial port")
ap.add_argument("--udp", type=int, help="UDP port the gateway buoy sends to")
ap.add_argument("--db", default=os.path.join(HERE, "ms60.db"))
ap.add_argument("--host", default="0.0.0.0")
ap.add_argument("--port", type=int, default=8060)
ap.add_argument("--webhook", action="append", default=[], help="POST every alert as JSON to this URL (EAD portal etc.)")
args = ap.parse_args()

key = os.environ.get("MS60_KEY")  # 32 hex digits; the fleet key set on every boat with `key ...`
core, api, sim = build(args.site, sim=args.sim, db=":memory:" if args.sim else args.db, warp=args.warp, key_hex=key)
if not args.sim and core.cfg["network_key"] == "303132333435363738393a3b3c3d3e3f":
    print("WARNING: using the example network key from the firmware simulator. Set MS60_KEY to your fleet key.")
TOKEN = os.environ.get("MS60_TOKEN")

app = FastAPI(title="MS-60 fleet control")
clients: set[asyncio.Queue] = set()


def fanout(kind, data):
    msg = json.dumps({"type": kind, "data": data}, default=str)
    for q in list(clients):
        if q.qsize() < 500:
            q.put_nowait(msg)


core.on(fanout)


def alert_json(al):
    """Dossier alert payload for EAD / NCEMA / ADNOC dashboards."""
    return {"pod_id": f"MS60-{al['boat']:03d}", "utc": al["utc"], "lat": al["lat"], "lon": al["lon"], "hdop": al["hdop"],
            "blue_445": al["blue_445"], "red_680": al["red_680"], "oil_algae_ratio": al["ratio"],
            "status": al["status"].replace("_", " "), "confidence_pct": al["confidence"], "depth_cm": al["depth_cm"],
            "battery_pct": al["battery"], "drift_dir_deg": al["drift_dir"], "drift_cms": al["drift_cms"],
            "slick_edge_m": al["edge_m"], "confirmed_by": al["confirmed_by"]}


if args.webhook:
    import httpx

    def hook(kind, data):
        if kind != "alert":
            return
        body = alert_json(data)
        async def post():
            async with httpx.AsyncClient(timeout=10) as c:
                for url in args.webhook:
                    try:
                        await c.post(url, json=body)
                    except Exception as e:
                        core.log(f"Webhook {url} failed: {e}", "warn", kind="webhook")
        asyncio.get_event_loop().create_task(post())

    core.on(hook)


@app.middleware("http")
async def auth(request: Request, call_next):
    if TOKEN and request.url.path.startswith("/api/") and request.method != "GET":
        if request.headers.get("authorization") != f"Bearer {TOKEN}":
            return JSONResponse({"error": "unauthorised"}, 401)
    return await call_next(request)


@app.get("/api/alerts.json")
async def alerts_feed():
    return [alert_json(a) for a in core.alerts.values()]


@app.api_route("/api/{path:path}", methods=["GET", "POST", "PUT", "DELETE"])
async def api_route(path: str, request: Request):
    body = {}
    if request.method != "GET":
        try:
            body = await request.json()
        except Exception:
            body = {}
    else:
        body = dict(request.query_params)
    code, out = api.handle(request.method, "/api/" + path, body)
    return JSONResponse(json.loads(json.dumps(out, default=str)), code)


@app.websocket("/ws")
async def ws(sock: WebSocket):
    if TOKEN and sock.query_params.get("token") != TOKEN:
        await sock.close(code=4401)
        return
    await sock.accept()
    q: asyncio.Queue = asyncio.Queue()
    clients.add(q)
    try:
        while True:
            msg = await q.get()
            await sock.send_text(msg)
    except WebSocketDisconnect:
        pass
    finally:
        clients.discard(q)


@app.get("/")
async def index():
    return FileResponse(os.path.join(FRONTEND, "index.html"))


app.mount("/", StaticFiles(directory=FRONTEND), name="static")


@app.on_event("startup")
async def start():
    link = None
    if args.serial:
        link = SerialLink(args.serial)
    elif args.udp:
        link = await UdpLink.open(port=args.udp)
    if link:
        core.link = link

    async def loop():
        last = time.monotonic()
        tick = 0
        while True:
            await asyncio.sleep(0.25)
            now = time.monotonic()
            dt, last = now - last, now
            if sim:
                sim.advance(dt * sim.clock.warp)
                tick += 1
                if tick % 4 == 0:
                    fanout("clock", {"now": core.clock.now(), "warp": sim.clock.warp, "sim": sim.view()})
            else:
                if link:
                    for raw, rssi, snr in link.poll():
                        core.on_frame(raw, rssi, snr)
                core.tick()
                tick += 1
                if tick % 4 == 0:
                    fanout("clock", {"now": core.clock.now()})

    asyncio.get_event_loop().create_task(loop())


if __name__ == "__main__":
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
