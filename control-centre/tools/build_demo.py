"""Builds dist/: the frontend plus the backend as one JSON bundle, so the page
can run the real Python backend in the browser (Pyodide) when no server is
there. Run from control-centre/:  python tools/build_demo.py"""
import base64
import json
import os
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIST = os.path.join(ROOT, "dist")
shutil.rmtree(DIST, ignore_errors=True)
shutil.copytree(os.path.join(ROOT, "frontend"), DIST)
files = {}
be = os.path.join(ROOT, "backend")
for sub in ("ms60", "sites", "data"):
    for f in sorted(os.listdir(os.path.join(be, sub))):
        if f.endswith((".py", ".json", ".npz")):
            files[f"{sub}/{f}"] = base64.b64encode(open(os.path.join(be, sub, f), "rb").read()).decode()
os.makedirs(os.path.join(DIST, "py"), exist_ok=True)
json.dump(files, open(os.path.join(DIST, "py", "bundle.json"), "w"))
print("dist/ ready:", len(files), "backend files bundled")
