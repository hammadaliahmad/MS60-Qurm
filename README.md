<div align="center">

<img src="assets/readme/hero.jpg" alt="MS-60 Qurm patrolling a mangrove creek (concept visualisation)" width="100%">

# 🛶 MS-60 Qurm

<sub>*Qurm* (قرم) is the Emirati name for the grey mangrove, *Avicennia marina*, the tree this boat is built to protect.</sub>

### A 60 cm, solar-powered, self-righting robot boat that patrols mangrove creeks and raises the alarm the moment it sees oil.

**Built for the Marawah Marine Biosphere Reserve, Abu Dhabi** · Tatweer Environmental

![Revision](https://img.shields.io/badge/design-Rev%20D-F5B700?style=for-the-badge)
![Status](https://img.shields.io/badge/status-pre--prototype-1f6feb?style=for-the-badge)
![Firmware](https://img.shields.io/badge/firmware-C%2B%2B%20%C2%B7%20ESP32--S3-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![Control](https://img.shields.io/badge/control-Python%20%C2%B7%20FastAPI-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Radio](https://img.shields.io/badge/radio-LoRa%20868%20MHz-8A2BE2?style=for-the-badge)

[**▶ Try the 3D water simulation**](https://hammadaliahmad.github.io/MS60-Qurm/simulation/) &nbsp;·&nbsp;
[**🗺 Fleet control demo**](https://hammadaliahmad.github.io/MS60-Qurm/control-centre/dist/) &nbsp;·&nbsp;
[**📘 Full Project Brief**](https://github.com/hammadaliahmad/MS60-Qurm/blob/d3b5cfad20ef24a613781110d0b2417aa34b7a79/docs/MS-60%20Qurm%20-%20Full%20Project%20Brief-%20Edition%201.0.pdf) &nbsp;·&nbsp;
[**🎬 Exploded view**](media/exploded-view/ms60_exploded_view_1080p.mp4)

</div>

---

## 🌊 Why this exists

In October 2026 the *Gem No. 2* tanker spill reached about 30 km of UAE coastline. It was tracked by satellite and aircraft, and neither can see **under the mangrove canopy** or watch a creek around the clock. Severely oiled mangroves can take **20 to 30+ years** to recover.

Existing buoys in the reserve measure general water quality but **no hydrocarbons**. Radar satellites confuse calm water and algae with oil and pass over only every few days, while the tide can push oil into the roots within hours.

**MS-60 fills that gap.** A small fleet of quiet patrol boats sweeps the creeks on tide-synced loops, tells oil apart from algae on the spot, and sends a GPS-tagged alert with drift direction over a LoRa mesh to a gateway buoy, and from there to response crews.

---

## ✨ At a glance

<table>
<tr>
<td width="50%" valign="top">

| | |
|---|---|
| 📏 **Size** | 605 × 170 × 172 mm |
| ⚖️ **Mass** | 6.66 kg (119 CAD parts, 0 clashes) |
| 🚤 **Cruise** | 0.40 m/s, ~2.9 km of creek a day |
| 🌱 **Min. depth** | Stops at 12 cm of water |
| ☀️ **Power** | 19 Wp solar crown + 154 Wh LiFePO₄ |
| 📡 **Radio** | 868 MHz encrypted LoRa mesh |

</td>
<td width="50%" valign="top">

| | |
|---|---|
| 🛟 **Unsinkable** | 98 % reserve buoyancy, floats level even with the dry bay flooded |
| 🔄 **Self-righting** | GM 18.8 mm, righting arm positive from 5° to 175°, no stable upside-down position |
| 💧 **Waterproof** | IP68 dry bay, two FKM O-rings, vacuum-tested at every closing |
| 🌀 **No exposed props** | Twin internal ducted water-jets, reversible |
| 🔬 **Oil vs algae** | 365 nm UV fluorescence + AS7341 spectral sensor |

</td>
</tr>
</table>

---

## 🔄 Is it really self-righting?

Yes. The numbers come from the hydrostatics in the [engineering calculations](docs/specification/MS-60-engineering-calculations.pdf) and are checked again in [`simulation/physics_check.py`](simulation/physics_check.py):

| Condition | GM | Max righting arm | Righting arm > 0 | Flipped 178° → upright (< 10°) |
|---|---|---|---|---|
| Intact | 18.8 mm | 19.2 mm at 85° | 5° to 175° | ~1.2 to 1.6 s |
| Dry bay flooded | 21.2 mm | 20.6 mm at 75° | 5° to 175° | ~1.2 to 1.8 s |

The heavy battery sits low in a sealed keel spine and the buoyant foam-filled crown sits high, so the boat has no upside-down resting point. You can flip it yourself in the [3D simulation](simulation/index.html) and watch it come back.

---

## 🖼 Gallery

<table>
<tr>
<td><img src="assets/readme/side-profile.jpg" alt="Side profile"></td>
<td><img src="assets/readme/waterline.jpg" alt="Above and below the waterline"></td>
<td><img src="assets/readme/dry-bay.jpg" alt="Lid lifted, dry electronics bay"></td>
</tr>
<tr>
<td align="center"><sub>Slim two-tier yellow hull</sub></td>
<td align="center"><sub>Riding at its 92 mm waterline</sub></td>
<td align="center"><sub>Dry electronics bay under the lid</sub></td>
</tr>
<tr>
<td><img src="assets/readme/stern-nozzles.jpg" alt="Stern water-jet nozzles"></td>
<td><img src="assets/readme/aerial-creek.jpg" alt="Aerial view of a creek patrol"></td>
<td><img src="assets/readme/oil-vs-algae.jpg" alt="Oil sheen vs algae"></td>
</tr>
<tr>
<td align="center"><sub>Twin stern jets, no external moving parts</sub></td>
<td align="center"><sub>Patrolling a Marawah creek</sub></td>
<td align="center"><sub>What it has to tell apart: oil sheen vs algae</sub></td>
</tr>
<tr>
<td><img src="assets/readme/fleet-dusk.jpg" alt="Fleet at dusk"></td>
<td><img src="assets/readme/choke-point.jpg" alt="Parked at a tidal choke point"></td>
<td><img src="assets/readme/launch.jpg" alt="One-person launch from a jetty"></td>
</tr>
<tr>
<td align="center"><sub>A fleet, one sector per boat</sub></td>
<td align="center"><sub>Parked at a tidal choke point at low tide</sub></td>
<td align="center"><sub>Light enough for a one-person launch</sub></td>
</tr>
</table>

> [!NOTE]
> **No physical prototype exists yet.** All photos above are AI-generated concept visualisations of the Rev D design. Each image's required label is listed in [`media/renders/PROVENANCE_LABELS.txt`](media/renders/PROVENANCE_LABELS.txt). Please keep those labels when you reuse them.

---

## 🧩 How it works

```mermaid
flowchart LR
    subgraph BOAT["🛶 MS-60 boat (ESP32-S3)"]
        S["UV + spectral oil sensor<br/>sonar · ultrasonics · GNSS · IMU"] --> F["Firmware<br/>patrol · avoid · verify · self-protect"]
        F --> J["Twin ducted water-jets"]
    end
    F -- "AES-128 LoRa mesh<br/>868 MHz, up to 4 hops" --> G["📡 Gateway buoy<br/>Heltec V3 bridge"]
    G -- "USB serial / LTE-M / satellite" --> C["🗺 Fleet control centre<br/>FastAPI + Leaflet"]
    C -- "routes · commands · tide beacons" --> G
    C -- "alert webhook" --> R["🚨 EAD · NCEMA · ADNOC<br/>response crews"]
```

1. **Patrol.** In the mid-to-high tide window the boat follows its sector's loop at 0.40 m/s, and at low tide it parks at a deeper sentry point and keeps sensing.
2. **Sense.** A pulsed 365 nm UV LED makes oil fluoresce blue-violet. The spectral sensor compares that with algae's red chlorophyll signal to tell the two apart.
3. **Verify.** On a first hit it reports *OIL SUSPECTED*, holds for 30 to 60 s, maps the slick edge on four 5 m legs, and reports again. *HIGH CONFIDENCE* needs repeat hits or a second boat's confirmation.
4. **Alert.** A GPS-tagged alert with drift goes over the mesh to the gateway and the control centre, which forwards it to responders.
5. **Survive.** It handles capsize, leaks, clogged intakes, roots, mudbanks and lost radio contact on its own. All 27 firmware rules from the dossier are implemented.

---

## 📂 What's in this repository

```
ms60-qurm/
├── 📘 docs/
│   ├── specification/      Spec dossier, sensor suite, materials, engineering calcs, simulation design review
│   ├── drawings/           Rev D blueprint and technical illustrations
│   └── business/           Business feasibility report (Abu Dhabi and Dubai)
├── 📐 cad/                 Rev D full assembly, STEP (zipped, unzip to open)
├── 🌊 simulation/          Interactive 3D water simulation (open index.html) + physics check
│   └── wasm/               Builds the real firmware to WebAssembly for the sim
├── 🔧 firmware/            Boat firmware, C++ for ESP32-S3 + desktop simulator + 77 unit tests
├── 🗺 control-centre/      Fleet control centre: Python backend, web console, gateway-buoy firmware
│   └── dist/               Same console running fully in the browser, no install
├── 🧮 analysis/            Script that reproduces every engineering number
├── 🎬 media/
│   ├── exploded-view/      1080p exploded-view animation + still
│   └── renders/            30 concept images in 5 themed folders + provenance labels
└── 🖼 assets/readme/       Web-sized images used on this page
```

| I want to… | Go to |
|---|---|
| Understand the whole design | [`docs/specification/MS-60-specification-dossier.pdf`](docs/specification/MS-60-specification-dossier.pdf) |
| See the drawings | [`docs/drawings/MS-60-blueprint.pdf`](docs/drawings/MS-60-blueprint.pdf) |
| Watch it float, flip and self-right | [`simulation/index.html`](simulation/index.html) |
| Open the 3D model in CAD | [`cad/MS-60-RevD-assembly.step.zip`](cad/MS-60-RevD-assembly.step.zip) |
| Read or flash the boat code | [`firmware/`](firmware/README.md) |
| Run a fleet | [`control-centre/`](control-centre/README.md) |
| Check the maths | [`analysis/engineering_numbers.py`](analysis/engineering_numbers.py) |
| See the business case | [`docs/business/`](docs/business/MS-60-business-feasibility-report.pdf) |

---

## 🚀 Quick start

### 1. The 3D simulation (no install)

Download or clone the repo and open **`simulation/index.html`** in Chrome, Edge or Firefox. It runs the real firmware core compiled to WebAssembly on a simulated hull in water.

### 2. The fleet control centre

<img src="assets/readme/control-centre.jpg" alt="Fleet control centre console" width="100%">

**Browser-only demo:** open `control-centre/dist/index.html` through any static web server (for example GitHub Pages, below).

**Full backend with a simulated fleet of 5 boats:**

```bash
cd control-centre/backend
pip install -r requirements.txt
python app.py --sim          # then open http://localhost:8060
python -m pytest -q tests    # 10 tests
```

### 3. The firmware

```bash
cd firmware
pio run                                   # build for the Heltec WiFi LoRa 32 V3
cmake -B build && cmake --build build     # desktop simulator + unit tests
```

See [`firmware/README.md`](firmware/README.md) for wiring, provisioning and the radio protocol.

### 4. The engineering numbers

```bash
python analysis/engineering_numbers.py
```

---

## 🛠 Exploded view

<img src="assets/readme/exploded.jpg" alt="MS-60 exploded view" width="100%">

119 parts in Rev D: a foam-filled hull, sealed battery spine in the keel, CuNi-sleeved wet-rotor thrusters inside the ducts, an IP68 dry bay with one electronics tray, and a 19 Wp four-string solar crown. Wetted metal is copper-nickel, nickel-aluminium bronze or titanium only, with no stainless steel anywhere. ▶ [Watch the 1080p animation](media/exploded-view/ms60_exploded_view_1080p.mp4)

---

## 🗺 Roadmap

- [x] Rev D design: 119 parts, 0 clashes, all 7 owner requirements met
- [x] Firmware for all 27 dossier rules, with a desktop simulator and unit tests
- [x] Fleet control centre with route planning and an encrypted radio protocol
- [x] Interactive 3D water and self-righting simulation
- [ ] Build the first physical prototype
- [ ] Tank tests: self-righting, seals, thrust
- [ ] 12-month field pilot at Marawah with the Environment Agency – Abu Dhabi
- [ ] Rev E plug-in water-quality sensor bay

---

## 🤝 Team

Made by **Team Arcturus** for the Tatweer Environment Track hackathon.

<sub>License: to be decided. Until a license is added, all rights are reserved by the authors.</sub>

<div align="center">

**🌿 Protecting the mangroves that protect our coast. 🌿**

</div>
