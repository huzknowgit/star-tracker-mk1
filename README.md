# Tracker Mk1

A shop-made, single-axis camera star tracker for lenses up to 200 mm, plus a motorized wedge that polar aligns it automatically. Every mechanical part is machined from 6061 and bronze. You buy only the electronics, the bearings and the worm set.

The design is a parametric [build123d](https://github.com/gumyr/build123d) model that exports STEP files for Fusion CAM. A three.js page animates the real CAD meshes, so you can see how each mechanism works.

![Tracker Mk1 on the auto polar align wedge](cad/out/renders/01_full_assembly_lat40.png)

## The idea

**Tracker Mk1 (Rev C, 200 mm build)**, a Nomad-sized box (95 × 85 mm):

- RA drive: a pancake NEMA 17 drives a steel worm through an Oldham coupler. The worm turns a bronze m0.5 × 100T wheel on a hollow RA shaft, with an Ø8 bore to sight the pole.
- The worm runs on a **spring-loaded carriage** that pivots on a pin, so there's no backlash.
- A **clutch knob** frees the camera so you can swing it by hand.
- Electronics: ESP32 + TMC2209, running from a USB-C power bank at 5 V.

| | |
|---|---|
| RA resolution | 1.01″ per microstep (200 × 64 × 100) |
| Sidereal rate | 14.86 µsteps/s, worm period 862 s |
| Payload | 2 kg |

**Auto polar align wedge (M09–M13):**

- Altitude: a NEMA 17 in a trunnion cradle turns a T8×2 lead screw. A brass nut in a second trunnion tilts a hinged seat plate through latitude 20–60°, at 1.5–3.0″ per µstep.
- Azimuth: a NEMA 17 spins an M5 screw. A nut carrier on a guide rod pushes a 6 mm ball against a lug 118 mm from the pivot, with a return spring. Range ±8°, 0.44″ per µstep.
- The routine:
  1. Shoot three frames with 30° RA moves between them.
  2. Plate solve them with ASTAP. The circle through the three points has its centre on the real RA axis.
  3. Drive alt and az to the pole, then check with one more frame (target under 2′).

| Inside the box | Section through the RA axis |
|---|---|
| ![](cad/out/renders/04_tracker_lid_off.png) | ![](cad/out/renders/05_section_ra_axis.png) |

![Wedge at latitude 20, 40 and 60 degrees](cad/out/renders/02_side_lat20_40_60.png)

## Tracker Mk1 Lite

The cheap variant keeps only the rotating part. The Mk1 drive box screws onto your ball head, and a "straw" polar sight replaces the motorized wedge: an Ø8 brass tube in a bracket bored parallel to the RA axis, with a 1.5 mm pinhole at the eye and a fishing-line crosshair at the front.

- **Sight:** 3.0° upright field. Polaris sits 0.43 of the way out from the centre.
- **Alignment:** about 0.2–0.3°.
- **Parts you buy:** about $33–53, down from $115–143 with the auto wedge.
- **Sub length:** several minutes at 24–50 mm. At 200 mm the worm's periodic error limits you to about 60–90 s.

![Tracker Mk1 Lite](cad/out/lite/renders/01_lite_iso.png)

| Path | What |
|---|---|
| [`cad/lite.py`](cad/lite.py) | Sight parts L01–L06 + ball-head reference, checks, STEP export, renders |
| [`cad/out/lite/`](cad/out/lite) | STEP (bracket, caps, housing with taps, assemblies) and renders |
| [`web-lite/`](web-lite) | **Tracker Mk1 Lite Explorer**: 3D model with a live view through the straw for practising alignment |

### W1 manual polar wedge

A hand-adjusted wedge for the Lite tracker. It replaces fiddling with a ball head. It reuses the hinge, trunnion and pivot geometry of the motorized wedge, with knobs instead of motors:

- **Altitude:** a T8×2 lead screw is anchored in a lower trunnion. A Ø36 knurled knob carries a brass T8 nut and turns inside the upper trunnion, at the south end of the seat. That's 1.3–2.7° per turn across latitude 20–60°, and the screw holds itself.
- **Azimuth:** two M6×0.75 ball-end thumbscrews push-push a solid lug 118 mm from the pivot. That's 0.36° per turn; snug both to lock.
- **Tracker:** sits on the seat turned 90°, so the straw sight hangs off the west edge. The sight is raised 26 mm so your eye can reach it.

The model passes interference checks at latitude 20/40/60° × azimuth ±8°. Files are in [`cad/wedge_manual.py`](cad/wedge_manual.py) and [`cad/out/wedge_manual/`](cad/out/wedge_manual).

![W1 manual wedge](cad/out/wedge_manual/renders/01_W1_iso_lat40.png)

### Phone assist: your phone as a polar scope

The straw stays for a quick look. For a closer alignment, a phone cradle screws onto the output plate's 3/8″ thread in place of the camera ball head, with the phone lying flat and its rear camera looking up the axis.

1. Shoot 3–4 night-mode photos, turning the phone about a quarter turn on the clutch between shots.
2. Load them into **Phone Polar Align** (`web-phone/`) and tap Polaris in each photo and Kochab in at least one.
3. Read off the result.

Polaris traces a circle whose centre is the true RA axis, so the cradle needs no adjustment. The tool works out the lens from the Polaris–Kochab separation and finds the pole from the precessed star positions. It then gives the W1 knob and thumbscrew turns, or ball-head moves, and checks the result with one more photo.

On synthetic photos with the camera 4.5° off-axis, it recovers the true error exactly and reads 0.1′ after the correction.

| Path | What |
|---|---|
| [`cad/phone_mount.py`](cad/phone_mount.py) | Cradle P01–P03 (stem, bar + fixed jaw, sliding jaw for 64–84 mm phones); clearance-checked at 12 RA angles |
| [`cad/out/phone_mount/`](cad/out/phone_mount) | STEP files and renders |
| [`web-phone/`](web-phone) | Phone Polar Align: photo loading with EXIF un-rotation, tap-to-snap star marking, alignment maths, sample photos with a known answer |

## Worm set model

The worm and wheel are bought as a matched m0.5 100:1 set, but the CAD models them properly ([`cad/worm_drive.py`](cad/worm_drive.py), [`docs/worm-drive.md`](docs/worm-drive.md)):

- **Geometry:** DIN 3975 ZA worm, m0.5, single start, q = 20. The drive self-locks, with a 2.86° lead angle.
- **Wheel:** teeth are **generated by simulating the hob**, so they are the true envelope of the worm.
- **Mesh:** the test suite turns the worm through a full revolution with the wheel following, and finds zero overlap at every step.
- **Error budget:** about ±18″ of periodic error for a good set; a typical bought worm will be 2–3× that until lapped and PEC is running.

## Box tested part by part

`cad/tests/test_box.py` runs 33 checks on the real CAD:

- interference, mates and running clearances;
- RA, worm and carriage motion sweeps;
- axial retention;
- hole walls and the sight line;
- loads for a 2 kg payload.

The first run found seven problems: the sight line blocked, the RA cartridge and carriage free to lift out, the worm with no axial location, the Oldham overloaded, the clutch slipping and the spring too weak. All seven are fixed, and all 33 checks now pass. Fusion's own interference check agrees.

[`cad/out/box/PARTS.md`](cad/out/box/PARTS.md) has every part on its own: a STEP file, a render among its mates, and a sheet with fits and measured gaps. Details are in [`cad/README.md`](cad/README.md#box-tests-cadteststest_boxpy).

## Repository layout

| Path | What |
|---|---|
| [`cad/star_tracker.py`](cad/star_tracker.py) | The whole model. Parameters at the top; builds, checks interference, exports STEP/STL |
| [`cad/render.py`](cad/render.py) | VTK renders and section cuts |
| [`cad/box_checks.py`](cad/box_checks.py), [`cad/tests/`](cad/tests) | Box motion groups, mates, sweeps, retention and load checks; pytest suite |
| [`cad/box_parts.py`](cad/box_parts.py), [`cad/out/box/`](cad/out/box) | Every box part on its own: STEP, render, sheet |
| [`cad/worm_drive.py`](cad/worm_drive.py) | Model of the bought worm set: worm, hobbed-envelope wheel (cached in `cad/out/cache/`), gear data, PE budget |
| [`cad/drawings.py`](cad/drawings.py), [`cad/out/drawings/`](cad/out/drawings) | Shop drawings for M01–M07c: A3 PDF/PNG per part plus one combined PDF |
| [`cad/assembly_guide.py`](cad/assembly_guide.py), [`cad/out/assembly/`](cad/out/assembly) | Step-by-step assembly guide PDF, every picture rendered from the CAD |
| [`cad/cam_models.py`](cad/cam_models.py), [`cad/out/cam/`](cad/out/cam) | CAM-ready STEP for M01–M07c (fits at mid-tolerance, threads at cut size, machining frames) to program in Fusion Manufacture |
| [`docs/machining.md`](docs/machining.md) | How to make each box part on the PCNC 440 and 8L: setups, tools, feeds, Fusion simulation and PathPilot checks |
| [`fusion/TrackerBoxCheck/`](fusion/TrackerBoxCheck) | Fusion script: import, interference, RA sweep, joints |
| [`cad/README.md`](cad/README.md) | Model notes, checks, and where it departs from the Rev C design page |
| [`cad/out/step/`](cad/out/step) | One STEP per machined part (M01–M13), plus tracker and full assemblies |
| [`cad/out/renders/`](cad/out/renders) | Preview images |
| [`web/`](web) | **Tracker Mk1 Explorer**, the interactive 3D how-it-works page |

## Run it

Requires Python 3.11; OpenCascade wheels lag behind the newest Python.

```powershell
py -3.11 -m venv .venv
.venv\Scripts\python -m pip install -r cad\requirements.txt
.venv\Scripts\python cad\star_tracker.py     # build, export STEP/STL, interference checks (~1 min)
.venv\Scripts\python cad\render.py           # PNG renders (~1 min)
.venv\Scripts\python web\build_assets.py     # refresh the meshes the web page loads
.venv\Scripts\python -m http.server 8765 --directory web   # then open http://localhost:8765
```

When the worm set arrives, measure it and update the parameters at the top of `cad/worm_drive.py`, then rerun the scripts. The first run generates the hobbed wheel (a few minutes); after that it's cached in `cad/out/cache/`.

## Status

- The model passes pairwise interference checks at latitude 20/40/60° × azimuth −8/0/+8°. The worm and wheel overlap slightly, which is expected: they're placeholder tooth forms.
- Not done yet:
  - Fusion drawings and thread callouts (tapped holes are modelled at tap-drill size).
  - Tolerances and fits.
  - Limit switches.
  - ESP32 firmware, and the Pi-side alignment script (gphoto2 + ASTAP).
