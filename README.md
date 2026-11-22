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

## Repository layout

| Path | What |
|---|---|
| [`cad/star_tracker.py`](cad/star_tracker.py) | The whole model. Parameters at the top; builds, checks interference, exports STEP/STL |
| [`cad/render.py`](cad/render.py) | VTK renders and section cuts |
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

When the worm set arrives, measure it and update `CENTER_DIST`/`WORM_PD`, `FACE_W`, `WHEEL_BORE`, `WORM_BORE` and `WORM_LEN` at the top of `star_tracker.py`. Then rerun the three scripts.

## Status

- The model passes pairwise interference checks at latitude 20/40/60° × azimuth −8/0/+8°. The worm and wheel overlap slightly, which is expected: they're placeholder tooth forms.
- Not done yet:
  - Fusion drawings and thread callouts (tapped holes are modelled at tap-drill size).
  - Tolerances and fits.
  - Limit switches.
  - ESP32 firmware, and the Pi-side alignment script (gphoto2 + ASTAP).
