# Tracker Mk1 + auto polar align wedge: build123d model

A parametric model of the Rev C "Tracker Mk1" design: the 200 mm budget build, plus the motorized wedge M09–M13.

## Run

```powershell
.venv\Scripts\python cad\star_tracker.py          # build, STEP/STL export, interference checks (~1 min)
.venv\Scripts\python cad\render.py                # PNG previews (~1 min)
.venv\Scripts\python cad\star_tracker.py --lat 52 # full assembly STEP at another latitude
```

Every dimension is a named constant at the top of `star_tracker.py`. When the worm set arrives, measure it and update `CENTER_DIST` / `WORM_PD`, `FACE_W`, `WHEEL_BORE`, `WORM_BORE` and `WORM_LEN`, then rerun.

## Output (`cad/out/`)

| Path | What |
|---|---|
| `step/M01_Housing.step` … `M13d_…step` | One STEP per machined part, for Fusion CAM |
| `step/ASSY_tracker_mk1.step` | The tracker on its own, with named, coloured parts |
| `step/ASSY_full_lat40.step` | Tracker on the wedge at latitude 40° |
| `stl/` | The same machined parts as STL, for quick viewing |
| `renders/` | Shaded previews, two section cuts, and side views at 20/40/60° |
| `report.json` | Part volumes, drive numbers, interference results |

## Checks the script runs

- Pairwise interference for every part in the tracker.
- The whole wedge at latitude 40°, azimuth 0°.
- Every moving part against everything else at latitude 20/40/60° × azimuth −8/0/+8°.

The only overlap reported is worm ↔ wheel (about 9 mm³). Both are simplified placeholder tooth forms for the bought set.

## Where the model differs from the Rev C page

1. **Box:** 95 × 85 × 48 mm with an 8 mm lid and a 4 mm bearing boss. It's 120 × 85 × 81 mm including the motor, knob and output plate. Walls are 6 mm so the M3 lid screws can go straight into them.
2. **Clutch:** the knob is a ring nut on M15×1 between the lid and the output plate. It clamps the top bearing's inner race, the spacer sleeve M03b, and the PTFE/wheel/PTFE stack against the shaft shoulder.
3. **Electronics:** the board sits on M2.5 standoffs from the floor beside the wheel, not under the lid. The TMC2209 hangs under it and the ESP32-C3 sits on top. USB-C comes out of the +X wall.
4. **Altitude actuator:** the motor pivots at its rear in a cradle (M10a), at 85 mm along and 10 mm above the hinge. The nut trunnion is 140 mm along the seat plate, 21 mm below it. A stock **100 mm T8×2** screw covers 20–60° latitude. Resolution is 1.5–3.0″ per microstep at 16 µsteps; the page said 0.76″, but this is still far finer than needed.
5. **Azimuth actuator:** the page had the M5 screw itself pushing the lug. That needs about 33 mm of screw travel, more than an Oldham coupler can take. Now the motor spins a fixed M5 screw. A nut carrier (M13c) runs on a 4 mm guide rod and pushes the lug through a 6 mm steel ball. A coaxial spring pushes the lug back. The arm is 118 mm, giving 0.44″ per microstep.
6. **Az motor overhang:** the az motor sticks out about 34 mm past the −Y edge of the base.
7. **Threads:** tapped holes are modelled at tap-drill size and threads are not modelled. Add thread callouts in the Fusion drawings.

## Not modelled yet

- Limit switches.
- The classic ESP32 and Pi for the wedge.
- Most fasteners.
- Tolerances and fits: every press or slip fit is drawn at nominal size.
