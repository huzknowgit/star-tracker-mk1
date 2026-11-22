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
2. **Clutch:** the knob is a ring nut on M15×1 between the lid and the output plate. It clamps the top bearing's inner race, the spacer sleeve M03b, and the friction-washer/wheel/friction-washer stack against the shaft shoulder. The washers are vulcanised fibre, not PTFE: PTFE slipped under a badly balanced 2 kg load (see the box tests below).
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

## Box tests (`cad/tests/test_box.py`)

```powershell
.venv\Scripts\python -m pytest cad	ests -v      # 33 checks, ~2.5 min
.venv\Scripts\python cadox_checks.py           # load/torque/stress numbers + mass
.venv\Scripts\python cadox_parts.py            # every part separately -> cad/out/box/
```

The suite works on the real solids. Every part belongs to a motion group: ground, RA output, wheel, carriage, worm rotor, Oldham disc, motor rotor and spring. The suite checks:

- **Solids:** every part is a single valid solid, and no two parts overlap. The worm/wheel mesh is the one exception, about 9 mm³ of placeholder teeth.
- **Mates:** 60 declared mates really touch, or sit in a running fit of up to 0.15 mm.
- **Clearances:** parts that move relative to each other keep at least 0.2 mm apart.
- **Motion sweeps:** the RA output and wheel turn through 180° plus fine steps (the parts repeat every 180° or less), and the worm spins. The carriage swings the worm 0.6 mm out of mesh and 0.3 mm in, with nothing hit.
- **Retention:** each sub-assembly is nudged 0.1 mm each way along its axis to show something stops it. The RA cartridge, worm rotor, carriage and wheel are all held both ways. The top bearing floats.
- **Features:**
  - The 8 mm sight line is clear through the whole stack.
  - There is at least 1 mm of wall round every blind hole.
  - There is room under the lid for the switches.
  - The USB-C port lines up with its cut-out, and the lid and motor screw holes line up.
- **Loads:** a 2 kg payload, 40 mm off-axis and 90 mm out along the axis. Each is checked against its target margin:

  | Check | Result | Target |
  |---|---|---|
  | Worm self-locks | 2.9° lead vs 6.1° friction angle | self-locking |
  | Motor torque | 3.7× | ≥ 2× |
  | Wheel teeth | SF 4.3 | ≥ 2 |
  | RA bearings, static | SF 39 | ≥ 5 |
  | Shaft spigot | SF 18 | ≥ 3 |
  | Drive pins | SF 37 | ≥ 3 |
  | 685 axial | SF 4.5 | ≥ 2 |
  | Clutch | 2.1× the payload torque at a light 1 Nm grip | ≥ 1.5× |
  | Mesh spring | 1.9× the separating force | ≥ 1.5× |

### What the first run found, and the fixes

| Found | Fix |
|---|---|
| The cross pin through the output plate blocked the 8 mm sight bore. | Two 3 × 20.5 pins pressed flush with the rim, stopping 0.1 mm short of the bore. |
| Nothing stopped the RA cartridge lifting out of the box; both outer rings sat on ledges facing down. | A DIN 472-32 circlip over the bottom 6002, now the locating bearing; the boss is raised to 19.5. The top 6002 floats, with 0.3 mm free under its outer ring. |
| The worm had no axial location: the 685s sat in a plain through-bore with gaps to the worm. | Counterbores from outside against 1 mm shoulders. Spacers B17/B18 fill the gaps to the worm, a stepped collar B19 and shim B20 close the ends, and the whole stack is preloaded. |
| The carriage could lift off its pivot pin. | An M3 shoulder screw, 4 × 6 shoulder, with its head 0.05 mm clear. |
| The pivot was at the far end, so the Oldham had to take 1.5 mm of offset when the worm moved 0.6 mm. | The pivot moved to the motor end (x = 31.5): 0.03 mm at the Oldham. The spring moved to the free end. |
| PTFE clutch washers slipped at 0.65 Nm against 0.78 Nm needed. | Vulcanised fibre washers: 1.6–3.3 Nm. |
| The 0.5 mm spring gave 1.2× the separating force. | 0.6 wire, 15 free, fitted at 12.5: 1.9×. |

### Fusion

`fusion/TrackerBoxCheck/` is a Fusion script. Run it from Shift+S, or put the small launcher in `%APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts`. In a new Assembly design it:

1. imports `ASSY_tracker_mk1.step`;
2. runs Fusion's own interference analysis, static and at six RA angles;
3. adds as-built revolute joints for the RA output and the worm, then plays 36° of RA against 10 worm turns.

The result goes to `fusion/out/fusion_report.json`. Fusion agrees independently:

- 37 parts.
- The only overlap is the worm/wheel placeholder mesh, 9.354 mm³, the same figure build123d gives.
- Zero interferences across the sweep.
- The same total volume, 339.9 cm³.

Fusion's 2.67 kg mass is that volume at steel density, because material assignment didn't apply. The 1.13 kg from `box_checks.py` uses real densities.

## Shop drawings (`cad/drawings.py`)

```powershell
.venv\Scripts\python cad\drawings.py          # all machined box parts -> cad/out/drawings/
.venv\Scripts\python cad\drawings.py M05      # one part
```

Each sheet is A3, third-angle projection, with ISO 2768-mK general tolerances. It is drawn from the same solids as the STEP files:

- hidden-line projections and hatched sections cut from the real geometry, with centre marks on every hole;
- dimensions read from the model's parameters;
- hole tables measured from a datum corner, for M01, M02 and M05;
- fits, thread callouts and machining notes from the part sheets in `cad/out/box/`.

`Tracker_Mk1_box_drawings.pdf` holds all 11 sheets. Bought parts and the electronics have no drawings.
