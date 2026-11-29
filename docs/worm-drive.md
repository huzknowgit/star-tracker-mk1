# Tracker Mk1 worm drive: design and how to make it

> **Mk1 decision (22 Nov 2026): buy the worm set, make everything else.** The worm and wheel are bought as a matched m0.5 100T set (section 6). The make-it-yourself notes below (worm threading, hob G03, hobbing) are kept for reference only; their drawings are no longer produced.

The RA drive is a single-start worm turning a 100-tooth bronze wheel. This document covers:

- why the drive is sized this way;
- the full geometry;
- what limits tracking accuracy;
- how to make the worm, the wheel and the hob that cuts the wheel in a home shop.

Everything here comes from [`cad/worm_drive.py`](../cad/worm_drive.py), which builds the parts. Running it rewrites the numbers in `cad/out/worm_drive/worm_drive_report.json`.

## 1. Why this drive

| Choice | Value | Reason |
|---|---|---|
| Ratio | 100 : 1, single start | 1.01″ per microstep at 64 µsteps. The worm turns once per 862 s, slow and quiet. |
| Module | 0.5 axial | 50 mm wheel fits a 95 mm box. Teeth are still strong enough: SF 4.3 at a 0.78 Nm imbalance. |
| Diameter factor | q = 20 (Ø10 worm) | Lead angle 2.86°, below the 6.1° friction angle, so the drive **self-locks**: the camera can't back-drive it with the motor off. |
| Profile | ZA, 20° axial | Straight flanks in the axial section, so a lathe can single-point thread the worm and the hob with an ordinary 40° tool. |
| Wheel | Hobbed, throated | Line contact along the whole face rather than point contact, so it wears in instead of wearing out. |
| Backlash | 0.03 mm axial, by design | Taken up by the spring-loaded carriage. The drive only turns one way when tracking. |

## 2. Geometry (DIN 3975 / ISO 14521)

| | Worm B02 | Wheel B01 | Hob G03 |
|---|---|---|---|
| Teeth / starts | 1, right hand | 100 | 1, right hand |
| Reference dia | 10.000 | 50.000 | 10.000 |
| Tip dia | 11.000 | throat 51.000, outside 51.500 | 11.250 (= worm + 2c) |
| Root dia | 8.750 | 48.750 | 8.750 |
| Axial pitch = lead | 1.5708 (π/2) | – | 1.5708 |
| Thread / space at ref. dia | 0.770 thread | 0.800 space | 0.800 thread |
| Length / face | 16 | 6, throat R4.5 | 22 + shanks |
| Centre distance | 30.000 | | plunge to 30.000 |

- **Contact length along the worm:** 14.1 mm. The 16 mm worm covers it; DIN's minimum is 8.5 mm.
- **Worm thread over three Ø0.8 wires:** **10.940**, tolerance −0.03. The best wire size is 0.836.

**How the wheel is modelled.** The teeth in the CAD are not drawn. The script steps the hob through one worm turn in 48 positions while the blank turns 1/100 of a turn, and cuts every position from the blank. That cut is folded back onto one tooth space and patterned 100 times, which gives the true hobbing envelope.

**How the mesh is checked.** The test suite turns the worm through a full revolution with the wheel following at 1/100. It finds zero overlap at every step, with the flanks inside the designed backlash. See `test_worm_drives_wheel_without_interference`.

## 3. Loads and efficiency

The load case is a 2 kg camera with its centre of mass 40 mm off the RA axis, which gives 0.78 Nm on the wheel.

| | Value |
|---|---|
| Tangential force on the wheel = worm thrust | 31 N |
| Separating force | 11.4 N, held closed by the spring at 22 N (1.9×) |
| Efficiency (μ 0.10, greased) | 32 % |
| Motor torque needed | 0.025 Nm: **3.7× margin** on a pancake NEMA 17 at 70 % current |
| Wheel tooth bending (Lewis) | 35 MPa: **SF 4.3** on CuSn12 |
| 685 axial load | 31 N: **SF 4.5** on C0 |

The cheapest improvement is to **balance the camera**. Torque, tooth load and wear all scale with the off-axis distance.

## 4. Tracking accuracy: the error budget

The worm turns once every 862 s. Any once-per-turn error repeats with that period: this is *periodic error* (PE). A 1 µm tangential error at the wheel's Ø50 pitch circle is **8.25″** of RA. That is why the worm is where the precision has to go.

| Error source | Allowed | PE, peak |
|---|---|---|
| Worm radial runout on its bearings (TIR) | 5 µm | 7.5″ |
| Worm axial wobble at the thrust faces | 2 µm | 8.3″ |
| Pitch-line runout from threading | 5 µm | 7.5″ |
| 685 bearing axial runout | 3 µm | 12.4″ |
| **Root-sum-square** | | **≈ ±18″** (36″ peak to peak) |

At ±18″ over an 862 s period, the worst drift rate is 0.13″/s, about 8″ in 60 s. At 200 mm on a full-frame body (6.1″ per pixel) that is just over one pixel, which is where the "60–90 s subs at 200 mm" guidance comes from. Shorter lenses don't notice.

How to beat the budget, in order of payoff:

1. **The 685s:** buy ABEC-5 / P5 bearings and seat them against the counterbore shoulders with the preload collar. That is the largest single term.
2. **Thread the worm between centres** on its own shaft, then fit it to the bore. Or thread it on the shaft that runs in the bearings. Either way, the pitch line must run true to the bearing journals.
3. **Lap** worm and wheel together for an hour or more with fine compound, then clean them thoroughly. Lapping averages out tooth-to-tooth error.
4. **PEC in the firmware.** The ESP32 records a few worm periods against a guide camera or drift photos and plays back the correction. Commercial mounts get their ±5″ this way.

## 5. Making it

### Worm B02 (lathe)

1. 416 stainless (or 303 if a phone compass is used near it), Ø12 bar. Turn the tip to Ø11.00 h11, between centres if you can.
2. Single-point the thread with a **40° included** tool ground with a 0.3 mm flat (≈ 0.25m). The flanks are straight in the axial plane (ZA), so the tool sits on centre height, square to the axis.
   - **Pitch:** π/2 = 1.5708 mm.
   - **CNC lathe:** program it directly.
   - **Change gears:** use a π approximation. 22/7 is 0.04 % long, about 0.6 µm over the 14 mm contact, which is negligible.
3. Cut to depth 1.125, then take spring passes until the **measurement over three Ø0.8 wires reads 10.940 / 10.910**.
4. Bore Ø5 H7 concentric to the pitch line within 0.005, or better, part it as one piece with its shaft. Add a flat for the set screw.
5. Harden to 38–42 HRC (416 responds), then lap.

### Hob G03 (same lathe set-up)

1. O1 or silver steel. Thread it **with the same tool and set-up as the worm**, but to Ø11.25 tip and to a thread thickness 0.03 thicker: the wire reading is about 0.08 larger.
2. Turn Ø6 h6 shanks at both ends.
3. Gash 4 straight flutes with a 1.2 mm slitting saw to the root.
4. Relieve behind each cutting edge 5–8° with a file or a relieving attachment.
5. Harden, temper to about 60 HRC, and stone the cutting faces.

### Wheel blank and hobbing B01

1. **Blank:** CuSn12 (PB2) or C93200 bearing bronze. In one setup:
   - bore Ø20 H7;
   - face both sides square within 0.01;
   - turn the OD to Ø51.5;
   - cut the throat as an R4.5 groove whose centre sits 30.00 from the bore axis, at mid-face. A ball-nose or radius form tool does it.
2. **Hobbing, geared:** mount the blank on a dividing head or 4th axis on an arbor, and the hob in the spindle with its axis crossing the blank's at 90°, in the blank's mid-plane. Synchronise them 100 : 1: a CNC 4th axis can do this as a rotary-synchronised move. Start with the hob just touching the throat, run, and feed radially in steps to **a = 30.00**.
3. **Hobbing, free (the classic shop method):** put the blank on a free-spinning arbor with a light drag brake. Let the hob drive it.
   - Start by notching 100 shallow divisions with a fly-cutter or a dividing head so the hob picks up the right tooth count.
   - Then feed in to a = 30.00 over several passes.
4. **Lapping:** assemble the tracker without the clutch washers. Run the motor fast, about 300 rpm at the worm, with lapping compound for 30–60 minutes each way. Wash everything, especially the 685s and the bushing.

### Inspection

- **Worm:**
  - wires: 10.940 −0.03;
  - tip Ø11.00;
  - runout of the pitch line in its own bearings: ≤ 5 µm, read with a 1 µm indicator on a wire in the thread groove while turning the worm.
- **Wheel:** roll it against the worm on a test plate at a = 30.00 with marking blue. The contact patch should sit mid-face, about 2/3 of the face wide.
- **Assembled:**
  - turn the worm by hand: there should be no tight spots;
  - with the spring preloaded, the carriage should move freely by 0.1–0.3 mm when you push the worm out of mesh.

## 6. Buy instead of make

A bought m0.5 100T bronze wheel with its matching steel worm works with this housing unchanged, provided it has a 20 bore (or rebore it), a 6 face and a 10 worm. Measure the real set, then update these values at the top of `cad/worm_drive.py` and rerun:

- **Size:** `D1` (via `Q`), `B2`, `WHEEL_BORE`, `L1`;
- **Tooth form:** the tooth form, if it differs.

The tests will tell you if anything stops fitting. Bought sets usually have a cheaper worm with 10–20 µm runout, so expect 2–3× the PE above until it's lapped and PEC is running.
