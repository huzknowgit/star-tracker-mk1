# Making the Tracker Mk1 box parts (M01–M07c)

This covers the 11 machined parts of the box, on a **Tormach PCNC 440** mill and a **Tormach 8L** lathe. You program them in Fusion's **Manufacture** workspace from the CAM-ready models in [`cad/out/cam/`](../cad/out/cam), simulate them there, and post G-code with the Tormach PathPilot posts.

Fusion can only simulate toolpaths it made itself. It can't load G-code from outside. So the check is: simulate in Fusion, then backplot the posted file in PathPilot and run an air cut.

## 1. The files

Run `.venv\Scripts\python cad\cam_models.py` to rebuild these. The tests are in `cad\tests\test_cam_models.py`.

| File | What |
|---|---|
| `M01_Housing.step` … `M07c_Oldham_hub_motor_side.step` | One part per file, in its machining frame (below) |
| `Tracker_Mk1_CAM_all.step` | All 11 parts in a row, one component each, for a single Fusion document |
| `cam_models.json` | The fit sizes used, stock, machine and envelope of each part |

**Frames.** The prismatic parts (M01, M02, M05) have their origin at the drawing's datum corner (lower left of the TOP view) and Z0 on the bottom face. That's the same datum as the hole tables on the drawings. The turned parts have the turning axis on Z through the origin, with Z0 on the part's bottom end, so pick the Z axis as the spindle axis in a turning setup.

### How the CAM models differ from the design models

The design models in `cad/out/box/` are drawn at nominal size. The CAM models are drawn the way you cut them, so a toolpath cut to the model lands in the middle of the tolerance band.

| Part | Feature | Design | CAM model | Why |
|---|---|---|---|---|
| M01 | 6002 seat | 32 K7 | **31.9945** | mid of +0.007/−0.018 |
| M01, M02 | Dowel holes | 3 | **3.005** | drill 2.9, ream 3 H7 |
| M02 | 6002 seat | 32 H7 | **32.0125** | mid of +0.025/0 |
| M03 | Bottom journal | 15 k5 | **15.005** | |
| M03 | Top journal | 15 g6 | **14.9885** | |
| M03 | Spigot | 12 h7 | **11.991** | |
| M03 | M14x1 thread zone | Ø14 | **Ø13.88**, plus a **1 × Ø12.6 relief** at the shoulder | 6g major diameter; the thread needs somewhere to stop |
| M03 | M15x1 thread zone (z 57.5–65) | Ø15 | **Ø14.88** | 6g major diameter |
| M03 | Sight bore ends | plain | **60° centre chamfers** | to run the shaft on a live centre |
| M04 | Spigot counterbore | 12 H7 | **12.009** | |
| M03 + M04 | Cross pin hole | 3 | **3.005** | drilled and reamed through both together |
| M04b | M15x1 internal | Ø15 | **Ø14.03 bore** | 6H minor diameter, then tap or single-point |
| M04b | Grip | 36 V flutes | **18 round flutes, R2 on a 42 PCD** | a Ø4 end mill cuts them; V flutes need a form tool |
| M05 | 685 counterbores | 11 K6 | **10.9965** | |
| M05 | Pivot bore | 4 H7 | **4.006** | drill 3.9, ream |
| M06 | OD | 20 | **20.0285** (p6) | press fit in the wheel. **Measure the wheel bore first**: OD = bore + 0.02–0.035 |
| M06 | ID | 15 H7 | **15.009** | the bore closes when you press it in, so ream to size after pressing |
| M07a/c | Bore | 5 H7 | **5.006** | drill 4.8, ream |
| M07a/c | Slot | 3.0 +0.02/0 | **3.010** | |

Four changes alter the design slightly. The tests check that they're the only ones.

- **M03 thread relief.** It leaves the preload nut 4 mm of thread (4 turns), which is plenty for a light preload.
- **M03 centre chamfers.**
- **M04b round flutes.** The knob stays inside Ø40, so it keeps its 1 mm clearance to the lid.
- **M15x1 thread zone.** It starts 0.5 mm above the lid boss, so the thread runout sits under the washer, not the bearing.

**M07a and M07c are the same part.** They have the same slot and the same set screw, 1.9 mm from the plain face and at 90° to the slot. Make two from one program.

## 2. In Fusion

1. **Open the model.** Use File › Open › Open from my computer › `Tracker_Mk1_CAM_all.step`, or open one part file at a time. Each part comes in as its own component. Switch to **Manufacture**.
2. **Setup per operation (OP).** In each setup:
   - **Machine:** search "Tormach" in the machine library and pick the PCNC 440 or the 8L.
   - **Model:** only the part's body.
   - **Stock:** as in the part sections below.
   - **WCS:** as listed for each OP.
   - For turning, pick the part's Z axis as the spindle axis and set the tool post to **front** (QCTP).
3. **Tools.** Build a small library from the lists in section 4, with the tool numbers you use in PathPilot's tool table.
4. **Simulate every setup before posting.** Select the setup, then Actions › **Simulate**:
   - Turn on **Stock** and set the colour mode to **Comparison**. Red means the tool cut into the part (a gouge). Blue means material is left on the part. Only the features you plan to finish by hand should be blue: taps, reamed holes and threads made with a die.
   - Turn on **Stop on collision** and run the whole setup. Any holder or shank hit stops the simulation and is listed. On M01 this matters most: the cavity is 38 deep, and the holder and collet nut have to fit inside it.
   - Use **Simulate with machine** with the Tormach machine model to see travel-limit warnings. The 440's travels are 10 × 6.25 × 10 in.
   - In the operation list, every operation should be generated: no red X and no "empty toolpath" warnings.
5. **Post.** Use NC Program › post with **Tormach PathPilot** for the 440 (it's in your local post folder as `tormach.cps`). For the 8L, use **Tormach 8L turning (PathPilot)** from the Fusion post library (search "Tormach"). Use one program number per OP, for example `1011` for M01 OP1. Output in mm (G21).

### Before you cut, in PathPilot

1. **Load the .nc file and look at the toolpath display.** Check that the path sits on the part where you expect, with no rapid moves through the vise. Also check that the program's X/Y/Z range is inside the travels.
2. **Check the tool table.** Tool numbers and lengths have to match what Fusion posted. On the 8L, each tool's X/Z offset has to be touched off and the tool orientation set.
3. **Air cut.** Raise G54 Z by +25 mm. Run the program at 50 % feed override, single-block through the first moves of each tool. Then put Z back.
4. **First part:** stop after the roughing passes, measure, and set wear offsets before the finishing passes. Do the same on every fit.

## 3. Cut list

| Part | Qty | Material | Stock | Machine |
|---|---|---|---|---|
| M01 Housing | 1 | 6061-T6 | block 100 × 90 × 50 | 440 |
| M02 Lid | 1 | 6061-T6 | plate 100 × 90 × 14 | 440 |
| M03 RA shaft | 1 | 6061-T6 (or 416 / 303 SS) | Ø22 (7/8") bar × 100 | 8L, 440 for the cross hole |
| M03b Spacer sleeve | 1 | 6061-T6 | Ø22 bar × 30 (or 20 OD tube) | 8L |
| M04 Output plate | 1 | 6061-T6 | Ø55 bar × 20 | 8L (3-jaw chuck), 440 |
| M04b Clutch knob | 1 | 6061-T6 | Ø45 bar × 15 | 8L (3-jaw chuck), 440 |
| M05 Worm carriage | 1 | 6061-T6 | block 75 × 20 × 30 | 440 |
| M06 Clutch bushing | 1 | SAE 841 bronze | bought 15 × 20 bush (cut to length) or Ø25 bar | 8L |
| M07a/c Oldham hub | 2 | 6061-T6 | Ø1/2" bar × 30 (both hubs) | 8L, 440 |
| M07b Oldham disc | 1 | Delrin | Ø1/2" rod × 20 | 8L, 440 |

**Order:**

1. M03 and M04 on the lathe, then drill and ream their cross hole together.
2. M03b, M04b, M06 (only after the wheel has arrived and you've measured its bore), M07.
3. M01, then M02 (it uses M01's dowel positions), then M05.

## 4. Tools and starting feeds

These are starting values for 6061 on a light machine. Scale them on your first part.

### PCNC 440 (10,000 rpm max, TTS holders)

| T | Tool | rpm | Feed mm/min | Cut |
|---|---|---|---|---|
| 1 | Ø10 3-fl carbide end mill, aluminium | 7500 | 900 (0.04/tooth) | adaptive: 0.8 load, 12 stepdown; finish 0.15 stock at 700 |
| 2 | Ø6 3-fl carbide, **40 reach** (necked) | 10000 | 600 | adaptive 0.4 load, 8 stepdown; finish at 500 |
| 3 | Ø3 2-fl carbide | 10000 | 250 | 1.5 stepdown |
| 4 | Ø2 2-fl carbide | 10000 | 160 | 0.5 stepdown |
| 5 | Ø4 2-fl carbide, centre cutting | 8000 | 150 plunge | M04b flutes, flat-bottom holes |
| 6 | Ø6 90° spot drill | 3000 | 150 | 0.5 deep spots |
| 7 | Ø6 90° chamfer mill | 8000 | 600 | 0.3 deburr chamfers |
| 8 | Slot mill (keyseat) Ø25 × 1.0 wide | 2500 | 100 | circlip groove in two Z passes |
| – | Drills Ø2.05, 2.5, 2.9, 3.4, 3.9, 4.2, 4.8, 5.1, 7.94 (5/16), 8.5 | 1500–3000 | 0.05–0.1 mm/rev, peck 1–1.5 × D | |
| – | Reamers Ø3 H7, Ø4 H7 | 1000 | 120 | |
| – | Taps M2.5, M3, M5, 1/4"-20, 3/8"-16 | by hand | | Use the spindle as a guide, or a tapping head if you have one |

### 8L lathe (5C spindle, 350–5000 rpm in high range, QCTP)

| T | Tool | Speed | Feed |
|---|---|---|---|
| 1 | RH turning, CCGT/DCGT polished aluminium insert, R0.2 | G96 200 m/min, max 3000 rpm | rough 1.0 DOC × 0.15 mm/rev; finish 0.2 × 0.07 |
| 2 | Parting blade 2 mm | 800 rpm | 0.04 mm/rev |
| 3 | Centre drill / Ø6 spot | 1500 rpm | 0.05 mm/rev |
| 4 | Drills Ø4.8, Ø8.0, Ø12 (on centre, or from the tailstock by hand) | 1000–1500 rpm | 0.08 mm/rev, peck 1 × D |
| 5 | Small boring bar (min bore 8) | 1500 rpm | 0.5 DOC × 0.08 mm/rev |
| 6 | 60° external threading, 1.0 pitch | 400 rpm | 0.61 total depth, about 8 passes, last 2 spring passes |
| 7 | 1.0 mm grooving tool (or a parting blade ground to 1.0) | 800 rpm | 0.03 mm/rev |
| 8 | Reamer Ø5 H7 | 300 rpm | 0.1 mm/rev |

For other materials:

- **416 SS:** about 100 m/min, 0.1 mm/rev, threading at 300 rpm.
- **SAE 841 bronze:** sharp tools, dry or oil only, 0.05–0.1 mm/rev. Coolant fills the pores.
- **Delrin:** sharp tools, 2000 rpm, no coolant.

## 5. Part by part

### M01 Housing: PCNC 440, 4 setups

**Stock** is 100 × 90 × 50. Grip across the 90 side in the vise.

**OP1, top side up** (WCS: datum corner, Z0 = model Z48 top; stock box +2.5/+2.5/+1 top):

1. Face the top to Z48 (T1).
2. Rough the cavity with 2D adaptive to Z10 (T1). Then use rest adaptive with T2 for the R4 corners, and finish the walls and floor with T2.
   - The ER collet nut (Ø35) has to drop into the cavity, so check it in Simulate.
3. The boss top at Z19.5 is left by the adaptive pass. Finish it with a 2D contour of the Ø40 (T2).
4. Bore the 6002 seat:
   - Rough with a helical bore to Ø31.6 (T1), down to Z8.
   - Finish to **31.9945** with T2 circular passes, or a boring head if you have one. Measure with a bore gauge or the bearing itself: it should push in with a light press.
   - The Ø28 below it goes through the floor. Put the parallels clear of it.
5. Cut the circlip groove Ø33.7 × 1.3, Z17–18.3, with a circular op and T8. Make two Z steps of 0.65. Check the ring snaps in.
6. Profile the outside, R5 corners, from Z48 down to Z10 with T1 (finish pass). The last 10 mm is done in OP2.
7. Top-face holes:
   - Spot all (T6).
   - **A1–A5:** drill 2.5 × 12, tap M3 × 10.
   - **G1/G2:** drill 2.9 to 7.5, ream 3 H7 to 6.5.
8. Floor holes, reached through the cavity:
   - **D1–D4:** drill 2.05 × 5 from the floor, tap M2.5.
   - **E1 (pivot):** drill 2.5 × 6, tap M3.
9. Chamfer the top edges (T7).

**OP2, flip, bottom up** (WCS: same datum corner, Z0 = bottom face). Grip on the finished 85 sides, with the top rim on parallels.

1. Face to **48.00** overall.
2. Finish the outside profile from Z0 to Z10, blending into the OP1 wall.
3. Floor taps.
   - **Watch out:** the floor is 10 thick and these holes are 9 deep, so a pointed drill breaks into the cavity.
   - **B1 3/8"-16 and B2 1/4"-20:**
     1. Drill 7.94 / 5.1 to 6.5 deep (the drill tip then reaches about 8.9).
     2. Mill the hole flat-bottomed to 9 with T2 or T5, using a circular or bore op.
     3. Tap with a bottoming tap to about 8.5.
   - **C1/C2 M5:** drill 4.2 to 7.5, then use a bottoming tap.
4. Chamfer the bottom edges.

**OP3, +X face up (motor face).** Stand the part on its −X end and grip across the 85. It sticks out 95 above the jaws, so check the Z stack fits. Use an angle plate if it doesn't.

1. Spigot pocket Ø22.5 × 2.2 (T2, circular).
2. Ø9 through the wall (T2, helical).
3. 4 × Ø3.4 through on a 31 square.
4. USB-C slot 9 × 3.4 through, with a 2D contour (T3).
5. Chamfer.

**OP4, −Y face up.** The M5 preload set-screw hole, at X 15.5 and Z 13 from the datum corner: spot, drill 4.2 through the 6 wall, tap M5. You can also do it on a drill press with the part on its side.

**Inspect:**

- The seat is square to the floor (0.02).
- The bearing presses in with a light press.
- The circlip seats.
- The dowels press in 4 proud.
- A lid screw threads into every A hole.

### M02 Lid: PCNC 440, 2 setups

**Stock** is 100 × 90 × 14.

**OP1, bottom face up** (WCS: datum corner, Z0 = the lid's bottom face, 0.5 below the top of the stock). Grip 3 mm of the stock on the boss side.

1. Face the bottom flat.
2. Spot and drill:
   - 5 × Ø3.4 through;
   - 2 × dowel holes: drill 2.9 through, ream 3 H7 through;
   - 4 control holes (Ø6.2, Ø7, Ø7, Ø3);
   - Ø28 rough through (T1 helical).
3. Profile the 95 × 85 R5 outline 8.5 deep (T1), so the boss side stays in the jaws.

**OP2, flip** (WCS: probe the centre of dowel hole G1 for X/Y, Z0 = bottom face). Grip on the finished 85 sides, with the lid flat on parallels.

1. Adaptive the waste away around the Ø42 boss down to Z8. Then face the boss top to Z12, so overall height is **12.00**.
2. Bore the top 6002 seat to **32.0125**, Z2.7 → Z12, with a helical rough and T2 circular finish.
   - It's located from the dowel holes, so it lines up with the housing seat.
   - The bearing should slide in by hand: the top bearing floats.
3. Counterbore the 5 screw holes, Ø6.0 × 3.2 deep (T2 circular).
4. Chamfer.

**Inspect:**

- Fit the lid onto the housing dowels. A shaft through both 6002s should turn freely.

### M03 RA shaft: 8L, 2 setups; then the cross hole on the 440

**Stock** is Ø22 bar in a 7/8" 5C collet, about 78 out.

**OP1, everything except the M14 end.** The spigot end faces the tailstock. Z0 in Fusion = the spigot end face (model Z71).

1. Face. Centre drill.
2. Drill Ø8 to about 74 deep. Peck it and clear chips often; this is a 9 × D hole. Use a long-series drill in the tailstock if a tool-post drill can't reach.
3. Cut the 60° centre chamfer at the spigot end. Bring up a 60° live centre into it.
4. Rough and finish the profile (T1):
   - spigot **11.991** for 6;
   - M15 zone **14.88** for 7.5;
   - journal **14.9885** to the shoulder;
   - shoulder Ø19;
   - journal **15.005** from the shoulder down past the part-off (model Z0–14). The M14 end is turned from this in OP2.
5. Single-point **M15x1** over model Z57.5–65, cutting toward the chuck. The thread runs out into the journal.
6. Chamfer 0.5 × 45° at each step.
7. **Pull the tailstock back,** then part off 0.5 long.

**OP2, flip.** Grip the Ø19 shoulder in a 19 mm collet, with its face at the collet face, so about 14.5 is out. Only the 8.5 long shoulder is gripped, so take light cuts. Z0 = the parted end.

1. Face to **71.00** overall.
2. Cut the 60° centre chamfer.
3. Turn the M14 zone to **13.88** for 4.
4. Cut the relief groove 1 wide × Ø12.6 at the shoulder (T7).
5. Chamfer the end 0.5 × 45°.
6. Single-point **M14x1** toward the chuck, ending in the relief.
7. Check with the preload nut.

**Cross hole:** done with M04 (below).

**Inspect:**

- k5 and g6 journals with a micrometer.
- Runout of both journals between centres: under 0.01.
- The knob and the nut thread on.

### M03b Clutch spacer sleeve: 8L

**Stock** is Ø22 bar in a collet.

1. Face, drill Ø12, bore to Ø15.2.
2. Turn the OD to Ø20 for 21.
3. Chamfer, then part at 18.8.
4. Flip into a 20 mm collet and face to **18.50**.

Both end faces have to be parallel (0.01), because they carry the clutch force.

### M04 Output plate: 8L (3-jaw), then the cross hole on the 440

**Stock** is Ø55 bar in the 3-jaw chuck.

**OP1, spigot side out.** Z0 = model Z0 face.

1. Face. Drill 5/16" (7.94) through.
2. Bore the counterbore to **12.009** × 5 deep. Check it on M03's spigot: it should be a light push fit.
3. Turn the OD to Ø50, as far as the jaws allow.
4. Chamfer, then part off (or saw) at 12.5.

**OP2, flip.** Grip the Ø50 in soft jaws.

1. Face to **12.00**.
2. Turn the edge relief: an R24.2 to R25 annulus, 0.8 deep.
3. Chamfer. Tap 3/8"-16 through by hand, using the tailstock as a guide.

**OP3 (440), cross hole through plate and shaft together:**

1. Push M04 onto M03's spigot, line up the 3/8" hole with the sight bore, and mark both parts.
2. Hold the plate on edge in a V-block, with the shaft axis horizontal and the plate face square to the vise.
3. Find the centre (Z0 = top of the rim, X/Y on the plate centre line, 2.5 from the plate's spigot face).
4. Spot, drill **Ø2.9 right through** both parts (50 long: use a long-series drill and peck), then ream **3 H7** from each side.

**Inspect:**

- Both 3 × 20.5 pins press in flush with the rim.
- The pins stop 0.1 short of the Ø8 sight bore: look down the bore.

### M04b Clutch knob: 8L (3-jaw), then flutes on the 440

**Stock** is Ø45 bar.

1. Face, drill Ø12, bore to **14.03** through.
2. Turn to Ø40, chamfer, part at 7.5.
3. Flip, face to **7.00**, chamfer.
4. Thread **M15x1**: use a fine-pitch tap through by hand, square from the tailstock, or single-point with an internal bar. It should run down M03's thread by hand.

**Flutes (440):**

1. Turn a scrap M15x1 stub mandrel with a shoulder under Ø36, so the flutes (R19–R23) cut clear of it. Hold it upright in a 5C collet block and screw the knob down against the shoulder.
2. WCS = the knob centre, Z0 = the knob's top.
3. Plunge-mill the 18 flutes with T5 (Ø4) on a 42 PCD, 20° apart, through the 7 thickness. Use a drill-type op with a 2 mm peck.
4. Deburr. Anodise.

### M05 Worm carriage: PCNC 440, 4 setups

**Stock** is 75 × 20 × 30. Model frame: origin at the −X −Y bottom corner. The worm axis is along X at Y8 Z19.

**OP1, base down.** Stock bottom is at model Z−2. Grip 4 mm on the 20 sides, so the jaws reach model Z2.

1. Face the top 0.5 off to Z27.5.
2. Profile the outline 72.5 × 16 down to Z3, just above the jaws.
3. Adaptive out the material between and outside the two uprights, down to Z6.
   - The uprights are X9–15 and X57.3–63.3, and Y0.5–15.5.
   - Leave the 0.5 ledge along the base.
4. Pivot hole at X68.5 Y8: drill 3.9 through, ream **4 H7**. The shoulder screw has to slide in with no shake: at most 0.02.

**OP2, flip.** Grip on the finished uprights' 15 faces. Face the bottom to **27.50** overall, and finish the outline profile from Z0 to Z3.

**OP3, standing on the −X end.** Grip across the 16, with X vertical. Indicate the line-bore position: Y8, Z19 from the corner.

1. Drill Ø8.5 through **both** uprights in one pass.
2. Counterbore the top upright to **10.9965** × 5 deep (T2 circular). Leave a 1.0 shoulder.

**OP4, flip end for end.** Indicate on the Ø8.5 bore, not the outside, then counterbore the other upright the same way.

**OP5, −Y face up.** Spring pocket Ø5 × 4 deep at X5 Z3 (T5, circular to Ø5).

**Inspect:**

- Both 685s press in against their shoulders.
- A 5 mm shaft turns freely through both bearings with no bind.

### M06 Clutch bushing: 8L

Buy SAE 841 15 × 20 bushes if you can, and part them to length. Machining sintered bronze closes its pores.

1. Measure the worm wheel's bore. Turn or check the OD = **bore + 0.02 to 0.035** (the model uses 20.0285).
2. Face both ends to **6.00**.
3. Press it into the wheel. Then **ream or bore the ID to 15.009 in the wheel**, held on the teeth, so it runs true to them.
4. Oil it.

**Check:** the wheel spins freely on M03's g6 journal with no rock.

### M07a / M07c Oldham hubs (×2, same part): 8L, then the 440

**Stock** is Ø1/2" bar in a 1/2" collet. Make both hubs from one bar.

1. Face. Centre drill, drill 4.8, ream **5 H7**, 12 deep.
2. Turn to Ø12 for 12.
3. Part at 5.3. Do it again for the second hub.
4. Face each hub to **5.00**.

**On the 440:** hold the hub in a 12 mm collet in a square 5C collet block, with the slot face up.

1. Slot **3.010** wide × 1.2 deep across the face. Use a 2D contour with T4 (Ø2) so the width is set by the wear offset. Check it with the disc's tongue.
2. Turn the block 90° so the hub axis is horizontal and the slot runs across. Spot, drill 2.5 radially at **1.9 from the plain face**, at 90° to the slot. Tap M3.

### M07b Oldham disc: 8L, then the 440

**Stock** is Ø1/2" Delrin rod.

1. Turn to Ø12, then part at 3.8.
2. Face to **3.60**.

**On the 440:** collet block, as for the hubs.

1. Face 1: pocket away both sides of a tongue **2.97** wide (3.0 −0.02/−0.04) × 1.0 tall across the diameter. Use T3 adaptive and finish with T4.
2. Flip the part and turn it 90°. Cut the same tongue on face 2, at 90° to the first.
3. Check the fit in each hub slot: it should slide with 0.02–0.06 play and no rock.

## 6. Things to watch

- **Floor taps in M01.** The floor is 10 thick and the holes are 9 deep. Flat-bottom them (OP2 step 3) or you break into the cavity.
- **Circlip groove in M01.** You need a slot mill (keyseat cutter) that fits inside the Ø32 bore. Fusion's tool must be a "slot mill" type for the circular op.
- **Reach.** M01's cavity is 38 deep. Use T2 with 40 reach, and check holder clearance in Simulate.
- **M03 runout.** Turn both journals in OP1, between the collet and a live centre. Only the M14 end is turned after flipping.
- **Ream the cross hole through M03 and M04 together.** Drilling them separately won't line up.
- **Ream M06 after pressing.**
