# M01 Housing

Housing. Carries the bottom RA bearing, the worm carriage on its pivot, the motor on the +X wall, the electronics, and the tripod/wedge threads in the floor.

| | |
|---|---|
| Kind | machined |
| Material | 6061-T6 |
| Envelope | 95.0 x 85.0 x 48.0 mm |
| Mass | 409.4 g |
| Motion group | `ground`: the RA output, the wheel, the carriage and the worm turn inside it |
| Smallest running clearance | 2.00 mm to B08r NEMA 17 shaft |

## Make / buy

6061-T6 block 100 x 90 x 50. Pocket from the top, bore the 6002 seat and cut the circlip groove in one setup so the RA axis is square to the floor; flip for the floor threads.

## Fits and features

- 6002 seat 32 K7 (bottom bearing is the locating bearing)
- Circlip groove 33.7 x 1.3 for DIN 472-32, top of groove = bearing top
- Pivot: M3 tap 6 deep for the shoulder screw
- Motor face: 22.5 x 2.2 spigot pocket, 4 x M3 clearance on a 31 square
- Tripod: 3/8"-16 and 1/4"-20 in the floor, tapped direct 9 deep (no room for a Helicoil)
- Lid dowels G1/G2: 3 x 10 m6 pressed 6 deep, 4 proud. Cavity R4 x 38 deep: Ø6 end mill, 40 reach

## Mates (measured on the CAD)

| With | Kind | Gap mm | Overlap mm3 | OK |
|---|---|---|---|---|
| B04 6002-2RS bearing (bottom) | contact | 0.0 | 0 | yes |
| B21 Internal circlip DIN 472-32 | contact | 0.0 | 0 | yes |
| M02 Lid | contact | 0.0 | 0 | yes |
| B60 Lid dowel pins 3x10 m6 (2) | contact | 0.0 | 0 | yes |
| M05 Worm carriage | contact | 0.0 | 0 | yes |
| B13 Pivot shoulder screw M3, 4x6 shoulder | contact | 0.0 | 0 | yes |
| B15 M5 preload set screw | contact | 0.0 | 0 | yes |
| B14 Mesh preload spring 0.6x3.4, 15 free | running | 0.1 | 0 | yes |
| B08s Pancake NEMA 17 stator | contact | 0.0 | 0 | yes |
| E05 M2.5 standoffs x4 | contact | 0.0 | 0 | yes |

![M01](M01.png)
