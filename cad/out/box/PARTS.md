# Tracker Mk1 box: every part

Built by `cad/box_parts.py` from `cad/star_tracker.py`. Each folder has the part's STEP, a render (alone and among its mates) and a sheet with the measured mates and clearances. `cad/tests/test_box.py` is the full check of the assembly.

| ID | Part | Kind | Material | Mates | Mates OK | Min running clearance |
|---|---|---|---|---|---|---|
| [M01](M01_Housing/README.md) | Housing | machined | 6061-T6 | 10 | yes | 2.00 mm (B08r) |
| [M02](M02_Lid/README.md) | Lid | machined | 6061-T6 | 3 | yes | 1.00 mm (M04b) |
| [M03](M03_RA_shaft/README.md) | RA shaft | machined | 416 SS or 6061 | 11 | yes | 0.71 mm (B01) |
| [M03b](M03b_Clutch_spacer_sleeve/README.md) | Clutch spacer sleeve | machined | 6061-T6 | 3 | yes | 0.50 mm (M06) |
| [M04](M04_Output_plate/README.md) | Output plate | machined | 6061-T6 | 2 | yes | - |
| [M04b](M04b_Clutch_knob/README.md) | Clutch knob | machined | 6061-T6 | 2 | yes | 1.00 mm (M02) |
| [M05](M05_Worm_carriage/README.md) | Worm carriage | machined | 6061-T6 | 5 | yes | 0.70 mm (M07a) |
| [M06](M06_Clutch_bushing/README.md) | Clutch bushing | machined | SAE 841 bronze | 4 | yes | 0.50 mm (M03b) |
| [M07a](M07a_Oldham_hub__worm_side/README.md) | Oldham hub, worm side | machined | 6061-T6 | 3 | yes | 0.70 mm (M05) |
| [M07b](M07b_Oldham_disc/README.md) | Oldham disc | machined | Delrin | 2 | yes | 0.20 mm (B03) |
| [M07c](M07c_Oldham_hub__motor_side/README.md) | Oldham hub, motor side | machined | 6061-T6 | 2 | yes | 2.00 mm (M07a) |
| [B01](B01_Worm_wheel_m0_5_100T/README.md) | Worm wheel m0.5 100T | bought | - | 3 | yes | 0.50 mm (M03b) |
| [B02](B02_Worm_m0_5_single_start/README.md) | Worm m0.5 single start | bought | - | 3 | yes | 6.50 mm (M05) |
| [B03](B03_Worm_shaft_5_mm/README.md) | Worm shaft 5 mm | bought | - | 8 | yes | 0.20 mm (M07b) |
| [B04](B04_6002_2RS_bearing__bottom/README.md) | 6002-2RS bearing (bottom) | bought | - | 4 | yes | - |
| [B05](B05_6002_2RS_bearing__top/README.md) | 6002-2RS bearing (top) | bought | - | 4 | yes | 1.00 mm (M04b) |
| [B06](B06_685_2RS_bearing__left/README.md) | 685-2RS bearing (left) | bought | - | 4 | yes | 3.49 mm (B01) |
| [B07](B07_685_2RS_bearing__right/README.md) | 685-2RS bearing (right) | bought | - | 4 | yes | 0.70 mm (M07a) |
| [B08r](B08r_NEMA_17_shaft/README.md) | NEMA 17 shaft | bought | - | 2 | yes | 0.70 mm (M07b) |
| [B08s](B08s_Pancake_NEMA_17_stator/README.md) | Pancake NEMA 17 stator | bought | - | 2 | yes | - |
| [B09](B09_Clutch_friction_washer__below_wheel/README.md) | Clutch friction washer (below wheel) | bought | - | 3 | yes | 7.21 mm (M01) |
| [B10](B10_Clutch_friction_washer__above_wheel/README.md) | Clutch friction washer (above wheel) | bought | - | 4 | yes | 13.12 mm (M01) |
| [B11](B11_Thrust_washer_15x19x1/README.md) | Thrust washer 15x19x1 | bought | - | 3 | yes | 6.50 mm (M02) |
| [B12](B12_M14x1_slotted_preload_nut/README.md) | M14x1 slotted preload nut | bought | - | 2 | yes | 3.00 mm (M01) |
| [B13](B13_Pivot_shoulder_screw_M3__4x6_shoulder/README.md) | Pivot shoulder screw M3, 4x6 shoulder | bought | - | 2 | yes | - |
| [B14](B14_Mesh_preload_spring_0_6x3_4__15_free/README.md) | Mesh preload spring 0.6x3.4, 15 free | bought | - | 3 | yes | - |
| [B15](B15_M5_preload_set_screw/README.md) | M5 preload set screw | bought | - | 2 | yes | - |
| [B16](B16_Drive_pins_3x20_5__2/README.md) | Drive pins 3x20.5 (2) | bought | - | 2 | yes | - |
| [B17](B17_Worm_spacer__left_5x7/README.md) | Worm spacer, left 5x7 | bought | - | 3 | yes | 0.75 mm (M05) |
| [B18](B18_Worm_spacer__right_5x7/README.md) | Worm spacer, right 5x7 | bought | - | 3 | yes | 0.75 mm (M05) |
| [B19](B19_Shaft_collar_5_mm__stepped_face/README.md) | Shaft collar 5 mm, stepped face | bought | - | 2 | yes | 0.71 mm (M05) |
| [B20](B20_Shim_washer_5x7x0_7/README.md) | Shim washer 5x7x0.7 | bought | - | 3 | yes | 2.00 mm (M05) |
| [B21](B21_Internal_circlip_DIN_472_32/README.md) | Internal circlip DIN 472-32 | bought | - | 2 | yes | 4.10 mm (M03) |
| [B60](B60_Lid_dowel_pins_3x10_m6__2/README.md) | Lid dowel pins 3x10 m6 (2) | bought | - | 2 | yes | 25.04 mm (B05) |
| [E01](E01_Perfboard/README.md) | Perfboard | electronics | - | 4 | yes | 2.83 mm (B01) |
| [E02](E02_ESP32_C3_SuperMini/README.md) | ESP32-C3 SuperMini | electronics | - | 1 | yes | - |
| [E03](E03_TMC2209_module__under_board/README.md) | TMC2209 module (under board) | electronics | - | 1 | yes | - |
| [E04](E04_USB_C_5_V_breakout/README.md) | USB-C 5 V breakout | electronics | - | 1 | yes | - |
| [E05](E05_M2_5_standoffs_x4/README.md) | M2.5 standoffs x4 | electronics | - | 2 | yes | - |
