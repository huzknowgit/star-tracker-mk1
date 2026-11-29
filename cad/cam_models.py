"""
Tracker Mk1 box: CAM-ready models of the machined parts M01-M07c.

Import these into Fusion and program them in the Manufacture workspace. They differ from
the design models in cad/out/box/ in four ways:

1. Fits are modelled at the middle of their tolerance (e.g. the 32 K7 seat is 31.9945),
   so a toolpath cut to the model lands mid-band. Every change is listed in FITS.
2. Threads are modelled the way you cut them: external threads at the turned major
   diameter (6g), internal threads at the bored minor diameter (6H), tapped holes at
   the tap-drill size.
3. A few features were changed so a 3-axis mill and a 2-axis lathe can make them:
   a thread relief at the M14x1 shoulder of M03, 60 deg centre chamfers on M03's sight
   bore, and round flutes (cut with a 4 mm end mill) on the M04b knob instead of V flutes.
4. Each part sits in its own machining frame (see FRAMES), not in the assembly.

Run:  .venv\\Scripts\\python cad\\cam_models.py
Writes cad/out/cam/<ID>_<name>.step, Tracker_Mk1_CAM_all.step and cam_models.json.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from build123d import Align, Compound, Cone, Pos, Rot, export_step  # noqa: E402

import star_tracker as st  # noqa: E402

OUT = HERE / "out" / "cam"

# --- fits at mid-tolerance (diameters, mm) -----------------------------------
FITS = {
    "seat_32K7": 32.0 + (0.007 - 0.018) / 2,     # M01 bottom 6002 seat   31.9945
    "seat_32H7": 32.0 + 0.025 / 2,               # M02 top 6002 seat      32.0125
    "dowel_3H7": 3.0 + 0.010 / 2,                # M01/M02 dowel holes     3.005 (drill 2.9, ream 3 H7)
    "journal_15k5": 15.0 + (0.009 + 0.001) / 2,  # M03 bottom journal     15.005
    "journal_15g6": 15.0 - (0.006 + 0.017) / 2,  # M03 top journal        14.9885
    "spigot_12h7": 12.0 - 0.018 / 2,             # M03 spigot             11.991
    "cbore_12H7": 12.0 + 0.018 / 2,              # M04 counterbore        12.009
    "pin_3H7": 3.0 + 0.010 / 2,                  # M04/M03 cross pin hole  3.005 (ream through both)
    "m14x1_major": 13.88,                        # 6g major 13.794-13.974
    "m15x1_major": 14.88,                        # 6g major 14.794-14.974
    "m15x1_minor": 14.03,                        # 6H minor 13.917-14.153 (M04b bore)
    "cbore_11K6": 11.0 + (0.002 - 0.009) / 2,    # M05 685 counterbores   10.9965
    "pivot_4H7": 4.0 + 0.012 / 2,                # M05 pivot               4.006 (drill 3.9, ream)
    "bush_od_p6": 20.0 + (0.022 + 0.035) / 2,    # M06 OD, press in wheel 20.0285 (check the wheel bore)
    "bush_id_15H7": 15.0 + 0.018 / 2,            # M06 ID                 15.009 (ream after pressing)
    "hub_5H7": 5.0 + 0.012 / 2,                  # M07a/c bore             5.006
    "slot_3": 3.0 + 0.02 / 2,                    # M07a/c slot             3.010
}
R = {k: v / 2 for k, v in FITS.items()}

RA_X, RA_Y = st.RA_X, st.RA_Y
cz, cx, cy, box, rbox, tube_z = st.cz, st.cx, st.cy, st.box, st.rbox, st.tube_z


def cone_z(r0, r1, z0, z1, x=0.0, y=0.0):
    """Truncated cone along +Z from radius r0 at z0 to r1 at z1 (for chamfers)."""
    return Pos(x, y, z0) * Cone(r0, r1, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


# =============================================================================
# PARTS, built in the TRACKER frame with the changes above
# =============================================================================
def m01():
    HX, HY, HZ, W = st.HX, st.HY, st.HZ, st.WALL
    h = rbox(-HX / 2, HX / 2, -HY / 2, HY / 2, 0, HZ, st.R_OUT)
    h -= rbox(-HX / 2 + W, HX / 2 - W, -HY / 2 + W, HY / 2 - W, st.FLOOR, HZ + 1, st.R_IN)
    h += cz(st.BOSS_R, st.FLOOR - 0.01, st.BOSS_Z1, RA_X, RA_Y)
    h -= cz(R["seat_32K7"], st.BOT_SEAT_Z0, st.BOSS_Z1 + 1, RA_X, RA_Y)
    h -= cz(st.CIRCLIP_R1, st.BOSS_TOP, st.BOSS_TOP + st.CIRCLIP_GROOVE, RA_X, RA_Y)
    h -= cz(14.0, -1, st.BOT_SEAT_Z0 + 0.01, RA_X, RA_Y)
    h -= cz(1.25, st.PIVOT_TAP_Z0, st.FLOOR + 1, st.PIVOT_X, st.WORM_Y)
    xw = HX / 2
    h -= cx(11.25, xw - 2.2, xw + 1, st.WORM_Y, st.WORM_Z)
    h -= cx(4.5, xw - W - 1, xw + 1, st.WORM_Y, st.WORM_Z)
    for dy in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            h -= cx(1.7, xw - W - 1, xw + 1, st.WORM_Y + dy, st.WORM_Z + dz)
    h -= cy(2.1, -HY / 2 - 1, -HY / 2 + W + 1, st.SPRING_X, st.SPRING_Z)
    h -= box(xw - W - 1, xw + 1, st.USB_Y - 2.8, st.USB_Y + 2.8, st.USB_Z - 1.7, st.USB_Z + 1.7)
    h -= cx(1.7, xw - W - 1, xw + 1, st.USB_Y - 2.8, st.USB_Z) + cx(1.7, xw - W - 1, xw + 1, st.USB_Y + 2.8, st.USB_Z)
    for (x, y) in st.LID_SCREWS:
        h -= cz(1.25, HZ - 10, HZ + 1, x, y)
    for (x, y) in st.LID_DOWELS:
        h -= cz(R["dowel_3H7"], HZ - st.DOWEL_DEPTH, HZ + 1, x, y)
    h -= cz(7.94 / 2, -1, 9, 24, 9)
    h -= cz(5.1 / 2, -1, 9, 24, -22)
    for y in (30.0, -30.0):
        h -= cz(4.2 / 2, -1, 8, -34, y)
    for (x, y) in st.BOARD_STANDOFFS:
        h -= cz(1.05, st.FLOOR - 5, st.FLOOR + 1, x, y)
    return h


def m02():
    HX, HY = st.HX, st.HY
    l = rbox(-HX / 2, HX / 2, -HY / 2, HY / 2, st.LID_Z0, st.LID_Z1, st.R_OUT)
    l += cz(21.0, st.LID_Z1 - 0.01, st.LID_BOSS_Z1, RA_X, RA_Y)
    l -= cz(R["seat_32H7"], st.TOP_BRG_Z0 - st.TOP_FLOAT, st.LID_BOSS_Z1 + 1, RA_X, RA_Y)
    l -= cz(14.0, st.LID_Z0 - 1, st.TOP_BRG_Z0 - st.TOP_FLOAT + 0.01, RA_X, RA_Y)
    for (x, y) in st.LID_SCREWS:
        l -= cz(1.7, st.LID_Z0 - 1, st.LID_Z1 + 1, x, y)
        l -= cz(3.0, st.LID_Z1 - 3.2, st.LID_Z1 + 1, x, y)
    for (x, y) in st.LID_DOWELS:
        l -= cz(R["dowel_3H7"], st.LID_Z0 - 1, st.LID_Z1 + 1, x, y)
    for (x, y, r) in st.LID_CONTROLS:
        l -= cz(r, st.LID_Z0 - 1, st.LID_Z1 + 1, x, y)
    return l


M14_RELIEF = (st.BOT_SEAT_Z0 - 1.0, st.BOT_SEAT_Z0, 12.6 / 2)   # 1 wide x Ø12.6 at the shoulder
M15_THREAD_Z0 = st.LID_BOSS_Z1 + 0.5                            # thread zone 60.5..68


def m03():
    x, y = RA_X, RA_Y
    s = cz(R["m14x1_major"], st.NUT_Z0, st.BOT_SEAT_Z0, x, y)
    s += cz(R["journal_15k5"], st.BOT_SEAT_Z0, st.BOSS_TOP, x, y)
    s += cz(9.5, st.BOSS_TOP, st.SHOULDER_Z1, x, y)
    s += cz(R["journal_15g6"], st.SHOULDER_Z1, M15_THREAD_Z0, x, y)
    s += cz(R["m15x1_major"], M15_THREAD_Z0, st.KNOB_Z1, x, y)
    s += cz(R["spigot_12h7"], st.KNOB_Z1, st.SPIGOT_Z1, x, y)
    z0, z1, rr = M14_RELIEF
    s -= tube_z(8.0, rr, z0, z1, x, y)
    s -= cz(4.0, st.NUT_Z0 - 1, st.SPIGOT_Z1 + 1, x, y)
    # 60 deg centre chamfers (1 mm radial) so the shaft can run between live centres
    h = 1.0 / math.tan(math.radians(30))
    s -= cone_z(5.0, 4.0, st.NUT_Z0, st.NUT_Z0 + h, x, y)
    s -= cone_z(4.0, 5.0, st.SPIGOT_Z1 - h, st.SPIGOT_Z1, x, y)
    s -= cy(R["pin_3H7"], y - 10, y + 10, x, st.CROSS_PIN_Z)
    return s


def m03b():
    return tube_z(10.0, 7.6, st.SPACER_Z0, st.TOP_BRG_Z0, RA_X, RA_Y)


def m04():
    x, y = RA_X, RA_Y
    p = cz(25.0, st.PLATE_Z0, st.PLATE_Z1, x, y)
    p -= cz(R["cbore_12H7"], st.PLATE_Z0 - 1, st.SPIGOT_Z1, x, y)
    p -= cz(7.94 / 2, st.PLATE_Z0 - 1, st.PLATE_Z1 + 1, x, y)
    p -= cy(R["pin_3H7"], y - 26, y + 26, x, st.CROSS_PIN_Z)
    p -= tube_z(30, 24.2, st.PLATE_Z1 - 0.8, st.PLATE_Z1 + 1, x, y)
    return p


KNOB_FLUTES, KNOB_FLUTE_R, KNOB_FLUTE_PCR = 18, 2.0, 21.0      # Ø4 end mill, 1 mm deep


def m04b():
    k = cz(20.0, st.KNOB_Z0, st.KNOB_Z1, RA_X, RA_Y)
    for i in range(KNOB_FLUTES):
        a = 2 * math.pi * i / KNOB_FLUTES
        k -= cz(KNOB_FLUTE_R, st.KNOB_Z0 - 1, st.KNOB_Z1 + 1,
                RA_X + KNOB_FLUTE_PCR * math.cos(a), RA_Y + KNOB_FLUTE_PCR * math.sin(a))
    k -= cz(R["m15x1_minor"], st.KNOB_Z0 - 1, st.KNOB_Z1 + 1, RA_X, RA_Y)
    return k


def m05():
    c = box(st.CAR_X0, st.CAR_X1, st.CAR_Y0, st.CAR_Y1, st.FLOOR, st.CAR_BASE_Z1)
    for (u0, u1) in st.UPRIGHTS:
        c += box(u0, u1, -28.5, -13.5, st.CAR_BASE_Z1 - 0.01, st.UPRIGHT_Z1)
    c -= cx(st.BRG_SHOULDER_R, -40, 30, st.WORM_Y, st.WORM_Z)
    c -= cx(R["cbore_11K6"], st.BRG_X[0][0] - 1, st.BRG_X[0][1], st.WORM_Y, st.WORM_Z)
    c -= cx(R["cbore_11K6"], st.BRG_X[1][0], st.BRG_X[1][1] + 1, st.WORM_Y, st.WORM_Z)
    c -= cz(R["pivot_4H7"], st.FLOOR - 1, st.CAR_BASE_Z1 + 1, st.PIVOT_X, st.WORM_Y)
    c -= cy(2.5, st.CAR_Y0 - 1, st.CAR_Y0 + 4, st.SPRING_X, st.SPRING_Z)
    return c


def m06():
    return tube_z(R["bush_od_p6"], R["bush_id_15H7"], st.WHEEL_Z0, st.WHEEL_Z1, RA_X, RA_Y)


def m07():
    y, z, r = st.WORM_Y, st.WORM_Z, 6.0
    x0 = st.OLD_X0
    sw, tw = R["slot_3"], st.OLD_TONGUE_W / 2
    hub1 = cx(r, x0, x0 + 5, y, z) - cx(R["hub_5H7"], x0 - 1, x0 + 6, y, z)
    hub1 -= box(x0 + 3.8, x0 + 5.1, y - 7, y + 7, z - sw, z + sw)
    hub1 -= cz(1.25, z, z + r + 1, x0 + 1.9, y)
    a, b = x0 + 5.2, x0 + 6.8
    disc = cx(r, a, b, y, z)
    disc += box(a - 1.0, a, y - 7, y + 7, z - tw, z + tw) & cx(r, a - 1.0, a, y, z)
    disc += box(b, b + 1.0, y - tw, y + tw, z - 7, z + 7) & cx(r, b, b + 1.0, y, z)
    h0 = b + 0.2
    hub2 = cx(r, h0, h0 + 5, y, z) - cx(R["hub_5H7"], h0 - 1, h0 + 6, y, z)
    hub2 -= box(h0 - 0.1, h0 + 1.2, y - sw, y + sw, z - 7, z + 7)
    hub2 -= cy(1.25, y, y + r + 1, h0 + 3.1, z)
    return hub1, disc, hub2


# =============================================================================
# MACHINING FRAMES
# =============================================================================
# Prismatic parts: origin at the drawing datum corner (lower-left of the TOP view),
# Z0 on the bottom face, Z up = the side you machine first.
# Turned parts: the turning axis is Z through the origin, Z0 on the bottom face of the
# part as it sits in the assembly, the part grows along +Z.
def _to_frame(shape, mode, pivot=None):
    bb = shape.bounding_box()
    if mode == "corner":
        return Pos(-bb.min.X, -bb.min.Y, -bb.min.Z) * shape
    if mode == "axis_z":
        return Pos(-RA_X, -RA_Y, -bb.min.Z) * shape
    if mode == "axis_x":   # Oldham parts: worm axis along X -> Z
        s = Pos(0, -st.WORM_Y, -st.WORM_Z) * shape
        s = Rot(0, -90, 0) * s          # +X -> +Z
        b = s.bounding_box()
        return Pos(0, 0, -b.min.Z) * s
    raise ValueError(mode)


def parts():
    hub1, disc, hub2 = m07()
    return [
        # id, name, machine, material, stock, shape, frame
        ("M01", "Housing", "PCNC 440", "6061-T6", "block 100 x 90 x 50", m01(), "corner"),
        ("M02", "Lid", "PCNC 440", "6061-T6", "plate 100 x 90 x 14", m02(), "corner"),
        ("M03", "RA shaft", "8L lathe (+ 440 for the cross hole)", "6061-T6 (or 416/303 SS)",
         "round bar Ø22 (7/8\") x 100", m03(), "axis_z"),
        ("M03b", "Clutch spacer sleeve", "8L lathe", "6061-T6", "round bar Ø22 x 30 (or 20 OD tube)", m03b(), "axis_z"),
        ("M04", "Output plate", "8L lathe (+ 440 for the cross hole)", "6061-T6", "round bar Ø55 x 20", m04(), "axis_z"),
        ("M04b", "Clutch knob", "8L lathe + 440 for the flutes", "6061-T6", "round bar Ø45 x 15", m04b(), "axis_z"),
        ("M05", "Worm carriage", "PCNC 440", "6061-T6", "block 75 x 20 x 30", m05(), "corner"),
        ("M06", "Clutch bushing", "8L lathe", "SAE 841 bronze", "bronze bar Ø25 or 20 x 15 sleeve stock", m06(), "axis_z"),
        ("M07a", "Oldham hub, worm side", "8L lathe + 440 for slot and set screw", "6061-T6", "round bar Ø1/2\" (12.7)", hub1, "axis_x"),
        ("M07b", "Oldham disc", "8L lathe + 440 for the tongues", "Delrin (acetal)", "Delrin rod Ø1/2\" (12.7)", disc, "axis_x"),
        ("M07c", "Oldham hub, motor side", "8L lathe + 440 for slot and set screw", "6061-T6", "round bar Ø1/2\" (12.7)", hub2, "axis_x"),
    ]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report, laid, xoff = [], [], 0.0
    for pid, name, machine, mat, stock, shape, frame in parts():
        s = _to_frame(shape, frame)
        s = s.solid() if hasattr(s, "solids") and len(s.solids()) == 1 else s
        s.label = f"{pid} {name}"
        fn = f"{pid}_{name.replace(',', '').replace(' ', '_')}.step"
        export_step(s, OUT / fn)
        bb = s.bounding_box()
        report.append({"id": pid, "name": name, "machine": machine, "material": mat, "stock": stock,
                       "file": fn, "frame": frame, "solids": len(s.solids()), "valid": s.is_valid,
                       "volume_mm3": round(s.volume, 1),
                       "bbox": [round(v, 3) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)]})
        # all parts in a row along X, 20 mm apart, for one Fusion document
        c = Pos(xoff - bb.min.X, -bb.min.Y, 0) * s
        c.label = s.label
        laid.append(c)
        xoff += bb.size.X + 20.0
        print(f"{pid:5s} {name:24s} {frame:7s} solids {len(s.solids())} valid {s.is_valid} "
              f"size {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f}")
    allc = Compound(children=laid, label="Tracker Mk1 CAM parts")
    export_step(allc, OUT / "Tracker_Mk1_CAM_all.step")
    (OUT / "cam_models.json").write_text(json.dumps({"fits_mm": FITS, "parts": report}, indent=1))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
