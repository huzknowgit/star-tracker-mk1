"""
Phone cradle for Tracker Mk1 / Lite -- turns a phone into an electronic polar scope.

The cradle screws onto the output plate's 3/8"-16 thread in place of the camera
ball head, so the phone turns with the RA axis.  The phone lies screen-down on
two jaw ledges with its rear camera looking roughly along the RA axis.  Because
the phone rotates *about* the axis (loosen the clutch, turn, shoot), the
alignment tool finds the axis from the photos itself: the cradle needs no
precise alignment.

    .venv\\Scripts\\python cad\\phone_mount.py

Parts (TRACKER frame, RA axis at (RA_X, RA_Y), output plate top at z = 81):
  P01  stem: Ø44 foot + Ø20 post, 3/8"-16 stud into the output plate
  P02  bar with the fixed jaw (ledge + lip)
  P03  sliding jaw, locked with an M4 thumbscrew through a slot (phones 64-84 mm)
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import lite  # noqa: E402
import star_tracker as st  # noqa: E402
import wedge_manual as wm  # noqa: E402
from star_tracker import ALU2, ANOD, P, STEEL, bb_overlap, box, cz, to_compound  # noqa: E402
from build123d import Color, Location, Pos, export_step  # noqa: E402

AX, AY = st.RA_X, st.RA_Y
Z0 = st.PLATE_Z1                     # output plate top (81)
FOOT_T, STEM_H = 8.0, 41.0
BAR_Z0 = Z0 + FOOT_T + STEM_H        # 124
BAR_T = 10.0
BAR_Z1 = BAR_Z0 + BAR_T              # 134
LEDGE_Z = BAR_Z1 + 4.0               # phone screen rests here (138)
JAW_TOP = LEDGE_Z + 12.0             # 150
PHONE = (75.0, 160.0, 9.0)           # width, length, thickness (reference phone)
JAW_T = 12.0
BAR_X = (-49.5, 60.0)                # relative to the axis
SLOT_X = (32.0, 53.0)

PHONE_BLK = Color(0.06, 0.065, 0.075)
GLASS = Color(0.05, 0.07, 0.12)


def p01_stem():
    s = cz(22.0, Z0, Z0 + FOOT_T, AX, AY) + cz(10.0, Z0 + FOOT_T - 0.01, BAR_Z0, AX, AY)
    s -= cz(7.94 / 2, Z0 - 1, Z0 + 10, AX, AY)               # 3/8"-16 tapped, stud below
    s -= cz(2.5, BAR_Z0 - 12, BAR_Z0 + 1, AX, AY)             # M6 tap for the bar
    for a in range(0, 360, 30):                               # grip flats on the foot
        r = math.radians(a)
        s -= box(AX + 21.2 * math.cos(r) - 1.2, AX + 21.2 * math.cos(r) + 1.2,
                 AY + 21.2 * math.sin(r) - 1.2, AY + 21.2 * math.sin(r) + 1.2, Z0 - 1, Z0 + FOOT_T + 1)
    return s


def jaw_profile(inner_x, sgn, z_bottom):
    """Jaw block whose inner face is at inner_x; sgn=-1 for the left jaw, +1 for the right."""
    x0, x1 = sorted((inner_x, inner_x + sgn * JAW_T))
    j = box(x0, x1, AY - 12, AY + 12, z_bottom, JAW_TOP)
    l0, l1 = sorted((inner_x, inner_x - sgn * 3.0))               # 3 mm ledge the phone edge sits on
    j += box(l0, l1, AY - 12, AY + 12, BAR_Z1, LEDGE_Z)
    return j


def p02_bar():
    b = box(AX + BAR_X[0], AX + BAR_X[1], AY - 12, AY + 12, BAR_Z0, BAR_Z1)
    b += jaw_profile(AX - PHONE[0] / 2, -1, BAR_Z0)
    b -= box(AX + SLOT_X[0], AX + SLOT_X[1], AY - 2.25, AY + 2.25, BAR_Z0 - 1, BAR_Z1 + 1)   # jaw slot
    b -= cz(3.25, BAR_Z0 - 1, BAR_Z1 + 1, AX, AY) + cz(5.5, BAR_Z1 - 6, BAR_Z1 + 1, AX, AY)  # M6 SHCS
    return b


def p03_sliding_jaw(width=PHONE[0]):
    inner = AX + width / 2
    j = jaw_profile(inner, +1, BAR_Z1)
    j -= cz(1.65, BAR_Z1 - 0.01, BAR_Z1 + 8, inner + JAW_T / 2, AY)                       # M4 tap
    return j


def thumbscrew_m4(width=PHONE[0]):
    x = AX + width / 2 + JAW_T / 2
    return cz(1.65, BAR_Z0 - 1, BAR_Z1 + 6, x, AY) + cz(6.0, BAR_Z0 - 6, BAR_Z0 - 1, x, AY)


def phone_ref():
    w, l, t = PHONE
    ph = box(AX - w / 2, AX + w / 2, AY - l / 2, AY + l / 2, LEDGE_Z, LEDGE_Z + t)
    cam_x, cam_y = AX - w / 2 + 18, AY + l / 2 - 20
    bump = box(cam_x - 13, cam_x + 13, cam_y - 13, cam_y + 13, LEDGE_Z + t, LEDGE_Z + t + 1.6)
    return ph, bump + cz(5.0, LEDGE_Z + t + 1.6, LEDGE_Z + t + 2.4, cam_x, cam_y)


def cradle_parts():
    ph, lens = phone_ref()
    return [
        P("P01", "Phone cradle stem", p01_stem(), ALU2, "machined", "6061-T6", "ra"),
        P("P02", "Phone cradle bar + fixed jaw", p02_bar(), ANOD, "machined", "6061-T6", "ra"),
        P("P03", "Phone cradle sliding jaw", p03_sliding_jaw(), ANOD, "machined", "6061-T6", "ra"),
        P("B50", "3/8\"-16 x 16 stud", cz(7.94 / 2, Z0 - 8, Z0 + 8, AX, AY), STEEL, "bought", "", "ra"),
        P("B51", "M4 thumbscrew", thumbscrew_m4(), STEEL, "bought", "", "ra"),
        P("B52", "M6 x 16 SHCS", cz(2.5, BAR_Z0 - 10, BAR_Z1 - 6, AX, AY) + cz(5.0, BAR_Z1 - 6, BAR_Z1, AX, AY),
          STEEL, "bought", "", "ra"),
        P("R10", "Phone (reference, 75 x 160 x 9)", ph, PHONE_BLK, "ref", "", "ra"),
        P("R11", "Phone camera bump (reference)", lens, GLASS, "ref", "", "ra"),
    ]


def rotate_ra(parts, deg):
    loc = Location((AX, AY, 0)) * Location((0, 0, 0), (0, 0, deg)) * Location((-AX, -AY, 0))
    return [P(p.pid, p.name, loc * p.shape, p.color, p.kind, p.material, p.frame) for p in parts]


def cross_hits(A, B, tol=0.5):
    """Interference between every part in A and every part in B (bbox prefilter)."""
    hits, bbB = [], [b.shape.bounding_box() for b in B]
    for a in A:
        ba = a.shape.bounding_box()
        for b, bb in zip(B, bbB):
            if bb_overlap(ba, bb):
                v = (a.shape & b.shape).volume
                if v > tol:
                    hits.append(dict(a=a.label, b=b.label, volume_mm3=round(v, 2)))
    return hits


def main():
    out = Path(__file__).parent / "out" / "phone_mount"
    (out / "step").mkdir(parents=True, exist_ok=True)
    cradle = cradle_parts()
    for p in cradle:
        if p.shape.volume <= 0 or not p.shape.is_valid:
            print("WARNING", p.label, p.shape.volume, p.shape.is_valid)
    report = {}
    # the cradle turns with RA; check it against the fixed tracker, both sight heights
    for name, raise_dz in (("ball_head", 0.0), ("w1_raised_sight", wm.SIGHT_DZ)):
        fixed = []
        for p in lite.lite_tracker_parts():
            if p.pid in st_RA_PIDS:
                continue
            shp = Pos(0, 0, raise_dz) * p.shape if p.pid in ("L02", "L03", "L04", "L05") else p.shape
            fixed.append(P(p.pid, p.name, shp, p.color, p.kind, p.material, "tracker"))
        hits = []
        for deg in range(0, 360, 30):
            hits += [dict(h, ra_deg=deg) for h in cross_hits(rotate_ra(cradle, deg), fixed)]
        report[name] = hits
        print(f"{name}: {len(hits)} hits over 12 RA angles")
    # on the W1 wedge at latitude 40 (world frame), against the wedge too
    locs = wm.frame_locations(40, 0)
    w_parts = wm.place(wm.lite_on_wedge_parts(), 40, 0) + wm.place(wm.wedge_parts(0), 40, 0)
    c_world = [P(p.pid, p.name, locs["tracker"] * p.shape, p.color, p.kind, p.material, "seat") for p in cradle]
    hs = cross_hits(c_world, [p for p in w_parts if p.pid not in st_RA_PIDS])
    report["w1_lat40"] = hs
    print(f"on W1 at lat 40: {len(hs)} hits")
    for p in cradle:
        if p.kind == "machined":
            export_step(p.shape, out / "step" / f"{p.label.replace(' ', '_').replace('+', 'plus')}.step")
    export_step(to_compound(wm.place(wm.lite_on_wedge_parts(), 40, 0) + wm.place(wm.wedge_parts(0), 40, 0) + c_world,
                            "Mk1 Lite on W1 with phone cradle, lat 40"), out / "step" / "ASSY_W1_phone_lat40.step")
    report["phone_fov_note"] = "phone main camera ~69 x 52 deg: Polaris + Kochab (16 deg apart) both in frame"
    (out / "report.json").write_text(json.dumps(report, indent=2, default=str))
    render(cradle, out / "renders")


st_RA_PIDS = {"M03", "M03b", "M04", "M04b", "B11", "B12", "B16"}
CRADLE_IDS = {"P01", "P02", "P03", "B50", "B51", "B52", "R10", "R11"}


def render(cradle, outdir):
    import render as rd
    outdir.mkdir(parents=True, exist_ok=True)
    tparts = wm.lite_on_wedge_parts()
    locs = wm.frame_locations(40, 0)
    ps = wm.place(tparts, 40, 0) + wm.place(wm.wedge_parts(0), 40, 0)
    cw = [P(p.pid, p.name, locs["tracker"] * p.shape, p.color, p.kind, p.material, "seat") for p in cradle]

    def w(x, y, z):
        return tuple((locs["tracker"] * Pos(x, y, z)).position)

    ren = rd.renderer(title="Phone cradle on the output plate  -  the phone turns with the RA axis")
    rd.add_parts(ren, ps + cw)
    rd.caption(ren, "Phone, rear camera looking up the axis", w(AX - 20, AY + 60, LEDGE_Z + 11), (-330, 40))
    rd.caption(ren, "Sliding jaw + M4 thumbscrew", w(AX + PHONE[0] / 2 + 6, AY, JAW_TOP), (60, 40))
    rd.caption(ren, "Stem screws onto the 3/8\" output", w(AX + 10, AY, Z0 + 20), (60, -20))
    rd.caption(ren, "Straw stays for a quick look", w(lite.SIGHT_X, lite.SIGHT_Y, 110), (-260, -30))
    rd.camera(ren, (0.75, -1.2, 0.7), zoom=1.15)
    rd.save([ren], outdir / "01_phone_cradle_W1.png")

    ren = rd.renderer(title="Phone cradle (P01 stem, P02 bar + fixed jaw, P03 sliding jaw)")
    rd.add_parts(ren, [p for p in tparts if p.pid in ("M04", "M04b", "M02", "M01L", "L01", "L02", "L03", "L04")] + cradle)
    rd.camera(ren, (0.9, -1.1, 0.8), zoom=1.3, focal=(AX, AY, 110))
    rd.save([ren], outdir / "02_cradle_closeup.png")


if __name__ == "__main__":
    main()
