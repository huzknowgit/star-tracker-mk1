"""
W1 manual polar wedge -- for Tracker Mk1 Lite.

Hand-adjusted version of the auto-PA wedge: same hinge, trunnion and pivot
geometry (already collision-checked), but the motors are replaced by knobs.

  Altitude: T8x2 lead screw anchored in a lower trunnion (W10a).  A knurled
            knob (W10c) carries a brass T8 flange nut and turns inside the upper
            trunnion (W10b) under the seat plate, so the knob sits at the south
            end where you stand.  ~1.5 deg per turn at latitude 40, self-locking.
  Azimuth:  push-push.  Two M6x0.75 ball-end thumbscrews in posts on the base
            (W13) squeeze a solid lug (W11d) 118 mm from the pivot.
            0.36 deg per turn; snug both to lock.

The Lite tracker sits on the seat turned 90 deg so the straw sight hangs off the
west edge, and the sight tube is raised 26 mm so your eye can reach it.

    .venv\\Scripts\\python cad\\wedge_manual.py          # build, check, export, render
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import lite  # noqa: E402
import star_tracker as st  # noqa: E402
from star_tracker import (ALU, ALU2, ANOD, BRASS, BRONZE, PTFE, STEEL, P, box, cx, cy, cz,  # noqa: E402
                          interferences, on_y, rbox, to_compound, tube_z)
from build123d import Circle, Location, Polygon, Pos, Rectangle, Sphere, export_step, extrude  # noqa: E402

# =============================================================================
# PARAMETERS
# =============================================================================
TRK_U0, TRK_Y0, TRK_ROT = 64.0, 0.0, 90.0       # tracker origin on the seat, turned 90 deg
SIGHT_DZ = 26.0                                  # sight tube + caps raised (bracket unchanged)
LUG_X = (108.0, 126.0)
LUG_HOLES = ((111.0, 0.0), (123.0, 0.0))
POST = dict(x0=110.0, x1=126.0, yin=27.0, yout=37.0)
POST_HOLES_X = (114.0, 122.0)
THUMB_Z = 42.0
THUMB_R = 2.6                                    # M6 modelled at its minor diameter
THUMB_LEN = 52.0
THUMB_PITCH = 0.75
KNOB_R = 18.0
SCREW_Z = (2.0, 140.0)                           # T8 screw, ALTMOTOR frame
LAT_RANGE = (20.0, 60.0)


# =============================================================================
# HELPERS
# =============================================================================
def knurl_z(ro, ri, n, z0, z1, x=0.0, y=0.0):
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        for da, r in ((-0.3, ro), (0.3, ro), (0.5, ri)):
            aa = a + da * 2 * math.pi / n
            pts.append((x + r * math.cos(aa), y + r * math.sin(aa)))
    return Pos(0, 0, z0) * extrude(Polygon(*pts), z1 - z0)


def tracker_to_seat(x, y):
    """TRACKER XY -> SEAT (u, Y) for the 90 deg turn."""
    return TRK_U0 - y, TRK_Y0 + x


# =============================================================================
# PARTS
# =============================================================================
def w09_seat_plate():
    h = st.SEAT_T / 2
    s = box(0, st.SEAT_U1, -st.SEAT_W / 2, st.SEAT_W / 2, -h, h) + cy(h, -st.SEAT_W / 2, st.SEAT_W / 2, 0, 0)
    s -= cy(3.0, -st.SEAT_W / 2 - 1, st.SEAT_W / 2 + 1, 0, 0)
    u, y = tracker_to_seat(st.RA_X, st.RA_Y)
    s -= cz(6.0, -h - 1, h + 1, u, y)                                     # pole sight through the shaft
    u, y = tracker_to_seat(24, 9)
    s -= cz(5.0, -h - 1, h + 1, u, y) + cz(9.0, -h - 1, 0, u, y)          # 3/8"-16 button head
    u, y = tracker_to_seat(24, -22)
    s -= cz(3.3, -h - 1, h + 1, u, y) + cz(5.5, -h - 1, -2, u, y)         # 1/4"-20
    for yy in (30.0, -30.0):
        u, y = tracker_to_seat(-34, yy)
        s -= cz(2.75, -h - 1, h + 1, u, y) + cz(4.75, -h - 1, -0.5, u, y)  # M5
    for yy in (16.0, -16.0):
        for uu in (st.NUT_D - 4, st.NUT_D + 4):
            s -= cz(2.25, -h - 1, h + 1, uu, yy) + cz(4.0, h - 4.5, h + 1, uu, yy)
    return s


def w10a_anchor():
    """Lower trunnion: clamps the end of the T8 screw, pivots in the alt cheeks."""
    b = box(-9, 9, -27.65, 27.65, 0, 14) + cy(9.0, -27.65, 27.65, 0, 0)
    b -= cy(2.5, -28.5, 28.5, 0, 0)
    b -= cz(4.0, SCREW_Z[0], 15)
    b -= cx(1.5, -10, 10, 0, 8)
    for y in (-18.0, 18.0):                                                # lightening pockets
        b -= box(-10, 10, y - 6, y + 6, 2, 15)
    return b


def t8_screw():
    s = cz(4.0, *SCREW_Z)
    s -= cx(1.5, -5, 5, 0, 8)
    return s


def w10b_knob_block():
    """Upper trunnion: pivots in the seat-plate hangers, the knob turns in it."""
    b = box(-8, 8, -12.5, 12.5, -8, 8)
    b -= cz(6.1, -9, 9)
    for sgn in (1, -1):
        b -= cy(2.5, 7.5 * sgn, 12.6 * sgn, 0, 0)
    return b


def w10c_knob():
    """Knurled knob, Ø36; a T8 brass flange nut bolts into its underside."""
    k = cz(6.0, -14.5, 8.0) + cz(9.0, 8.0, 10.5)
    k += knurl_z(KNOB_R, KNOB_R - 1.2, 40, -26.0, -14.5)
    k -= cz(4.25, -27, 11)
    k -= cz(5.15, -26.1, -14.4)
    for sgn in (1, -1):
        k -= cz(1.25, -27, -21, 8.0 * sgn, 0)
    return k


def w11_az_plate():
    sk = (Pos(26, 0) * Rectangle(132, 120)) & Circle(102)
    sk += Pos(108, 0) * Rectangle(36, 16)
    a = Pos(0, 0, st.AZ_Z0) * extrude(sk, st.AZ_T)
    a -= cz(13.0, st.AZ_Z0 - 1, st.AZ_Z1 + 1)
    for (x, y) in st.M4_AZ_HOLES:
        a -= cz(2.25, st.AZ_Z0 - 1, st.AZ_Z1 + 1, x, y) + cz(4.0, st.AZ_Z0 - 1, st.AZ_Z0 + 4.5, x, y)
    for (x, y) in LUG_HOLES:
        a -= cz(1.7, st.AZ_Z0 - 1, st.AZ_Z1 + 1, x, y) + cz(3.0, st.AZ_Z0 - 1, st.AZ_Z0 + 3.5, x, y)
    a -= rbox(-30, 10, -38, 38, st.AZ_Z0 - 1, st.AZ_Z0 + 5, 6) - cz(22, st.AZ_Z0 - 2, st.AZ_Z0 + 6)
    return a


def w11d_lug():
    g = box(LUG_X[0], LUG_X[1], -6, 6, st.AZ_Z1, 50)
    for (x, y) in LUG_HOLES:
        g -= cz(1.25, st.AZ_Z1 - 0.01, st.AZ_Z1 + 8, x, y)
    return g


def w12_base():
    b = rbox(-45, 132, -60, 60, 0, st.BASE_T, 8)
    b -= cz(7.94 / 2, -1, 10)                                            # 3/8"-16 tripod thread
    b -= cz(6.0, 11, st.BASE_T + 1)                                      # pivot stud
    for sgn in (1, -1):
        for x in POST_HOLES_X:
            b -= cz(2.25, -1, st.BASE_T + 1, x, 32 * sgn) + cz(4.0, -1, 4.5, x, 32 * sgn)
    b -= rbox(20, 90, -45, 45, -1, 8, 6)
    b -= rbox(-38, -12, -45, 45, -1, 8, 6)
    return b


def w13_post(sgn):
    y0, y1 = sorted((POST["yin"] * sgn, POST["yout"] * sgn))
    g = box(POST["x0"], POST["x1"], y0, y1, st.BASE_T, 50)
    g -= cy(2.625, y0 - 1, y1 + 1, st.AZ_ARM, THUMB_Z)                   # M6x0.75 tap drill
    for x in POST_HOLES_X:
        g -= cz(1.65, st.BASE_T - 0.01, st.BASE_T + 10, x, 32 * sgn)
    return g


def thumb_positions(az_deg):
    a = math.radians(az_deg)
    s, c = math.sin(a), math.cos(a)
    plus = (6.0 + THUMB_R + st.AZ_ARM * s) / c        # ball centre of the +Y screw
    minus = (-6.0 - THUMB_R + st.AZ_ARM * s) / c
    return plus, minus


def thumbscrew(sgn, yb):
    """Ball-end thumbscrew. sgn=+1 sits on the +Y side and points -Y."""
    s = Pos(st.AZ_ARM, yb, THUMB_Z) * Sphere(THUMB_R)
    y_end = yb + sgn * THUMB_LEN
    s += cy(THUMB_R, yb, y_end, st.AZ_ARM, THUMB_Z)
    head = knurl_z(8.0, 7.2, 24, 0, 9.0)
    s += on_y(head, y_end if sgn > 0 else y_end - 9.0, st.AZ_ARM, THUMB_Z)
    return s


# =============================================================================
# ASSEMBLY
# =============================================================================
def lite_on_wedge_parts():
    out = []
    for p in lite.lite_tracker_parts():
        if p.pid in ("L02", "L03", "L04", "L05"):
            p = P(p.pid, p.name, Pos(0, 0, SIGHT_DZ) * p.shape, p.color, p.kind, p.material, p.frame)
        out.append(p)
    return out


def wedge_parts(az: float):
    yp, ym = thumb_positions(az)
    hp = -st.SEAT_T / 2 - st.NUT_E
    return [
        # BASE
        P("W12", "Wedge base", w12_base(), ALU2, "machined", "6061-T6", "base"),
        P("M12b", "Azimuth pivot stud", st.m12b_pivot_stud(), STEEL, "machined", "steel", "base"),
        P("W13+", "Az thumbscrew post +Y", w13_post(1), ALU2, "machined", "6061-T6", "base"),
        P("W13-", "Az thumbscrew post -Y", w13_post(-1), ALU2, "machined", "6061-T6", "base"),
        P("B20", "PTFE washer 40x20.5x0.5", tube_z(20, 10.25, st.BASE_T, st.AZ_Z0), PTFE, "bought", "", "base"),
        P("B21", "Retaining washer 30 mm", tube_z(15, 2.75, st.AZ_Z1 + 0.2, st.AZ_Z1 + 2.2), STEEL, "bought", "", "base"),
        P("B22", "M5 retaining screw", cz(4.25, st.AZ_Z1 + 2.2, st.AZ_Z1 + 7.2) + cz(2.1, st.AZ_Z1 - 7.8, st.AZ_Z1 + 2.2),
          STEEL, "bought", "", "base"),
        # BASE, azimuth dependent
        P("B40+", "M6x0.75 ball-end thumbscrew +Y", thumbscrew(1, yp), ANOD, "bought", "", "azdrive"),
        P("B40-", "M6x0.75 ball-end thumbscrew -Y", thumbscrew(-1, ym), ANOD, "bought", "", "azdrive"),
        # AZ
        P("W11", "Azimuth plate", w11_az_plate(), ALU, "machined", "6061-T6", "az"),
        P("M11b+", "Hinge cheek +Y", st.m11b_hinge_cheek(1), ALU2, "machined", "6061-T6", "az"),
        P("M11b-", "Hinge cheek -Y", st.m11b_hinge_cheek(-1), ALU2, "machined", "6061-T6", "az"),
        P("M11c+", "Screw-anchor cheek +Y", st.m11c_alt_cheek(1), ALU2, "machined", "6061-T6", "az"),
        P("M11c-", "Screw-anchor cheek -Y", st.m11c_alt_cheek(-1), ALU2, "machined", "6061-T6", "az"),
        P("W11d", "Az lug (solid)", w11d_lug(), ALU2, "machined", "6061-T6", "az"),
        P("M11e", "Az pivot bushing", tube_z(13, 10, st.AZ_Z0, st.AZ_Z1), BRONZE, "machined", "SAE 841 bronze", "az"),
        P("B30", "Hinge pin 6x112", cy(3.0, -56, 56, st.PIN_X, st.PIN_Z), STEEL, "bought", "", "az"),
        P("B31", "Anchor pin +Y", cy(2.5, 21.65, 36.15, st.PIN_X + st.ALT_AX, st.PIN_Z + st.ALT_AZ), STEEL, "bought", "", "az"),
        P("B32", "Anchor pin -Y", cy(2.5, -36.15, -21.65, st.PIN_X + st.ALT_AX, st.PIN_Z + st.ALT_AZ), STEEL, "bought", "", "az"),
        # SEAT
        P("W09", "Seat plate (Lite hole pattern)", w09_seat_plate(), ALU, "machined", "6061-T6", "seat"),
        P("M09b+", "Nut hanger +Y", st.m09b_hanger(1), ALU2, "machined", "6061-T6", "seat"),
        P("M09b-", "Nut hanger -Y", st.m09b_hanger(-1), ALU2, "machined", "6061-T6", "seat"),
        P("B33", "Knob pivot pin +Y", cy(2.5, 7.5, 19.5, st.NUT_D, hp), STEEL, "bought", "", "seat"),
        P("B34", "Knob pivot pin -Y", cy(2.5, -19.5, -7.5, st.NUT_D, hp), STEEL, "bought", "", "seat"),
        # ALTMOTOR frame (lower trunnion)
        P("W10a", "Screw anchor trunnion", w10a_anchor(), ALU2, "machined", "6061-T6", "altmotor"),
        P("B37", "T8x2 lead screw (150 cut to 138)", t8_screw(), STEEL, "bought", "", "altmotor"),
        P("B41", "Anchor cross pin 3x18", cx(1.5, -9, 9, 0, 8), STEEL, "bought", "", "altmotor"),
        # NUT frame (upper trunnion + knob)
        P("W10b", "Knob trunnion block", w10b_knob_block(), ALU2, "machined", "6061-T6", "nut"),
        P("W10c", "Altitude knob", w10c_knob(), ANOD, "machined", "6061-T6", "nut"),
        P("B38", "T8 brass flange nut", Pos(0, 0, -18.0) * st.brass_nut(), BRASS, "bought", "", "nut"),
        P("B42", "E-clip 12 mm", tube_z(9.0, 6.0, -9.0, -8.2), STEEL, "bought", "", "nut"),
    ]


def frame_locations(lat, az):
    L = st.frame_locations(lat, az)
    L["tracker"] = L["seat"] * Location((TRK_U0, TRK_Y0, st.SEAT_T / 2), (0, 0, TRK_ROT))
    return L


def place(parts, lat, az):
    locs = frame_locations(lat, az)
    return [P(p.pid, p.name, locs[p.frame] * p.shape, p.color, p.kind, p.material, p.frame) for p in parts]


def numbers():
    rows = []
    for lat in (20.0, 30.0, 40.0, 50.0, 60.0):
        g, g2 = st.alt_geometry(lat), st.alt_geometry(lat + 0.01)
        ds_dth = abs(g2["s"] - g["s"]) / math.radians(0.01)
        per_turn = math.degrees(st.T8_LEAD / ds_dth)
        rows.append(dict(lat=lat, deg_per_knob_turn=round(per_turn, 2),
                         arcmin_per_10th_turn=round(per_turn * 6, 1),
                         knob_to_anchor_mm=round(g["s"] - 29.5 - 14.0, 1)))
    return dict(alt=rows, az_deg_per_turn=round(math.degrees(THUMB_PITCH / st.AZ_ARM), 3),
                az_arcmin_per_10th_turn=round(math.degrees(THUMB_PITCH / st.AZ_ARM) * 6, 1))


def eye_report(tparts, lat):
    """Where the sight's eye end ends up, relative to the wedge."""
    locs = frame_locations(lat, 0)
    eye_t = Pos(lite.SIGHT_X, lite.SIGHT_Y, lite.REAR_CAP[0] + SIGHT_DZ - 12.0)   # 12 mm behind the pinhole
    p = (locs["tracker"] * eye_t).position
    return dict(lat=lat, eye_xyz=[round(p.X, 1), round(p.Y, 1), round(p.Z, 1)],
                above_az_plate_mm=round(p.Z - st.AZ_Z1, 1))


# =============================================================================
# MAIN
# =============================================================================
def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out" / "wedge_manual"))
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    (out / "step").mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    tparts = lite_on_wedge_parts()
    wp0 = wedge_parts(0.0)
    for p in tparts + wp0:
        if p.shape.volume <= 0 or not p.shape.is_valid:
            print(f"  WARNING {p.label}: volume={p.shape.volume:.2f} valid={p.shape.is_valid}")
    print(f"built {len(tparts)} tracker + {len(wp0)} wedge parts ({time.time() - t0:.1f}s)")

    report = dict(numbers=numbers(), eye=[eye_report(tparts, la) for la in (20.0, 40.0, 60.0)], checks={})
    static = place(tparts, 40, 0) + place(wp0, 40, 0)
    report["checks"]["static"] = interferences(static, skip_frame="tracker")
    print(f"static lat 40: {len(report['checks']['static'])} hits ({time.time() - t0:.1f}s)")
    sweep = {}
    for lat in (LAT_RANGE[0], 40.0, LAT_RANGE[1]):
        for az in (-st.AZ_RANGE, 0.0, st.AZ_RANGE):
            ps = place(tparts, lat, az) + place(wedge_parts(az), lat, az)
            sweep[f"lat{lat:g}_az{az:+g}"] = hs = interferences(ps, only_cross_group=True)
            print(f"  lat {lat:>4g} az {az:+4g}: {len(hs)} hits ({time.time() - t0:.1f}s)")
    report["checks"]["sweep"] = sweep

    for p in wp0:
        if p.kind == "machined" and p.pid.startswith("W"):
            stem = p.label.replace(" ", "_").replace("(", "").replace(")", "").replace("+", "p").replace("-Y", "mY")
            export_step(p.shape, out / "step" / f"{stem}.step")
    export_step(to_compound(place(tparts, 40, 0) + place(wp0, 40, 0), "Tracker Mk1 Lite on W1 wedge, lat 40"),
                out / "step" / "ASSY_lite_on_W1_lat40.step")
    export_step(to_compound(wp0 + [], "W1 manual wedge (local frames)"), out / "step" / "W1_parts_local.step")
    (out / "report.json").write_text(json.dumps(report, indent=2, default=str))
    print(json.dumps(dict(numbers=report["numbers"], eye=report["eye"]), indent=2))
    for k, v in report["checks"].items():
        items = v if isinstance(v, list) else [h for hh in v.values() for h in hh]
        bad = [h for h in items if not h["expected"]]
        print(f"check {k}: {len(bad)} unexpected / {len(items)} total")
        for h in bad[:30]:
            print("   ", h)
    if not args.no_render:
        render(tparts, out / "renders")
    print(f"total {time.time() - t0:.1f}s")
    return 0


def render(tparts, outdir: Path):
    import render as rd
    outdir.mkdir(parents=True, exist_ok=True)
    lat = 40.0
    locs = frame_locations(lat, 0)
    ps = place(tparts, lat, 0) + place(wedge_parts(0), lat, 0)

    def w(frame, x, y, z):
        return tuple((locs[frame] * Pos(x, y, z)).position)

    ren = rd.renderer(title="Tracker Mk1 Lite on the W1 manual wedge  -  latitude 40 deg")
    rd.add_parts(ren, ps)
    rd.caption(ren, "Straw sight (raised 26 mm)", w("tracker", lite.SIGHT_X, lite.SIGHT_Y, 100), (-260, 40))
    rd.caption(ren, "Altitude knob: turns the T8 nut", w("nut", 0, -18, -20), (60, -30))
    rd.caption(ren, "Push-push azimuth thumbscrews", (st.AZ_ARM, -60, THUMB_Z + 8), (40, -70))
    rd.caption(ren, "Hinge", (st.PIN_X, -56, st.PIN_Z + 8), (-150, -40))
    rd.caption(ren, "Lower trunnion anchors the screw", w("altmotor", 0, 27.65, 10), (60, 60))
    rd.camera(ren, (0.85, -1.15, 0.55), zoom=1.2)
    rd.save([ren], outdir / "01_W1_iso_lat40.png")

    rens = []
    for i, la in enumerate((LAT_RANGE[0], 40.0, LAT_RANGE[1])):
        q = place(tparts, la, 0) + place(wedge_parts(0), la, 0)
        r = rd.renderer((i / 3, 0, (i + 1) / 3, 1), title=f"latitude {la:g} deg")
        rd.add_parts(r, q)
        rd.camera(r, (0, -1, 0), parallel=True, focal=(40, 0, 90))
        r.GetActiveCamera().SetParallelScale(150)
        rens.append(r)
    rd.save(rens, outdir / "02_W1_side_lat20_40_60.png", size=(2100, 900))

    ren = rd.renderer(title="Adjusters: altitude knob under the seat, azimuth push-push at the base")
    rd.add_parts(ren, ps, hide={p.pid for p in tparts})
    rd.caption(ren, "Ø36 knob + T8 brass nut", w("nut", 0, -18, -20), (60, 40))
    rd.caption(ren, "Knob trunnion W10b", w("nut", 0, 12.5, 0), (60, 80))
    rd.caption(ren, "Solid lug W11d", (st.AZ_ARM, 0, 50), (-200, 60))
    rd.caption(ren, "Thumbscrew posts W13", (st.AZ_ARM, 37, 50), (60, 20))
    rd.camera(ren, (1.0, -0.55, 0.6), zoom=1.55, focal=(100, 0, 60))
    rd.save([ren], outdir / "03_W1_adjusters.png")


if __name__ == "__main__":
    sys.exit(main())
