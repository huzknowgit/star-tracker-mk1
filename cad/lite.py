"""
Tracker Mk1 Lite -- the Mk1 rotating part on your ball head, with a straw polar sight.

No wedge, no alignment motors.  A brass tube held parallel to the RA axis in a
small bracket on the -X wall is the polar finder: rear cap with a pinhole for
the eye, front cap with a fishing-line crosshair.  Field of view ~3 deg, upright
(there are no lenses), alignment good to roughly 0.2-0.3 deg.

    .venv\\Scripts\\python cad\\lite.py          # build, check, export, render (~1 min)

Frames: TRACKER as in star_tracker.py.  WORLD: tripod top = origin, +Z up,
-X north.  BALL: ball-head ball centre, +Z along the stem (= RA axis).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import star_tracker as st  # noqa: E402
from star_tracker import (ALU, ALU2, ANOD, BRASS, DELRIN, P, STEEL, box, cx, cy, cz,  # noqa: E402
                          interferences, to_compound, tube_z)
from build123d import Color, Cone, Location, Pos, Rot, export_step, export_stl  # noqa: E402

# =============================================================================
# PARAMETERS
# =============================================================================
SIGHT_X = -st.HX / 2 - 9.0          # tube axis, TRACKER frame (-56.5)
SIGHT_Y = st.RA_Y                    # same Y as the RA axis (9)
TUBE_OD, TUBE_WALL = 8.0, 0.5        # K&S-style brass tube, or a stiff straw in a sleeve
TUBE_Z0, TUBE_Z1 = -28.0, 92.0       # 120 mm tube
BRK = dict(x0=SIGHT_X - 5.0, x1=-st.HX / 2, y0=SIGHT_Y - 12.0, y1=SIGHT_Y + 12.0, z0=4.0, z1=44.0)
BRK_SCREWS = ((SIGHT_Y - 9.0, 14.0), (SIGHT_Y + 9.0, 34.0))   # (y, z) M3 into the -X wall
SET_SCREW_Z = 14.0                   # nylon-tip M3 from the +Y face
CAP_OD = 12.0
REAR_CAP = (-31.0, -21.0)            # pinhole plate z -31..-28, tube end at -28
FRONT_CAP = (85.0, 94.0)             # tube end at 92, reticle plate 92..94
PINHOLE_D = 1.5
APERTURE_D = 6.5
WIRE = 0.25                          # crosshair line (fishing line / nylon thread)

EYE_Z = REAR_CAP[0] + 1.5            # pinhole mid-plate
RETICLE_Z = FRONT_CAP[1] - 0.2
BASELINE = RETICLE_Z - EYE_Z
FIELD_HALF_DEG = math.degrees(math.atan(APERTURE_D / 2 / BASELINE))

# ball head (reference placeholder, sized like a mid ball head)
BH_BASE = (24.0, 0.0, 55.0)          # radius, z0, z1 (WORLD, sits on the tripod)
BH_BALL_Z, BH_BALL_R = 62.0, 16.0
BH_STEM = (7.0, 0.0, 28.0)           # BALL frame
BH_PLATFORM = (25.0, 28.0, 38.0)     # BALL frame; tracker bottom sits at z = 38
MOUNT_XY = (24.0, 9.0)               # tracker's 3/8"-16 hole
MOUNT_ROT = 90.0                     # tracker turned so the sight faces west

SITE_LAT = 40.0
SIDEREAL = 2 * math.pi / 86164.1

MILKY = Color(0.92, 0.92, 0.9)
NYLON = Color(0.95, 0.2, 0.15)
RUBBER = Color(0.12, 0.12, 0.13)


# =============================================================================
# PARTS
# =============================================================================
def m01l_housing():
    """Mk1 housing plus two M3 taps on the -X wall for the sight bracket."""
    h = st.m01_housing()
    for (y, z) in BRK_SCREWS:
        h -= cx(1.25, -st.HX / 2 - 1, -st.HX / 2 + 5.0, y, z)
    return h


def l01_bracket():
    b = BRK
    g = box(b["x0"], b["x1"], b["y0"], b["y1"], b["z0"], b["z1"])
    g -= cz(TUBE_OD / 2, b["z0"] - 1, b["z1"] + 1, SIGHT_X, SIGHT_Y)              # tube bore, one setup with the mounting face
    for (y, z) in BRK_SCREWS:
        g -= cx(1.7, b["x0"] - 1, b["x1"] + 1, y, z)
        g -= cx(2.9, b["x0"] - 1, b["x0"] + 3.5, y, z)                          # M3 SHCS counterbore
    g -= cy(1.25, SIGHT_Y + TUBE_OD / 2 - 0.5, b["y1"] + 1, SIGHT_X, SET_SCREW_Z)  # M3 set screw
    return g


def l02_tube():
    return tube_z(TUBE_OD / 2, TUBE_OD / 2 - TUBE_WALL, TUBE_Z0, TUBE_Z1, SIGHT_X, SIGHT_Y)


def l03_rear_cap():
    z0, z1 = REAR_CAP
    c = cz(CAP_OD / 2, z0, z1, SIGHT_X, SIGHT_Y)
    c -= cz(TUBE_OD / 2, TUBE_Z0, z1 + 1, SIGHT_X, SIGHT_Y)                       # slips over the tube
    c -= cz(PINHOLE_D / 2, z0 - 1, TUBE_Z0 + 0.1, SIGHT_X, SIGHT_Y)               # eye pinhole
    c -= Pos(SIGHT_X, SIGHT_Y, z0 - 0.01) * Cone(4.0, PINHOLE_D / 2, 1.6, align=st.CCM)  # eye cup
    return c


def l04_front_cap():
    z0, z1 = FRONT_CAP
    c = cz(CAP_OD / 2, z0, z1, SIGHT_X, SIGHT_Y)
    c -= cz(TUBE_OD / 2, z0 - 1, TUBE_Z1, SIGHT_X, SIGHT_Y)
    c -= cz(APERTURE_D / 2, TUBE_Z1 - 0.1, z1 + 1, SIGHT_X, SIGHT_Y)
    for along_x in (True, False):                                                  # crosshair slots, 0.3 deep
        if along_x:
            c -= box(SIGHT_X - 7, SIGHT_X + 7, SIGHT_Y - 0.15, SIGHT_Y + 0.15, z1 - 0.3, z1 + 1)
        else:
            c -= box(SIGHT_X - 0.15, SIGHT_X + 0.15, SIGHT_Y - 7, SIGHT_Y + 7, z1 - 0.3, z1 + 1)
    return c


def l05_crosshair():
    z1 = FRONT_CAP[1]
    w = WIRE
    a = box(SIGHT_X - 5.9, SIGHT_X + 5.9, SIGHT_Y - w / 2, SIGHT_Y + w / 2, z1 - 0.28, z1 - 0.28 + w)
    b = box(SIGHT_X - w / 2, SIGHT_X + w / 2, SIGHT_Y - 5.9, SIGHT_Y + 5.9, z1 - 0.28, z1 - 0.28 + w)
    return a + b


def lite_tracker_parts():
    parts = st.tracker_parts()
    for i, p in enumerate(parts):
        if p.pid == "M01":
            parts[i] = P("M01L", "Housing (Lite: + sight bracket taps)", m01l_housing(), ALU, "machined", "6061-T6")
    parts += [
        P("L01", "Sight bracket", l01_bracket(), ANOD, "machined", "6061-T6"),
        P("L02", "Sight tube 8x0.5 brass", l02_tube(), BRASS, "bought", "brass"),
        P("L03", "Rear pinhole cap", l03_rear_cap(), RUBBER, "machined", "Delrin (black)"),
        P("L04", "Front crosshair cap", l04_front_cap(), RUBBER, "machined", "Delrin (black)"),
        P("L05", "Crosshair, 0.25 mm line", l05_crosshair(), NYLON, "bought", "nylon line"),
        P("L06", "M3 nylon-tip set screw", cy(1.25, SIGHT_Y + TUBE_OD / 2, SIGHT_Y + 10.0, SIGHT_X, SET_SCREW_Z),
          STEEL, "bought"),
    ]
    return parts


def ballhead_parts():
    r, z0, z1 = BH_BASE
    base = cz(r, z0, z1) + cz(r + 4, z0, z0 + 8)
    base += cx(5.0, r - 2, r + 14, 0, z1 - 18) + cx(9.0, r + 10, r + 16, 0, z1 - 18)     # lock knob
    base -= cz(BH_BALL_R + 1, z1 - 6, z1 + 1)                                               # cup for the ball
    from build123d import Sphere
    ball = Pos(0, 0, BH_BALL_Z) * Sphere(BH_BALL_R)
    sr, s0, s1 = BH_STEM
    pr, p0, p1 = BH_PLATFORM
    stem = cz(sr, s0, s1) + cz(pr, p0, p1)
    stem -= cz(7.94 / 2 + 0.2, p1 - 1, p1 + 1)          # 3/8" screw boss (screw not modelled)
    stem += cz(4.7, p1 - 1, p1)                           # screw stub
    return [P("R01", "Ball head base (ref)", base, Color(0.17, 0.18, 0.2), "ref", "", "world"),
            P("R02", "Ball (ref)", ball, Color(0.55, 0.57, 0.6), "ref", "", "world"),
            P("R03", "Ball stem + platform (ref)", stem, Color(0.17, 0.18, 0.2), "ref", "", "ball")]


# =============================================================================
# PLACEMENT + ALIGNMENT MATHS
# =============================================================================
def ball_location(lat: float, az: float) -> Location:
    return (Location((0, 0, BH_BALL_Z)) * Location((0, 0, 0), (0, 0, az)) *
            Location((0, 0, 0), (0, -(90.0 - lat), 0)))


def tracker_location(lat: float, az: float) -> Location:
    return (ball_location(lat, az) * Location((0, 0, BH_PLATFORM[2])) *
            Location((0, 0, 0), (0, 0, MOUNT_ROT)) * Location((-MOUNT_XY[0], -MOUNT_XY[1], 0)))


def place_lite(parts, lat, az):
    locs = {"world": Location(), "ball": ball_location(lat, az), "tracker": tracker_location(lat, az)}
    return [P(p.pid, p.name, locs[p.frame] * p.shape, p.color, p.kind, p.material, p.frame) for p in parts]


def max_sub_seconds(err_deg: float, focal_mm: float, pixel_um: float, px=1.0) -> float:
    """Worst-case polar-drift time for `px` pixels of trailing."""
    scale = 206.265 * pixel_um / focal_mm               # arcsec / px
    rate = err_deg * 3600 * SIDEREAL                    # arcsec / s
    return px * scale / rate


def sight_numbers() -> dict:
    rows = []
    for err in (0.5, 0.3, 0.2):
        rows.append(dict(err_deg=err, **{f"{f}mm_apsc_s": round(max_sub_seconds(err, f, 3.9)) for f in (24, 50, 85, 135, 200)}))
    return dict(baseline_mm=round(BASELINE, 1), field_half_deg=round(FIELD_HALF_DEG, 2),
                field_full_deg=round(2 * FIELD_HALF_DEG, 2),
                polaris_offset_fraction=round(0.65 / FIELD_HALF_DEG, 2), max_sub_1px=rows)


# =============================================================================
# MAIN
# =============================================================================
def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out" / "lite"))
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    (out / "step").mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    tparts = lite_tracker_parts()
    bh = ballhead_parts()
    new = [p for p in tparts if p.pid.startswith("L") or p.pid == "M01L"]
    for p in tparts + bh:
        if p.shape.volume <= 0 or not p.shape.is_valid:
            print(f"  WARNING {p.label}: volume={p.shape.volume:.2f} valid={p.shape.is_valid}")
    print(f"built {len(tparts)} tracker parts + {len(bh)} ball-head refs ({time.time() - t0:.1f}s)")

    # interference: new parts against the whole tracker
    hits = [h for h in interferences(tparts) if any(h[k].split()[0] in {p.pid for p in new} for k in ("a", "b"))]
    print(f"sight vs tracker: {len(hits)} hits")
    sweep = {}
    for lat in (20.0, 40.0, 60.0):
        ps = place_lite(tparts, lat, 0) + place_lite(bh, lat, 0)
        sub = [p for p in ps if p.pid in {"R01", "R02", "R03", "L01", "L02", "L03", "L04", "M01L", "B08"}]
        hs = [h for h in interferences(sub) if not {h["a"][:3], h["b"][:3]} <= {"R01", "R02", "R03"}]
        hs = [h for h in hs if not ({h["a"].split()[0], h["b"].split()[0]} == {"R03", "M01L"})]   # platform touches housing
        sweep[f"lat{lat:g}"] = hs
        print(f"  on ball head, lat {lat:g}: {len(hs)} hits")

    for p in new:
        if p.kind == "machined":
            stem = p.label.replace(" ", "_").replace(",", "").replace(":", "").replace("(", "").replace(")", "").replace("+", "plus")
            export_step(p.shape, out / "step" / f"{stem}.step")
    export_step(to_compound(tparts, "Tracker Mk1 Lite"), out / "step" / "ASSY_tracker_mk1_lite.step")
    export_step(to_compound(place_lite(tparts, SITE_LAT, 0) + place_lite(bh, SITE_LAT, 0), "Mk1 Lite on ball head, lat 40"),
                out / "step" / "ASSY_lite_on_ballhead_lat40.step")
    rep = dict(sight=sight_numbers(), interference_sight=hits, interference_ballhead=sweep,
               parts=[dict(id=p.pid, name=p.name, kind=p.kind, material=p.material,
                           volume_cm3=round(p.shape.volume / 1000, 2)) for p in new])
    (out / "report.json").write_text(json.dumps(rep, indent=2))
    print(json.dumps(rep["sight"], indent=2))
    print(f"exported ({time.time() - t0:.1f}s)")

    if not args.no_render:
        render(tparts, bh, out / "renders")
        print(f"rendered ({time.time() - t0:.1f}s)")
    return 0


def render(tparts, bh, outdir: Path):
    import render as rd
    outdir.mkdir(parents=True, exist_ok=True)
    rd.OUT = outdir
    # 1. tracker + sight, iso
    ren = rd.renderer(title="Tracker Mk1 Lite  -  Mk1 drive + straw polar sight")
    rd.add_parts(ren, tparts)
    rd.caption(ren, "Front cap, fishing-line crosshair", (SIGHT_X, SIGHT_Y - 6, FRONT_CAP[1]), (-330, 30))
    rd.caption(ren, "8 mm brass sight tube", (SIGHT_X, SIGHT_Y - 4, 60), (-260, 0))
    rd.caption(ren, "Sight bracket L01", (BRK["x0"], SIGHT_Y - 8, 30), (-250, -20))
    rd.caption(ren, "Rear cap with 1.5 mm pinhole", (SIGHT_X, SIGHT_Y - 6, REAR_CAP[0] + 4), (-300, -40))
    rd.caption(ren, "Mk1 tracker (unchanged)", (20, -42.5, 30), (60, -40))
    rd.camera(ren, (-0.9, -1.25, 0.55), zoom=1.2)
    rd.save([ren], outdir / "01_lite_iso.png")
    # 2. section through the sight axis
    cut = st.box(-200, 200, SIGHT_Y, 200, -200, 200)
    ren = rd.renderer(title="Section through the sight  (pinhole to crosshair %.0f mm, field %.1f deg)" % (BASELINE, 2 * FIELD_HALF_DEG))
    rd.add_parts(ren, [p for p in tparts if p.pid.startswith("L") or p.pid in ("M01L", "M02")], cut=cut)
    rd.caption(ren, "Eye here: 1.5 mm pinhole", (SIGHT_X, SIGHT_Y, REAR_CAP[0]), (40, -40))
    rd.caption(ren, "Crosshair = RA axis direction", (SIGHT_X, SIGHT_Y, FRONT_CAP[1]), (40, 30))
    rd.caption(ren, "Bore machined with the mounting face", (SIGHT_X - 5, SIGHT_Y, 24), (-300, 20))
    rd.camera(ren, (0, -1, 0.05), zoom=1.25)
    rd.save([ren], outdir / "02_sight_section.png")
    # 3. on a ball head, latitude 40
    ps = place_lite(tparts, SITE_LAT, 0) + place_lite(bh, SITE_LAT, 0)
    ren = rd.renderer(title="On your ball head, aimed at the pole (latitude 40 deg)")
    rd.add_parts(ren, ps)
    rd.camera(ren, (0.6, -1.2, 0.35), zoom=1.15)
    rd.save([ren], outdir / "03_on_ballhead_lat40.png")


if __name__ == "__main__":
    sys.exit(main())
