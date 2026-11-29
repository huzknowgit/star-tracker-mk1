"""
Tracker Mk1 worm drive: worm, worm wheel and hob, designed to be made in the shop.

    .venv\\Scripts\\python cad\\worm_drive.py          # build, check the mesh, print the gear data
    .venv\\Scripts\\python cad\\worm_drive.py --fresh  # ignore the cached wheel

Standard: DIN 3975 / ISO 14521 cylindrical worm gearing, ZA worm (straight
flanks in the axial section, so it can be single-point threaded on a lathe).

The wheel is not drawn, it is *generated*: a hob (the worm, plus tip clearance
and backlash) is stepped through one worm turn while the blank turns 1/100 of
a turn, and every hob position is cut from the blank.  Because the hob repeats
every turn and the wheel every tooth, the cut from one turn, folded back onto
one tooth space and patterned 100 times, is the full hobbing envelope.  The
teeth are therefore the true conjugate of the worm (to within the step
scallops, about a micron at 48 steps per turn).

Local frame (WHEEL frame): wheel axis = Z, wheel mid-plane z = 0.  The worm
axis runs along X at y = -A, z = 0.  star_tracker.py moves both into the
TRACKER frame (wheel centre at RA_X, RA_Y, WORM_Z).

Rotation convention: worm turned +phi about +X turns the wheel -phi/Z2 about +Z.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

from build123d import (Compound, Face, Helix, Location, Part, Polygon, Pos, Rot, Vector, Wire,
                       export_brep, extrude, import_brep, revolve, sweep, Axis, Plane, Cylinder, Box,
                       Align, Torus)

CCM = (Align.CENTER, Align.CENTER, Align.MIN)

# =============================================================================
# DESIGN PARAMETERS
# =============================================================================
M = 0.5                 # axial module of the worm = transverse module of the wheel
Z1 = 1                  # worm starts
Z2 = 100                # wheel teeth
Q = 20.0                # diameter factor: d1 = q m
ALPHA = 20.0            # axial pressure angle (ZA)
HAND = "right"
HA, HF, C = 1.0, 1.25, 0.25          # addendum, dedendum, clearance factors (x m)
X2 = 0.0                # wheel profile shift
J_AX = 0.03             # designed axial backlash, mm (the spring-loaded carriage takes it up)
B2 = 6.0                # wheel face width
L1 = 16.0               # worm thread length
L_HOB = 22.0            # hob thread length (covers the whole engagement zone)
WHEEL_BORE = 20.0       # for the M06 bronze bushing
WORM_BORE = 5.0
STEPS = 48              # hob positions per worm turn

# derived geometry ------------------------------------------------------------
P_X = math.pi * M                       # axial pitch
PZ = P_X * Z1                           # lead
D1 = Q * M                              # worm reference diameter
GAMMA = math.degrees(math.atan(Z1 / Q))  # lead angle
D2 = Z2 * M                             # wheel reference diameter
A = (D1 + D2) / 2 + X2 * M              # centre distance
DA1 = D1 + 2 * HA * M
DF1 = D1 - 2 * HF * M
DA2 = D2 + 2 * (HA + X2) * M            # throat diameter
DF2 = D2 - 2 * (HF - X2) * M
RK = A - DA2 / 2                        # throat radius
DE2 = DA2 + M                           # wheel outside diameter (z1 = 1: da2 + m)
S1 = P_X / 2 - J_AX / 2                 # worm thread thickness, axial, at d1
S0 = P_X / 2 + J_AX / 2                 # hob thread thickness (= wheel space width)
DA0 = DA1 + 2 * C * M                   # hob tip cuts the wheel root with clearance
RATIO = Z2 / Z1

ROOT = Path(__file__).parent
CACHE = ROOT / "out" / "cache"


def key() -> str:
    s = json.dumps([M, Z1, Z2, Q, ALPHA, HA, HF, C, X2, J_AX, B2, L_HOB, WHEEL_BORE, STEPS, 3])
    return hashlib.sha1(s.encode()).hexdigest()[:12]


# =============================================================================
# SOLIDS
# =============================================================================
def cyl_z(r, z0, z1):
    return Pos(0, 0, z0) * Cylinder(r, z1 - z0, align=CCM)


def threaded(length, ra, rf, s_axial, bore=None):
    """ZA thread along local +Z, centred on z = 0, right-hand, z1 starts.
    Thread centre passes through (r, 0, 0) at phase 0."""
    ta = math.tan(math.radians(ALPHA))
    rp = D1 / 2
    hw = lambda r: s_axial / 2 - (r - rp) * ta   # noqa: E731  half thickness at radius r
    r0 = rf - 0.3
    ext = 3 * PZ
    turns_total = length + 2 * ext
    path = Helix(pitch=PZ, height=turns_total, radius=r0, center=(0, 0, -length / 2 - ext))
    prof = [(r0, -hw(r0)), (ra, -hw(ra)), (ra, hw(ra)), (r0, hw(r0))]
    z0 = -length / 2 - ext
    face = Face(Wire.make_polygon([Vector(px, 0, pz + z0) for px, pz in prof], close=True))
    t = sweep(face, path=path, is_frenet=True)
    t = t & cyl_z(ra + 1, -length / 2, length / 2)
    part = cyl_z(rf, -length / 2, length / 2) + t
    if bore:
        part -= cyl_z(bore / 2, -length, length)
    return part


def worm_local() -> Part:
    return threaded(L1, DA1 / 2, DF1 / 2, S1, WORM_BORE)


def hob_cutting_body() -> Part:
    """What the hob sweeps out: the worm with +c tip and +backlash thickness."""
    return threaded(L_HOB, DA0 / 2, DF1 / 2, S0)


def hob_tool() -> Part:
    """The hob you make: cutting body + 4 gashes + shanks for the arbor/collet."""
    h = threaded(L_HOB, DA0 / 2, DF1 / 2, S0)
    for k in range(4):
        a = 45 + 90 * k
        g = Pos(0, 0, 0) * Rot(0, 0, a) * Pos(DA0 / 2 - 0.2, 0, 0) * Box(2.6, 1.2, L_HOB + 2)
        h -= g
    h += cyl_z(3.0, -L_HOB / 2 - 25, -L_HOB / 2) + cyl_z(3.0, L_HOB / 2, L_HOB / 2 + 12)
    return h


def to_worm_axis(shape, phi_deg=0.0):
    """Local worm/hob (axis Z) -> WHEEL frame (axis X at y = -A), spun phi about +X."""
    return Pos(0, -A, 0) * Rot(phi_deg, 0, 0) * Rot(0, 90, 0) * shape


def wheel_blank() -> Part:
    """Throated blank: Ø DE2 x B2, throat of radius RK about the worm axis, bore + web recesses."""
    b = cyl_z(DE2 / 2, -B2 / 2, B2 / 2)
    torus = Torus(A, RK)                     # tube of radius RK around the circle r = A
    b -= torus
    b -= cyl_z(WHEEL_BORE / 2, -B2, B2)
    rr = DF2 / 2
    for z0, z1 in ((B2 / 2 - 1.0, B2 / 2 + 1), (-B2 / 2 - 1, -B2 / 2 + 1.0)):
        b -= cyl_z(rr - 2.0, z0, z1) - cyl_z(WHEEL_BORE / 2 + 3.0, z0 - 1, z1 + 1)
    return b


def wedge(a0_deg, a1_deg, r=40.0, h=20.0) -> Part:
    n = 12
    pts = [(0, 0)] + [(r * math.cos(math.radians(a0_deg + (a1_deg - a0_deg) * i / n)),
                       r * math.sin(math.radians(a0_deg + (a1_deg - a0_deg) * i / n))) for i in range(n + 1)]
    return Pos(0, 0, -h / 2) * extrude(Polygon(*pts), h)


# =============================================================================
# HOBBING
# =============================================================================
def generate_wheel(fresh=False, verbose=True) -> Part:
    CACHE.mkdir(parents=True, exist_ok=True)
    f = CACHE / f"wheel_{key()}.brep"
    if f.exists() and not fresh:
        return import_brep(str(f))
    t0 = time.time()
    tooth = 360.0 / Z2
    beta0 = -90.0                                    # the contact point is on -Y
    span = 24.0                                      # degrees of blank either side of contact
    blank = wheel_blank()
    sector = blank & wedge(beta0 - span, beta0 + span)
    hob = hob_cutting_body()
    # the material left after every hob position, kept as a list of solids (the
    # cuts split the sector into separate teeth)
    residue = [sector]
    for k in range(STEPS):
        phi = 360.0 * k / STEPS
        h = Rot(0, 0, phi / RATIO) * to_worm_axis(hob, phi)
        hb = h.bounding_box()
        nxt = []
        for r in residue:
            rb = r.bounding_box()
            if (rb.max.X < hb.min.X or hb.max.X < rb.min.X or rb.max.Y < hb.min.Y or hb.max.Y < rb.min.Y):
                nxt.append(r)
                continue
            nxt += [s for s in (r - h).solids() if s.volume > 1e-6]
        residue = nxt
        if verbose and k % 8 == 0:
            print(f"  hob step {k + 1}/{STEPS}: {len(residue)} pieces ({time.time() - t0:.0f}s)")
    # fold the cut from every tooth position in the sector back onto tooth space 0
    jmax = int(span / tooth)
    pieces = []
    for j in range(-jmax, jmax):
        w = wedge(beta0 + j * tooth, beta0 + (j + 1) * tooth)
        cur = [s for s in (sector & w).solids() if s.volume > 1e-6]
        for r in residue:
            rb = r.bounding_box()
            nxt = []
            for c in cur:
                cb = c.bounding_box()
                if (rb.max.X < cb.min.X or cb.max.X < rb.min.X or rb.max.Y < cb.min.Y or cb.max.Y < rb.min.Y):
                    nxt.append(c)
                else:
                    nxt += [s for s in (c - r).solids() if s.volume > 1e-6]
            cur = nxt
        pieces += [Rot(0, 0, -j * tooth) * c for c in cur]
    if verbose:
        print(f"  space cutter: {len(pieces)} pieces from {2 * jmax} tooth positions ({time.time() - t0:.0f}s)")
    tools = [Rot(0, 0, i * tooth) * p for i in range(Z2) for p in pieces]
    wheel = blank.cut(*tools)
    if verbose:
        print(f"  wheel cut: {len(wheel.solids())} solid(s), valid={wheel.is_valid} ({time.time() - t0:.0f}s)")
    export_brep(wheel, str(f))
    return wheel


# =============================================================================
# CHECKS + DATA
# =============================================================================
def mesh_states(wheel, worm, phis=(0, 45, 90, 135, 180, 225, 270, 315)):
    """Worm at phi, wheel at -phi/Z2: overlap must be ~0 and the gap small."""
    out = []
    for phi in phis:
        w = to_worm_axis(worm, phi)
        g = Rot(0, 0, -phi / RATIO) * wheel
        try:
            ov = (w & g).volume
        except Exception:
            ov = float("nan")
        out.append(dict(phi=phi, overlap_mm3=round(ov, 5), gap_mm=round(w.distance_to(g), 4)))
    return out


def gear_data() -> dict:
    a = math.radians(ALPHA)
    g = math.radians(GAMMA)
    alpha_n = math.degrees(math.atan(math.tan(a) * math.cos(g)))
    # three-wire measurement of the worm (axial section, 2*ALPHA included angle)
    dw_best = P_X / (2 * math.cos(a))
    dw = 0.8
    M_w = D1 + dw * (1 + 1 / math.sin(a)) - (P_X / 2) / math.tan(a)
    M_w -= (P_X / 2 - S1) / math.tan(a)              # backlash thinning
    # contact length along the worm and wheel tooth engagement
    contact = 2 * math.sqrt(max(0.0, (DA2 / 2) ** 2 - (A - DA1 / 2) ** 2))
    return {
        "module_axial_m": M, "worm_starts_z1": Z1, "wheel_teeth_z2": Z2, "ratio": RATIO,
        "diameter_factor_q": Q, "hand": HAND, "profile": "ZA (straight in axial section)",
        "pressure_angle_axial_deg": ALPHA, "pressure_angle_normal_deg": round(alpha_n, 3),
        "lead_angle_deg": round(GAMMA, 4), "axial_pitch_mm": round(P_X, 5), "lead_mm": round(PZ, 5),
        "centre_distance_mm": A,
        "worm": {"d1": D1, "da1": DA1, "df1": DF1, "thread_length": L1,
                 "axial_thread_thickness_at_d1": round(S1, 4), "tooth_depth": round((DA1 - DF1) / 2, 4),
                 "three_wire": {"best_wire_mm": round(dw_best, 4), "wire_used_mm": dw,
                                "M_over_wires_mm": round(M_w, 4)}},
        "wheel": {"d2": D2, "throat_da2": DA2, "root_df2": DF2, "outside_de2": DE2, "throat_radius": RK,
                  "face_width": B2, "bore": WHEEL_BORE, "space_width_at_d2": round(S0, 4)},
        "hob": {"tip_dia": DA0, "root_dia": DF1, "thread_thickness": round(S0, 4), "length": L_HOB,
                "gashes": 4, "plunge_to_centre_distance": A},
        "backlash_axial_mm": J_AX, "backlash_at_wheel_arcsec": round(J_AX / (D2 / 2) * 206264.8, 1),
        "contact_length_along_worm_mm": round(contact, 2),
        "min_worm_length_DIN_mm": round((11 + 0.06 * Z2) * M, 2),
    }


def pe_budget() -> list[dict]:
    """How worm errors turn into RA periodic error (worm period = 1 sidereal day / Z2)."""
    rw = D2 / 2
    rows = []
    for what, err_um in [("Worm radial runout on its bearings (TIR)", 5.0),
                         ("Worm axial play / thrust-face wobble", 2.0),
                         ("Worm pitch-line runout from threading", 5.0),
                         ("685 bearing axial runout", 3.0)]:
        if "radial" in what or "pitch-line" in what:
            # radial runout moves the worm into/out of mesh: tangential effect ~ e*tan(alpha_n)
            tang = err_um * math.tan(math.radians(ALPHA))
        else:
            tang = err_um
        arcsec = tang / 1000 / rw * 206264.8 / 2       # peak, half of peak-to-peak
        rows.append(dict(source=what, error_um=err_um, pe_peak_arcsec=round(arcsec, 2)))
    total = math.sqrt(sum(r["pe_peak_arcsec"] ** 2 for r in rows))
    rows.append(dict(source="Root-sum-square", error_um=None, pe_peak_arcsec=round(total, 2)))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fresh", action="store_true")
    args = ap.parse_args(argv)
    t0 = time.time()
    print("generating wheel ...")
    wheel = generate_wheel(fresh=args.fresh)
    worm = worm_local()
    print(f"  wheel volume {wheel.volume:.1f} mm3, worm {worm.volume:.1f} mm3 ({time.time() - t0:.0f}s)")
    print("mesh check ...")
    ms = mesh_states(wheel, worm)
    for m in ms:
        print("  ", m)
    rep = dict(gear_data=gear_data(), pe_budget=pe_budget(), mesh=ms)
    out = ROOT / "out" / "worm_drive"
    out.mkdir(parents=True, exist_ok=True)
    (out / "worm_drive_report.json").write_text(json.dumps(rep, indent=2))
    print(json.dumps(rep["gear_data"], indent=2))
    print(f"total {time.time() - t0:.0f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
