"""
Tracker Mk1 box, part by part.

For every part of the box this writes cad/out/box/<ID>_<name>/ with
  <ID>.step    the part alone (TRACKER frame, so it drops straight into the assembly)
  <ID>.png     left: the part on its own; right: the part (red) among its mates
  README.md    what it does, material/stock, fits, mates with measured gaps,
               what moves against it and the smallest running clearance
and an index cad/out/box/PARTS.md.

    .venv\\Scripts\\python cad\\box_parts.py           # all parts
    .venv\\Scripts\\python cad\\box_parts.py M05 B19   # just these
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import box_checks as bc  # noqa: E402
import star_tracker as st  # noqa: E402
from build123d import Color, export_step  # noqa: E402

OUT = Path(__file__).parent / "out" / "box"
RED = Color(0.85, 0.22, 0.17)

# What each part does, how it is made, and the fits that matter.
INFO = {
    "M01": ("Housing. Carries the bottom RA bearing, the worm carriage on its pivot, the motor on the +X wall, "
            "the electronics, and the tripod/wedge threads in the floor.",
            "6061-T6 block 100 x 90 x 50. Pocket from the top, bore the 6002 seat and cut the circlip groove "
            "in one setup so the RA axis is square to the floor; flip for the floor threads.",
            ["6002 seat 32 K7 (bottom bearing is the locating bearing)",
             "Circlip groove 33.7 x 1.3 for DIN 472-32, top of groove = bearing top",
             "Pivot: M3 tap 6 deep for the shoulder screw",
             "Motor face: 22.5 x 2.2 spigot pocket, 4 x M3 clearance on a 31 square",
             "Tripod: 3/8\"-16 and 1/4\"-20 in the floor, tapped direct 9 deep (no room for a Helicoil)",
             "Lid dowels G1/G2: 3 x 10 m6 pressed 6 deep, 4 proud. Cavity R4 x 38 deep: Ø6 end mill, 40 reach"]),
    "M02": ("Lid. Holds the top RA bearing, carries the switches/LED, closes the box.",
            "6061-T6 plate 100 x 90 x 14 (lid + 4 mm boss). Ream the dowel holes, then bore the seat right through "
            "the boss from the top, located on the dowels, so it lines up with the housing seat.",
            ["6002 seat 32 H7: the top bearing floats axially, 0.3 mm free below its outer ring",
             "5 x M3 counterbored clearance holes on the housing's tap pattern (c'bore 6.0 x 3.2)",
             "2 x Ø3 H7 dowel holes, slip fit on the housing dowels"]),
    "M03": ("RA shaft. Hollow (8 mm sight bore), carries both 6002s, the wheel stack, the clutch thread and the "
            "output plate spigot.",
            "416 stainless (non-magnetic 303 if you'll use a phone compass) or 6061, 25 bar. Turn between centres "
            "(60 deg centre chamfers on both ends of the 8 bore); "
            "bore 8 through; thread M14x1 bottom, M15x1 at the knob.",
            ["Bottom journal 15 k5 (press into the bottom 6002)",
             "Top journal 15 g6 (slides into the floating top 6002, passes over the M15x1 thread)",
             "Shoulder 19 for the clutch stack; spigot 12 h7 for the plate",
             "3 mm cross hole 68.5 from the bottom end for the two drive pins"]),
    "M03b": ("Clutch spacer sleeve. Passes the knob's clamp force from the top bearing's inner ring down to the "
             "friction washers.", "6061-T6 tube 20 OD.", ["Bore 15.2, slides on the shaft"]),
    "M04": ("Output plate. The ball head or the phone cradle screws onto its 3/8\"-16 thread; it is pinned to the "
            "shaft so it always turns with RA.", "6061-T6 50 round x 13, anodised.",
            ["12 H7 counterbore on the spigot",
             "3/8\"-16 through on the axis = the sight line",
             "3 mm cross hole: two 3 x 20.5 pins pressed flush with the rim, stop 0.1 mm short of the bore"]),
    "M04b": ("Clutch knob. M15x1 ring nut: tighten to lock the wheel to the shaft (track), loosen to swing "
             "the camera by hand.", "6061-T6 40 round x 7, knurled flutes, anodised.", ["M15x1 internal"]),
    "M05": ("Worm carriage. Holds the worm in two 685s and swings on a shoulder screw at the motor end; the "
            "spring at the free end pushes the worm into the wheel.",
            "6061-T6 75 x 20 x 30. Line-bore 8.5 through both uprights, then counterbore 11 x 5 from each "
            "outside face (two setups, indicate on the 8.5 bore).",
            ["685 counterbores 11 K6, 5 deep, 1 mm shoulders: the bearings locate one each way",
             "Pivot bore 4 H7, reamed: at most 0.02 play on the shoulder screw (play here lets the worm slide along its axis)",
             "Spring pocket 5 x 4 deep at the free end"]),
    "M06": ("Clutch bushing. Bronze sleeve in the wheel bore; the wheel spins on it when the clutch is loose.",
            "SAE 841 oil-impregnated bronze, 20 OD x 15 ID x 6.", ["Press into the wheel; 15 H7 on a 15 g6 journal",
             "If the bought wheel needs boring to 20, indicate on the teeth, not the hub"]),
    "M07a": ("Oldham hub, worm side. Clamps on the worm shaft; slot along Y so the carriage can swing.",
             "6061-T6 12 round x 5.", ["5 H7 bore + M3 set screw", "Slot 3.0 +0.02/0 wide x 1.2 deep across the face"]),
    "M07b": ("Oldham disc. Two tongues at 90 deg; takes the small offset between the carriage and the motor.",
             "Delrin 12 round x 3.6.", ["Tongues 1.0 x 3.0 -0.02/-0.04: 0.02-0.06 play in the hub slots"]),
    "M07c": ("Oldham hub, motor side. Clamps on the 5 mm motor shaft.", "6061-T6 12 round x 5.",
             ["5 H7 bore + M3 set screw", "Slot 3.0 +0.02/0 wide x 1.2 deep across the face"]),
    "B01": ("Worm wheel, m0.5 x 100T bronze (bought, matched set with B02). The RA gear: one worm turn = 3.6 deg of RA. "
            "Modelled as a hobbed envelope (cad/worm_drive.py) so the mesh checks are real.",
            "Bought. Buy to: m0.5, 100T, single start RH, a = 30, bore 20 (or rebore it, indicating on the teeth), face 6.",
            ["Bore 20 for the M06 bushing", "Face 6, mid-plane on the worm axis",
             "Measure the real set and update the parameters at the top of cad/worm_drive.py"]),
    "B02": ("Worm, m0.5 single start RH (bought, matched set with B01). Self-locking (lead 2.9 deg < friction 6.1 deg).",
            "Bought. Buy to: Ø10 reference dia, bore 5, length 16 or less.",
            ["Bore 5 + set screw on the worm shaft"]),
    "B03": ("Worm shaft, 5 mm ground rod.", "Bought / cut to 65.", ["5 h6"]),
    "B04": ("6002-2RS, bottom: the locating RA bearing (ledge below, circlip above, nut + shoulder on the inner ring).",
            "Bought.", []),
    "B05": ("6002-2RS, top: the floating RA bearing.", "Bought.", []),
    "B06": ("685-2RS, worm left: takes worm thrust towards +X (collar pushes its inner ring onto the outer ring's shoulder).", "Bought.", []),
    "B07": ("685-2RS, worm right: takes worm thrust towards -X (via the shim and the Oldham hub).", "Bought.", []),
    "B08s": ("Pancake NEMA 17, 25 mm (stator).", "Bought.", ["4 x M3 into the motor face"]),
    "B08r": ("NEMA 17 shaft, 5 mm.", "Bought.", []),
    "B09": ("Clutch friction washer under the wheel.", "Vulcanised fibre 24 x 15.2 x 0.5.", []),
    "B10": ("Clutch friction washer over the wheel.", "Vulcanised fibre 24 x 15.2 x 0.5.", []),
    "B11": ("Thrust washer between the knob and the top bearing's inner ring.", "Steel 19 x 15.2 x 1.", []),
    "B12": ("M14x1 slotted preload nut: clamps the bottom 6002's inner ring to the shaft shoulder.", "Bought.", []),
    "B13": ("Carriage pivot: M3 shoulder screw, 4 x 6 shoulder; head 0.05 mm clear so the carriage swings.",
            "Bought (ISO 7379 4x6 M3).", []),
    "B14": ("Mesh preload spring, 0.6 wire, 3.4 mean dia, 6 turns, 15 free, ~5.4 N/mm; fitted at 12.5.",
            "Bought.", []),
    "B15": ("M5 set screw in the -Y wall: sets the spring preload.", "Bought.", []),
    "B16": ("Two 3 x 20.5 drive pins: plate to shaft, clear of the sight bore.", "Bought (ISO 8734).", []),
    "B17": ("Worm spacer, left: between the left 685 inner ring and the worm.", "Steel tube 7 x 5.1, 7.5 long.", []),
    "B18": ("Worm spacer, right: between the worm and the right 685 inner ring.", "Steel tube 7 x 5.1, 20.8 long.", []),
    "B19": ("Stepped clamp collar outside the left 685: preloads the worm stack. Its 7 mm step touches only the "
            "inner ring.", "Steel, turn from 10 bar; M3 set screw.", []),
    "B20": ("Shim washer between the right 685 inner ring and the Oldham hub.", "Steel 7 x 5.1 x 0.7.", []),
    "B21": ("DIN 472-32 internal circlip over the bottom 6002: stops the RA cartridge lifting out.", "Bought.", []),
    "B60": ("Two 3 x 10 m6 dowel pins: press into the housing wall tops, slip into the lid, so the top RA "
            "bearing lines up with the bottom one.", "Bought (ISO 8734).", []),
    "E01": ("Perfboard carrying the ESP32-C3, TMC2209 and USB-C breakout.", "Bought.", []),
    "E02": ("ESP32-C3 SuperMini.", "Bought.", []),
    "E03": ("TMC2209 stepper driver (under the board).", "Bought.", []),
    "E04": ("USB-C 5 V breakout, lined up with the +X wall cut-out.", "Bought.", []),
    "E05": ("M2.5 standoffs x 4.", "Bought.", []),
}

ORDER = ["M01", "M02", "M03", "M03b", "M04", "M04b", "M05", "M06", "M07a", "M07b", "M07c"]


def slug(s):
    return "".join(c if c.isalnum() else "_" for c in s).strip("_")[:40]


def mates_of(pid, mates):
    return [m for m in mates if pid in (m["a"], m["b"])]


def min_running_clearance(pid, P):
    best = (math.inf, None)
    a = P[pid]
    for b, pb in P.items():
        if b == pid or bc.group_of(b) == bc.group_of(pid):
            continue
        key = frozenset((pid, b))
        if key in bc.MATE_SET or key == bc.MESH:
            continue
        if not bc.bb_near(a.shape, pb.shape, 3.0):
            continue
        g = a.shape.distance_to(pb.shape)
        if g < best[0]:
            best = (g, b)
    return best


def moves_against(pid):
    g = bc.group_of(pid)
    return {
        "ground": "the RA output, the wheel, the carriage and the worm turn inside it",
        "ra": "turns about the RA axis against the box; the wheel slips against it when the clutch is loose",
        "wheel": "turns with RA when clutched; stays with the worm when the clutch is loose",
        "carriage": "swings a fraction of a degree about the pivot as the spring follows the wheel",
        "worm": "spins about the worm axis, 1 turn per 862 s at sidereal rate",
        "oldham_disc": "slides in both hub slots while it spins",
        "motor_rotor": "spins with the motor",
        "spring": "flexes as the carriage swings",
    }.get(g, "bearing: inner ring turns with the shaft, outer ring sits in its seat")


def render(pid, P, mates, path):
    import render as rd
    left = rd.renderer((0, 0, 0.5, 1), title=f"{pid}  {P[pid].name}")
    rd.add_shape(left, P[pid].shape, P[pid].color)
    rd.camera(left, (1.0, -1.25, 0.9), zoom=1.15)
    right = rd.renderer((0.5, 0, 1, 1), title="in place: red = this part, solid = its mates")
    mate_ids = {m["b"] if m["a"] == pid else m["a"] for m in mates}
    for q, pq in P.items():
        if q == pid:
            rd.add_shape(right, pq.shape, RED)
        elif q in mate_ids and q not in ("M01", "M02"):
            rd.add_shape(right, pq.shape, pq.color, 0.6)
        elif q in mate_ids:
            rd.add_shape(right, pq.shape, pq.color, 0.16, edges=False)
        else:
            rd.add_shape(right, pq.shape, pq.color, 0.06, edges=False)
    bb = P[pid].shape.bounding_box()
    c = bb.center()
    size = max(bb.size.X, bb.size.Y, bb.size.Z)
    rd.camera(right, (1.0, -1.25, 0.9), zoom=min(3.2, max(1.05, 60.0 / size)), focal=(c.X, c.Y, c.Z))
    rd.save([left, right], path, size=(1800, 820))


def sheet(pid, P, mates, clear):
    p = P[pid]
    what, make, fits = INFO.get(pid, (p.name, "", []))
    bb = p.shape.bounding_box()
    mp = dict(bc.mass_properties()["parts"])
    L = [f"# {pid} {p.name}", "", what, "",
         "| | |", "|---|---|",
         f"| Kind | {p.kind} |",
         f"| Material | {p.material or '-'} |",
         f"| Envelope | {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm |",
         f"| Mass | {mp.get(pid, 0):.1f} g |",
         f"| Motion group | `{bc.group_of(pid)}`: {moves_against(pid)} |"]
    if clear[1]:
        L.append(f"| Smallest running clearance | {clear[0]:.2f} mm to {clear[1]} {P[clear[1]].name} |")
    if make:
        L += ["", "## Make / buy", "", make]
    if fits:
        L += ["", "## Fits and features", ""] + [f"- {f}" for f in fits]
    L += ["", "## Mates (measured on the CAD)", "", "| With | Kind | Gap mm | Overlap mm3 | OK |", "|---|---|---|---|---|"]
    for m in mates:
        o = m["b"] if m["a"] == pid else m["a"]
        L.append(f"| {o} {P[o].name if o in P else ''} | {m['kind']} | {m.get('gap', '-')} | "
                 f"{m.get('overlap', '-')} | {'yes' if m['ok'] else '**NO**'} |")
    L += ["", f"![{pid}]({pid}.png)", ""]
    return "\n".join(L)


def main(argv):
    P = bc.parts()
    want = argv or sorted(P, key=lambda k: (k not in ORDER, ORDER.index(k) if k in ORDER else 0, k))
    mates = bc.check_mates()
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for pid in want:
        p = P[pid]
        d = OUT / f"{pid}_{slug(p.name)}"
        d.mkdir(parents=True, exist_ok=True)
        s = p.shape
        s.label = f"{pid} {p.name}"
        export_step(s, d / f"{pid}.step")
        pm = mates_of(pid, mates)
        clear = min_running_clearance(pid, P)
        (d / "README.md").write_text(sheet(pid, P, pm, clear), encoding="utf-8")
        render(pid, P, pm, d / f"{pid}.png")
        ok = all(m["ok"] for m in pm)
        rows.append((pid, p.name, p.kind, p.material, len(pm), ok, clear, d.name))
        print(f"{pid:5s} {p.name:40s} mates {len(pm):2d} {'ok' if ok else 'FAIL'}  clear "
              f"{clear[0]:.2f} {clear[1] or ''}")
    if not argv:
        idx = ["# Tracker Mk1 box: every part", "",
               "Built by `cad/box_parts.py` from `cad/star_tracker.py`. Each folder has the part's STEP, a render "
               "(alone and among its mates) and a sheet with the measured mates and clearances. "
               "`cad/tests/test_box.py` is the full check of the assembly.", "",
               "| ID | Part | Kind | Material | Mates | Mates OK | Min running clearance |",
               "|---|---|---|---|---|---|---|"]
        for pid, name, kind, mat, n, ok, clear, folder in rows:
            c = f"{clear[0]:.2f} mm ({clear[1]})" if clear[1] else "-"
            idx.append(f"| [{pid}]({folder}/README.md) | {name} | {kind} | {mat or '-'} | {n} | "
                       f"{'yes' if ok else '**NO**'} | {c} |")
        (OUT / "PARTS.md").write_text("\n".join(idx) + "\n", encoding="utf-8")
        print("wrote", OUT / "PARTS.md")


if __name__ == "__main__":
    main(sys.argv[1:])
