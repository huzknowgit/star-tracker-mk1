"""
Tracker Mk1 box: motion groups, mates, kinematic sweeps and engineering checks.

Shared by the test suite (cad/tests/test_box.py), the per-part builder
(cad/box_parts.py) and the report.  Everything works on the real build123d
solids from star_tracker.tracker_parts(), in the TRACKER frame.

    .venv\\Scripts\\python cad\\box_checks.py      # print the engineering report
"""
from __future__ import annotations

import json
import math
import sys
from functools import lru_cache
from itertools import combinations
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import star_tracker as st  # noqa: E402
from build123d import Location, Pos, Rot  # noqa: E402

# =============================================================================
# MOTION GROUPS
# =============================================================================
# Each part belongs to exactly one rigid group.  Parts in the same group never
# move relative to each other; parts in different groups can, so they must
# either be a declared mate (touching on purpose) or keep a running clearance.
GROUPS = {
    # ground: the box, the lid, the motor stator, everything screwed to them
    "ground": {"M01", "M02", "B08s", "B13", "B15", "B21", "B60",
               "E01", "E02", "E03", "E04", "E05"},
    # RA output: shaft and everything clamped to it by the preload nut and the clutch
    "ra": {"M03", "M03b", "M04", "M04b", "B09", "B10", "B11", "B12", "B16"},
    # worm wheel + bushing: clutched to "ra" when tight, free when the knob is loose
    "wheel": {"B01", "M06"},
    # bearings: inner race with one neighbour, outer with the other
    "brg_ra_bot": {"B04"}, "brg_ra_top": {"B05"},
    "brg_worm_l": {"B06"}, "brg_worm_r": {"B07"},
    # worm carriage, swings on the pivot under the spring
    "carriage": {"M05"},
    # worm rotor: worm, shaft, spacers, collar, Oldham worm-side hub
    "worm": {"B02", "B03", "M07a", "B17", "B18", "B19", "B20"},
    "oldham_disc": {"M07b"},
    "motor_rotor": {"M07c", "B08r"},
    # the spring flexes; treat it as its own body
    "spring": {"B14"},
}
PID_GROUP = {pid: g for g, pids in GROUPS.items() for pid in pids}

# Parts that are meant to touch: (a, b, kind).  kind "contact" = zero gap;
# "running" = a sliding/running fit, gap may be 0..RUNNING_MAX.
RUNNING_MAX = 0.15
MATES = [
    # RA stack, bottom to top
    ("B12", "B04", "contact"), ("B04", "M01", "contact"), ("B04", "M03", "contact"),
    ("B04", "B21", "contact"),
    ("B09", "M03", "contact"), ("B09", "B01", "contact"), ("B09", "M06", "contact"),
    ("M06", "B01", "contact"), ("M06", "M03", "running"),
    ("B10", "B01", "contact"), ("B10", "M06", "contact"), ("B10", "M03b", "contact"),
    ("M03b", "B05", "contact"), ("B05", "M02", "contact"), ("B05", "M03", "contact"),
    ("B05", "B11", "contact"), ("B11", "M04b", "contact"),
    ("M04", "B16", "contact"), ("M03", "B16", "contact"),
    ("B12", "M03", "contact"), ("B10", "M03", "running"),
    ("M03b", "M03", "running"), ("B11", "M03", "running"), ("M04b", "M03", "contact"),
    ("B21", "M01", "contact"),
    ("M04", "M03", "contact"),
    # lid on box
    ("M02", "M01", "contact"), ("B60", "M01", "contact"), ("B60", "M02", "contact"),
    # worm carriage
    ("M05", "B13", "running"), ("M05", "M01", "contact"),
    ("B06", "M05", "contact"), ("B07", "M05", "contact"),
    ("B06", "B03", "contact"), ("B07", "B03", "contact"),
    ("B02", "B03", "contact"), ("M07a", "B03", "contact"),
    ("B17", "B03", "contact"), ("B18", "B03", "contact"), ("B19", "B03", "contact"),
    ("B20", "B03", "contact"),
    ("B17", "B06", "contact"), ("B17", "B02", "contact"),
    ("B18", "B07", "contact"), ("B18", "B02", "contact"),
    ("B19", "B06", "contact"), ("B20", "B07", "contact"), ("B20", "M07a", "contact"),
    ("B13", "M01", "contact"),
    ("B14", "M05", "contact"), ("B14", "B15", "contact"), ("B15", "M01", "contact"),
    ("B14", "M01", "running"),
    # motor + coupler
    ("B08s", "M01", "contact"), ("B08s", "B08r", "contact"), ("M07c", "B08r", "contact"),
    ("M07b", "M07a", "running"), ("M07b", "M07c", "running"),
    # electronics
    ("E05", "M01", "contact"), ("E01", "E05", "contact"), ("E02", "E01", "contact"),
    ("E03", "E01", "contact"), ("E04", "E01", "contact"),
]
MATE_SET = {frozenset((a, b)) for a, b, _ in MATES}
# worm/wheel: they run with designed backlash, so their gap is below RUN_CLEAR by
# design; the mesh itself is checked by mesh_run() with both turning together.
MESH = frozenset(("B01", "B02"))

RUN_CLEAR = 0.20     # min running clearance between parts that move relative to each other

RA_AXIS = ((st.RA_X, st.RA_Y, 0.0), (0.0, 0.0, 1.0))
WORM_AXIS = ((0.0, st.WORM_Y, st.WORM_Z), (1.0, 0.0, 0.0))
PIVOT_AXIS = ((st.PIVOT_X, st.WORM_Y, 0.0), (0.0, 0.0, 1.0))


def rot_about(axis, deg) -> Location:
    (px, py, pz), (ax, ay, az) = axis
    if (ax, ay, az) == (0.0, 0.0, 1.0):
        r = Rot(0, 0, deg)
    elif (ax, ay, az) == (1.0, 0.0, 0.0):
        r = Rot(deg, 0, 0)
    else:
        raise ValueError(axis)
    return Pos(px, py, pz) * r * Pos(-px, -py, -pz)


# =============================================================================
# PARTS
# =============================================================================
@lru_cache(maxsize=1)
def parts() -> dict:
    """pid -> P, with the motor split into stator (B08s) and rotor shaft (B08r)."""
    out = {}
    for p in st.tracker_parts():
        if p.pid == "B08":
            stator, rotor = motor_split(p.shape)
            out["B08s"] = st.P("B08s", "Pancake NEMA 17 stator", stator, p.color, p.kind)
            out["B08r"] = st.P("B08r", "NEMA 17 shaft", rotor, st.STEEL, p.kind)
        else:
            out[p.pid] = p
    return out


def motor_split(shape):
    xw = st.HX / 2
    cut = st.cx(2.6, xw - 13.0, xw - 2.0, st.WORM_Y, st.WORM_Z)   # shaft beyond the boss face
    shaft = shape & cut
    stator = shape - cut
    return stator, shaft


def group_of(pid):
    return PID_GROUP[pid]


def gap(a, b) -> float:
    return a.shape.distance_to(b.shape)


def overlap(a_shape, b_shape) -> float:
    try:
        return (a_shape & b_shape).volume
    except Exception:
        return float("nan")


def bb_near(a, b, margin):
    A, B = a.bounding_box(), b.bounding_box()
    return (A.min.X - margin < B.max.X and B.min.X - margin < A.max.X and
            A.min.Y - margin < B.max.Y and B.min.Y - margin < A.max.Y and
            A.min.Z - margin < B.max.Z and B.min.Z - margin < A.max.Z)


# =============================================================================
# CHECKS
# =============================================================================
def check_solids():
    """Every part is one valid, closed solid with positive volume."""
    bad = []
    for pid, p in parts().items():
        s = p.shape
        n = len(s.solids())
        if not s.is_valid or s.volume <= 0 or (n != 1 and pid not in ("E05", "B14", "B16", "B60")):
            bad.append(dict(pid=pid, valid=s.is_valid, volume=round(s.volume, 3), solids=n))
    return bad


def check_mates():
    """Declared mates really touch (contact) or sit within a running fit."""
    P = parts()
    res = []
    for a, b, kind in MATES:
        if a not in P or b not in P:
            res.append(dict(a=a, b=b, kind=kind, ok=False, why="part missing"))
            continue
        g = gap(P[a], P[b])
        v = overlap(P[a].shape, P[b].shape)
        if kind == "contact":
            ok = g < 0.01 and v < 0.05
        else:
            ok = g <= RUNNING_MAX and v < 0.05
        res.append(dict(a=a, b=b, kind=kind, gap=round(g, 3), overlap=round(v, 3), ok=ok))
    return res


def check_clearances(moved=None, margin=RUN_CLEAR):
    """Every pair in different motion groups that is not a mate keeps >= margin gap
    (worm/wheel mesh excepted).  `moved` overrides shapes: pid -> shape."""
    P = parts()
    shapes = {pid: (moved or {}).get(pid, p.shape) for pid, p in P.items()}
    hits = []
    for a, b in combinations(sorted(P), 2):
        if group_of(a) == group_of(b):
            continue
        key = frozenset((a, b))
        if key in MATE_SET or key == MESH:
            continue
        if not bb_near(shapes[a], shapes[b], margin + 0.01):
            continue
        g = shapes[a].distance_to(shapes[b])
        if g < margin:
            hits.append(dict(a=a, b=b, gap=round(g, 3)))
    return hits


def check_static_interference():
    """No two parts overlap (worm/wheel mesh excepted)."""
    P = parts()
    hits = []
    for a, b in combinations(sorted(P), 2):
        if not bb_near(P[a].shape, P[b].shape, -0.01):
            continue
        v = overlap(P[a].shape, P[b].shape)
        if v > 0.05 or v != v:
            hits.append(dict(a=a, b=b, volume=round(v, 3)))
    return hits


def mesh_overlap():
    P = parts()
    return overlap(P["B01"].shape, P["B02"].shape)


def mesh_run(phis=(0, 40, 85, 130, 175, 220, 265, 310, 355)):
    """Turn the worm phi and the wheel -phi/100 together (the real drive) and
    measure overlap and flank gap at each step, on the real hobbed geometry."""
    import worm_drive as wd
    return wd.mesh_states(wd.generate_wheel(verbose=False), wd.worm_local(), phis)


def sweep_ra(angles):
    """Turn the RA output + wheel about the RA axis; nothing may hit the ground,
    carriage or worm group (bar the mesh)."""
    P = parts()
    rot_pids = GROUPS["ra"] | GROUPS["wheel"]
    hits = []
    for ang in angles:
        L = rot_about(RA_AXIS, ang)
        moved = {pid: L * P[pid].shape for pid in rot_pids if pid in P}
        for a in moved:
            for b, pb in P.items():
                if b in rot_pids or group_of(b).startswith("brg_ra"):
                    continue
                key = frozenset((a, b))
                if key == MESH or key in MATE_SET:
                    continue
                if not bb_near(moved[a], pb.shape, RUN_CLEAR):
                    continue
                g = moved[a].distance_to(pb.shape)
                if g < RUN_CLEAR:
                    hits.append(dict(angle=ang, a=a, b=b, gap=round(g, 3)))
    return hits


def sweep_worm(angles):
    """Spin the worm rotor about its axis inside the carriage."""
    P = parts()
    rot_pids = [p for p in GROUPS["worm"] if p in P]
    hits = []
    for ang in angles:
        L = rot_about(WORM_AXIS, ang)
        for a in rot_pids:
            sa = L * P[a].shape
            for b, pb in P.items():
                if b in GROUPS["worm"] or frozenset((a, b)) in MATE_SET or frozenset((a, b)) == MESH:
                    continue
                if not bb_near(sa, pb.shape, RUN_CLEAR):
                    continue
                g = sa.distance_to(pb.shape)
                if g < RUN_CLEAR:
                    hits.append(dict(angle=ang, a=a, b=b, gap=round(g, 3)))
    return hits


SWING_PIDS = ("carriage", "worm", "brg_worm_l", "brg_worm_r")


def carriage_shift_deg(dy_at_worm):
    """Carriage swing (deg about the pivot) that moves the worm centre dy in Y."""
    arm = st.RA_X - st.PIVOT_X          # worm centre relative to the pivot, in X
    return math.degrees(math.asin(dy_at_worm / arm))


def sweep_carriage(dys=(-0.6, -0.3, 0.3)):
    """Swing the carriage about its pivot (worm out of / into mesh) and check that
    nothing but the mesh, the pivot and the spring is hit.  Returns hits and the
    Oldham offset needed at the coupler."""
    P = parts()
    sw = {pid for g in SWING_PIDS for pid in GROUPS[g] if pid in P}
    out = []
    for dy in dys:
        L = rot_about(PIVOT_AXIS, carriage_shift_deg(dy))
        moved = {pid: L * P[pid].shape for pid in sw}
        for a, sa in moved.items():
            for b, pb in P.items():
                if b in sw or frozenset((a, b)) == MESH:
                    continue
                if b in ("B13", "B14") or (a == "M05" and b == "M01"):
                    continue          # pivot, spring, floor: the swing is about/along these
                if b == "M07b":
                    continue          # the Oldham disc slides with the hub (checked below)
                if not bb_near(sa, pb.shape, 0.05):
                    continue
                g = sa.distance_to(pb.shape)
                if g < 0.05:
                    out.append(dict(dy=dy, a=a, b=b, gap=round(g, 3)))
    hub_x = st.OLD_X0 + 2.5
    oldham_offset = max(abs(dy * (hub_x - st.PIVOT_X) / (st.RA_X - st.PIVOT_X)) for dy in dys)
    return out, oldham_offset


def retention():
    """Nudge each sub-assembly 0.05 mm along +/-axis and see whether a part it
    should bear on stops it.  A direction with nothing in the way is a free DOF."""
    P = parts()
    d = 0.10
    cases = {
        # RA cartridge (shaft, clamped stack, both bearings) against the box + lid
        "RA cartridge axial": (GROUPS["ra"] | GROUPS["wheel"] | {"B04", "B05"},
                               {"M01", "M02", "B21"}, "z"),
        # worm rotor with its two bearings against the carriage
        "worm rotor axial": (GROUPS["worm"] | {"B06", "B07"}, {"M05"}, "x"),
        # carriage on its pivot: must not lift off
        "carriage vertical": (GROUPS["carriage"], {"M01", "B13"}, "z"),
        # wheel between its PTFE washers
        "wheel axial": (GROUPS["wheel"], GROUPS["ra"], "z"),
    }
    res = {}
    for name, (mov, against, ax) in cases.items():
        mov = [p for p in mov if p in P]
        against = [p for p in against if p in P]
        blocked = {}
        for sgn in (+1, -1):
            v = [0.0, 0.0, 0.0]
            v["xyz".index(ax)] = sgn * d
            L = Pos(*v)
            hit = 0.0
            for a in mov:
                sa = L * P[a].shape
                for b in against:
                    if bb_near(sa, P[b].shape, 0):
                        hit += max(0.0, overlap(sa, P[b].shape))
            blocked[("+" if sgn > 0 else "-") + ax] = hit > 1e-3
        res[name] = blocked
    return res


def top_bearing_floats():
    """The top 6002's outer ring has room to slide down in the lid (no double location)."""
    P = parts()
    moved = Pos(0, 0, -st.TOP_FLOAT * 0.8) * P["B05"].shape
    return overlap(moved, P["M02"].shape)


def sight_path_clear():
    """The 8 mm RA bore gives a clear line of sight through the whole stack."""
    P = parts()
    rod = st.cz(3.85, -2.0, st.PLATE_Z1 + 2.0, st.RA_X, st.RA_Y)
    return [pid for pid, p in P.items() if bb_near(rod, p.shape, 0) and overlap(rod, p.shape) > 1e-3]


CONTROL_DEPTH = 10.0   # switch/LED body hanging below the lid


def control_envelopes():
    """Room under the lid for each switch/button/LED body (r + 1 mm, CONTROL_DEPTH deep)."""
    P = parts()
    res = []
    for (x, y, r) in st.LID_CONTROLS:
        env = st.cz(r + 1.0, st.HZ - CONTROL_DEPTH, st.HZ, x, y)
        hits = [pid for pid, p in P.items() if pid not in ("M02",)
                and bb_near(env, p.shape, 0) and overlap(env, p.shape) > 1e-3]
        res.append(dict(at=(x, y), hits=hits))
    return res


def usb_alignment():
    """USB-C receptacle centre vs the wall cut-out."""
    P = parts()
    bb = P["E04"].shape.bounding_box()
    cy_, cz_ = (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2
    return dict(dy=round(cy_ - st.USB_Y, 3), dz=round(cz_ - st.USB_Z, 3),
                gap_to_wall=round(st.HX / 2 - st.WALL - bb.max.X, 3))


# --- hole walls --------------------------------------------------------------
def housing_holes():
    """(name, r, x, y, z0, z1, open_end) for every blind drilled/tapped hole in
    the housing whose surrounding wall matters."""
    H = []
    for i, (x, y) in enumerate(st.LID_SCREWS):
        H.append((f"lid screw M3 #{i + 1}", 1.25, x, y, st.HZ - 10, st.HZ, "top"))
    H.append(("tripod 3/8-16", 7.94 / 2, 24, 9, 0, 9, "bottom"))
    H.append(("tripod 1/4-20", 5.1 / 2, 24, -22, 0, 9, "bottom"))
    for y in (30.0, -30.0):
        H.append((f"wedge M5 y{y:+g}", 4.2 / 2, -34, y, 0, 8, "bottom"))
    for (x, y) in st.BOARD_STANDOFFS:
        H.append((f"standoff M2.5 ({x:g},{y:g})", 1.05, x, y, st.FLOOR - 5, st.FLOOR, "top"))
    for (x, y) in getattr(st, "LID_DOWELS", ()):
        H.append((f"lid dowel ({x:g},{y:g})", st.DOWEL_R, x, y, st.HZ - st.DOWEL_DEPTH, st.HZ, "top"))
    if hasattr(st, "PIVOT_TAP_Z0"):
        H.append(("pivot screw M3", 1.25, st.PIVOT_X, st.WORM_Y, st.PIVOT_TAP_Z0, st.FLOOR, "top"))
    return H


def hole_walls(min_wall=1.0):
    """At least min_wall of material all round each blind hole and past its bottom."""
    solid = parts()["M01"].shape
    res = []
    for name, r, x, y, z0, z1, open_end in housing_holes():
        ring = st.cz(r + min_wall, z0, z1, x, y) - st.cz(r, z0 - 1, z1 + 1, x, y)
        cap = st.cz(r + min_wall, z1, z1 + min_wall, x, y) if open_end == "bottom" \
            else st.cz(r + min_wall, z0 - min_wall, z0, x, y)
        env = ring + cap
        missing = env.volume - overlap(env, solid)
        res.append(dict(hole=name, missing_mm3=round(missing, 3), ok=missing < 0.05))
    return res


# =============================================================================
# ENGINEERING
# =============================================================================
# Load case: 2 kg camera + lens, centre of mass 40 mm off the RA axis (badly
# balanced) and 90 mm out along it from the output plate.
PAYLOAD_KG = 2.0
PAYLOAD_OFFSET = 0.040     # m, perpendicular to RA -> torque on the wheel
PAYLOAD_LEVER = 0.090      # m, from the output plate along RA -> bending
G = 9.81
MU_WORM = 0.10             # steel worm / bronze wheel, greased
MU_CLUTCH = 0.25           # vulcanised fibre on aluminium/bronze, dry (0.2-0.3)
MU_THREAD = 0.15
KNOB_HAND_NM = (1.0, 2.0)  # finger torque on a 40 mm knurled knob
MOTOR_HOLD_NM = 0.13       # pancake NEMA17 (17HS4023 class) at rated current
RUN_CURRENT = 0.7          # TMC2209 run current fraction
B6002_C0, B6002_C = 2850.0, 5850.0
B685_C0, B685_C = 280.0, 715.0
SPRING = dict(d=0.6, D=3.4, n=6, G=79e3, free=15.0)   # music wire, mm
YIELD = {"416": 275e6, "6061": 240e6, "bronze": 150e6, "steel_pin": 600e6}


def engineering() -> dict:
    E = {}
    W = PAYLOAD_KG * G
    T_wheel = W * PAYLOAD_OFFSET
    M_bend = W * PAYLOAD_LEVER
    rw = st.WHEEL_PD / 2 / 1000
    E["wheel_torque_Nm"] = T_wheel
    # worm geometry
    lead = math.pi * st.MOD
    lam = math.atan(lead / (math.pi * st.WORM_PD))
    phi = math.atan(MU_WORM / math.cos(math.radians(20)))
    eta = math.tan(lam) / math.tan(lam + phi)
    E["worm_lead_angle_deg"] = math.degrees(lam)
    E["worm_friction_angle_deg"] = math.degrees(phi)
    E["worm_self_locking"] = lam < phi
    E["worm_efficiency"] = eta
    Ft = T_wheel / rw                                    # tangential on wheel = axial on worm
    Fr = Ft * math.tan(math.radians(20)) / math.cos(lam)  # separating
    E["mesh_tangential_N"] = Ft
    E["mesh_separating_N"] = Fr
    T_motor = T_wheel / (st.Z_WHEEL * eta)
    avail = MOTOR_HOLD_NM * RUN_CURRENT
    E["motor_torque_needed_Nm"] = T_motor
    E["motor_torque_margin"] = avail / T_motor
    # Lewis bending on a wheel tooth (bronze), form factor for worm wheels ~0.3
    sig = Ft / (st.FACE_W / 1000 * st.MOD / 1000 * 0.30)
    E["wheel_tooth_stress_MPa"] = sig / 1e6
    E["wheel_tooth_SF"] = YIELD["bronze"] / sig
    # RA bearings: bending moment reacted by the two 6002s
    z_bot = (st.BOT_SEAT_Z0 + st.BOSS_TOP) / 2
    z_top = st.TOP_BRG_Z0 + st.B6002[2] / 2
    span = (z_top - z_bot) / 1000
    lever_top = (st.PLATE_Z1 - z_top) / 1000 + PAYLOAD_LEVER
    F_top = W * (lever_top + span) / span
    F_bot = W * lever_top / span
    E["ra_bearing_span_mm"] = span * 1000
    E["ra_bearing_top_N"] = F_top
    E["ra_bearing_bot_N"] = F_bot
    E["ra_bearing_static_SF"] = B6002_C0 / max(F_top, F_bot)
    # shaft: worst section is the 12 mm spigot (8 mm bore) at the output plate
    D, d = 12.0, 8.0
    Zs = math.pi * (D ** 4 - d ** 4) / (32 * D) / 1e9      # m^3
    sig_s = M_bend / Zs
    E["shaft_spigot_bending_MPa"] = sig_s / 1e6
    E["shaft_spigot_SF_6061"] = YIELD["6061"] / sig_s
    # cross pin: torque carried in double shear at the spigot OD
    A_pin = math.pi * 1.5 ** 2 / 1e6
    F_pin = T_wheel / (D / 2 / 1000)
    tau = F_pin / (2 * A_pin)
    E["cross_pin_shear_MPa"] = tau / 1e6
    E["cross_pin_SF"] = 0.577 * YIELD["steel_pin"] / tau
    # clutch: two friction-washer faces at their mean radius; knob = M15x1 ring nut
    rm = (12.0 + 7.6) / 2 / 1000
    F_need = T_wheel / (2 * MU_CLUTCH * rm)
    K = 0.20                        # nut factor, M15x1 greased
    F_hand = [t / (K * 0.015) for t in KNOB_HAND_NM]
    T_slip = [2 * MU_CLUTCH * f * rm for f in F_hand]
    E["clutch_axial_needed_N"] = F_need
    E["clutch_axial_from_hand_N"] = F_hand
    E["clutch_slip_torque_Nm"] = T_slip
    E["clutch_margin_at_light_hand"] = T_slip[0] / T_wheel
    E["clutch_holds_payload"] = T_slip[0] >= 1.5 * T_wheel
    # worm bearings: axial thrust Ft shared by one 685, radial ~ Fr + spring
    E["worm_bearing_axial_SF"] = 0.5 * B685_C0 / Ft
    # mesh preload spring
    sp = SPRING
    k = sp["G"] * sp["d"] ** 4 / (8 * sp["D"] ** 3 * sp["n"])
    installed = sp["free"] - 12.5
    F_spring = k * installed
    arm_spring = abs(st.SPRING_X - st.PIVOT_X)
    arm_worm = abs(st.RA_X - st.PIVOT_X)
    F_mesh = F_spring * arm_spring / arm_worm
    E["spring_rate_N_per_mm"] = k
    E["spring_force_N"] = F_spring
    E["spring_mesh_force_N"] = F_mesh
    E["spring_vs_separating"] = F_mesh / Fr
    E["spring_solid_length_mm"] = (sp["n"] + 2) * sp["d"]
    # pivot geometry: axial worm thrust must not open the mesh
    # drive numbers
    E["ra_arcsec_per_ustep"] = 1296000 / (200 * 64 * st.Z_WHEEL)
    E["sidereal_ustep_hz"] = 200 * 64 * st.Z_WHEEL / 86164.1
    E["worm_period_s"] = 86164.1 / st.Z_WHEEL
    # mesh geometry
    ra2 = st.WHEEL_PD / 2 + st.MOD
    ra1 = st.WORM_PD / 2 + st.MOD
    a = st.CENTER_DIST
    E["center_distance_mm"] = a
    E["worm_contact_length_mm"] = 2 * math.sqrt(max(0.0, ra2 ** 2 - (a - ra1) ** 2))
    E["worm_length_mm"] = st.WORM_LEN
    return E


def mass_properties():
    P = parts()
    dens = {"6061": 2.70, "416": 7.75, "bronze": 8.8, "Delrin": 1.41, "steel": 7.85}
    tot, mx, my, mz = 0.0, 0.0, 0.0, 0.0
    rows = []
    for pid, p in P.items():
        mat = p.material or ""
        if "Delrin" in mat:
            rho = dens["Delrin"]
        elif "bronze" in mat.lower() or pid == "B01":
            rho = dens["bronze"]
        elif "416" in mat or pid.startswith("B"):
            rho = dens["steel"]
        elif pid.startswith("E"):
            rho = 1.8
        else:
            rho = dens["6061"]
        if pid == "B08s":
            m = 150.0            # pancake NEMA17 catalogue mass
        else:
            m = p.shape.volume / 1000 * rho
        c = p.shape.center()
        tot += m
        mx += m * c.X
        my += m * c.Y
        mz += m * c.Z
        rows.append((pid, round(m, 1)))
    return dict(total_g=round(tot, 1), com=(round(mx / tot, 1), round(my / tot, 1), round(mz / tot, 1)),
                com_off_ra_mm=round(math.hypot(mx / tot - st.RA_X, my / tot - st.RA_Y), 1),
                parts=sorted(rows, key=lambda r: -r[1]))


def main():
    rep = dict(engineering=engineering(), mass=mass_properties())
    print(json.dumps(rep, indent=2, default=str))


if __name__ == "__main__":
    main()
