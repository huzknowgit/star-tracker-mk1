"""
Tracker Mk1 (Rev C, 200 mm build) + auto polar align wedge -- parametric build123d model.

Units: millimetres.  Run:  .venv\\Scripts\\python cad\\star_tracker.py

Frames used in this file
  TRACKER  housing bottom-centre = origin, +Z = RA axis direction (lid side),
           +X = motor side, -Y = worm side.
  BASE     wedge base bottom-centre = origin (sits on tripod), +Z up, -X = north
           (towards the pole), azimuth pivot on the Z axis.
  AZ       azimuth plate; BASE rotated about Z by the azimuth angle.
  SEAT     seat plate; origin on the altitude hinge pin, +X along the plate,
           +Z = plate normal = RA axis.  Tilt = 90 deg - latitude.
  ALTMOTOR origin on the altitude-motor trunnion pivot, +Z along the lead screw.
  NUT      origin on the nut-trunnion pivot, +Z along the lead screw.

Everything that comes from the worm set you buy (centre distance, bores, face
width) is a named parameter at the top.  Change it when the real set arrives.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass
from itertools import combinations
from pathlib import Path

from build123d import (Align, Box, Circle, Color, Compound, Cylinder, Face, Helix,
                       Location, Part, Polygon, Pos, Rectangle, RectangleRounded,
                       Rot, Sphere, Vector, Wire, export_step, export_stl, extrude,
                       sweep)

import worm_drive as wd  # noqa: E402  (worm, hobbed wheel, hob: cad/worm_drive.py)

MIN3 = (Align.MIN, Align.MIN, Align.MIN)
CCM = (Align.CENTER, Align.CENTER, Align.MIN)

# =============================================================================
# PARAMETERS
# =============================================================================
# --- worm set (bought, matched pair): module 0.5, 100:1, single-start --------
# Modelled in cad/worm_drive.py (DIN 3975 ZA worm, hobbed-envelope wheel). Measure the
# bought set and update the parameters there.
MOD = wd.M                               # 0.5 axial module
Z_WHEEL = wd.Z2                          # 100
WHEEL_PD = wd.D2                         # 50 reference diameter
WORM_PD = wd.D1                          # 10
CENTER_DIST = wd.A                       # 30
FACE_W = wd.B2                           # wheel face width
WHEEL_BORE = wd.WHEEL_BORE               # bore for the M06 bronze bushing
WORM_LEN = wd.L1
WORM_BORE = wd.WORM_BORE

# --- bearings (d, D, B) -----------------------------------------------------
B6002 = (15.0, 32.0, 9.0)
B685 = (5.0, 11.0, 5.0)

# --- housing M01 ------------------------------------------------------------
HX, HY, HZ = 95.0, 85.0, 48.0
WALL = 6.0
FLOOR = 10.0
R_OUT, R_IN = 5.0, 4.0
RA_X, RA_Y = -7.5, 9.0                   # RA axis position in the box
WORM_Y = RA_Y - CENTER_DIST              # -21
WORM_Z = 29.0                            # worm axis = wheel mid-plane
BOSS_R = 20.0                            # bearing boss around the RA axis

# --- RA stack heights (TRACKER Z) -------------------------------------------
NUT_Z0 = 3.0                             # M14x1 preload nut, Z 3..8
BOT_SEAT_Z0 = 8.0                        # bottom 6002, Z 8..17
BOSS_TOP = BOT_SEAT_Z0 + B6002[2]        # 17 = bottom bearing top = shaft shoulder
CIRCLIP_T, CIRCLIP_GROOVE = 1.2, 1.3     # DIN 472 32 mm internal ring over the bottom 6002
CIRCLIP_R0, CIRCLIP_R1 = 13.6, 16.85     # ring bore / groove radius
BOSS_Z1 = BOSS_TOP + CIRCLIP_GROOVE + 1.2   # 19.5, housing boss top
PTFE_T = 0.5                             # clutch friction washers (vulcanised fibre)
WHEEL_Z0 = WORM_Z - FACE_W / 2           # 26
WHEEL_Z1 = WORM_Z + FACE_W / 2           # 32
SHOULDER_Z1 = WHEEL_Z0 - PTFE_T          # 25.5
SPACER_Z0 = WHEEL_Z1 + PTFE_T            # 32.5
LID_T = 8.0
LID_Z0, LID_Z1 = HZ, HZ + LID_T          # 48..56
LID_BOSS_H = 4.0
LID_BOSS_Z1 = LID_Z1 + LID_BOSS_H        # 60
TOP_BRG_Z0 = LID_BOSS_Z1 - B6002[2]      # 51
TOP_FLOAT = 0.3                          # top 6002 floats axially: no ledge under its outer ring
WASHER_Z1 = LID_BOSS_Z1 + 1.0            # 61
KNOB_Z0, KNOB_Z1 = WASHER_Z1, WASHER_Z1 + 7.0   # 61..68
SPIGOT_Z1 = KNOB_Z1 + 6.0                # 74
PLATE_Z0, PLATE_Z1 = KNOB_Z1 + 1.0, KNOB_Z1 + 13.0  # 69..81
CROSS_PIN_Z = 71.5
DRIVE_PIN_R0 = 4.1                       # two radial pins stop short of the 8 mm sight bore

# --- worm carriage M05 ------------------------------------------------------
PIVOT_X = 31.5                           # pivot at the motor end: the Oldham sees ~no offset
PIVOT_TAP_Z0 = FLOOR - 6.0               # M3 shoulder screw tap, z 4..10
PIVOT_HOLE_R = 2.0                       # carriage bore: 4 H7, reamed, close fit on the 4 mm shoulder
CAR_X0, CAR_X1 = -37.0, 35.5
CAR_Y0, CAR_Y1 = -29.0, -13.0
CAR_BASE_Z1 = FLOOR + 6.0                # 16
UPRIGHTS = ((-28.0, -22.0), (20.3, 26.3))
UPRIGHT_Z1 = WORM_Z + 8.5                # 3 mm of metal over the 685 counterbores
BRG_X = ((-28.0, -23.0), (21.3, 26.3))   # 685s, counterbored from outside against 1 mm shoulders
BRG_SHOULDER_R = 4.25                    # 8.5 through: bears on the outer ring only
WORM_X0 = RA_X - WORM_LEN / 2            # -15.5
WORM_SHAFT = (-34.0, 31.0)
SPRING_X, SPRING_Z = -32.0, 13.0         # mesh preload spring + set screw (free end of the carriage)

# --- motor + Oldham coupler M07 ---------------------------------------------
PANCAKE_L = 25.0
OLD_X0 = 27.0                            # hub 1 start
OLD_SLOT_W = 3.0                         # hub slots, +0.02/0
OLD_TONGUE_W = 2.97                      # disc tongues, 3.0 -0.02/-0.04: 0.02-0.06 total play

# --- lid / electronics ------------------------------------------------------
LID_SCREWS = ((-43.5, 38.5), (-43.5, -38.5), (43.5, 38.5), (44.5, 6.0), (15.0, -39.5))
LID_CONTROLS = ((22.0, -2.0, 3.1),       # N/S toggle
                (32.0, -3.0, 3.5),       # rate button
                (32.0, -13.0, 3.5),      # rewind button
                (14.0, -6.0, 1.5))       # LED
BOARD = (19.5, 40.5, 0.5, 34.5)          # perfboard x0,x1,y0,y1
BOARD_Z0 = 22.0
BOARD_STANDOFFS = ((21.5, 2.5), (38.5, 2.5), (21.5, 32.5), (38.5, 32.5))
USB_Y, USB_Z = 30.75, 25.2
LID_DOWELS = ((-44.5, -12.0), (28.0, 39.5))   # 2 x 3 m6 dowels in the wall tops: locate the lid
DOWEL_R, DOWEL_DEPTH, DOWEL_L = 1.5, 6.0, 10.0

# --- wedge -------------------------------------------------------------------
LAT_MIN, LAT_MAX = 20.0, 60.0
AZ_RANGE = 8.0
BASE_T = 16.0
AZ_Z0 = BASE_T + 0.5                     # PTFE washer under the az plate
AZ_T = 10.0
AZ_Z1 = AZ_Z0 + AZ_T                     # 26.5
PIN_X = -20.0                            # altitude hinge pin (north end)
PIN_Z = AZ_Z1 + 10.0                     # 36.5
SEAT_T = 12.0                            # seat plate, hinge pin at mid-thickness
SEAT_W = 95.0
SEAT_U1 = 150.0
TRACKER_U = 60.0                         # tracker housing centre along the seat
ALT_AX, ALT_AZ = 85.0, 10.0              # alt motor trunnion pivot, from hinge pin
NUT_D, NUT_E = 140.0, 21.0               # nut trunnion: along plate / below plate
T8_LEAD, T8_LEN = 2.0, 100.0
ALT_COUPLER = (33.5, 47.5)               # rigid coupler, ALTMOTOR z
ALT_SCREW = (39.5, 39.5 + T8_LEN)        # T8 screw, ALTMOTOR z
AZ_ARM = 118.0                           # az push point radius
AZ_DRV_Z = 40.0                          # az screw height
AZ_GUIDE_X = 132.0
AZ_M5_PITCH = 0.8
USTEPS = 200 * 16                        # alt/az drivers at 16 microsteps

# --- colours ---------------------------------------------------------------
ALU = Color(0.80, 0.82, 0.85)
ALU2 = Color(0.66, 0.69, 0.73)
ANOD = Color(0.16, 0.17, 0.19)
BRONZE = Color(0.74, 0.54, 0.29)
BRASS = Color(0.86, 0.71, 0.32)
STEEL = Color(0.52, 0.54, 0.57)
BEARING = Color(0.62, 0.64, 0.68)
MOTOR = Color(0.10, 0.10, 0.11)
PTFE = Color(0.94, 0.94, 0.91)
DELRIN = Color(0.93, 0.92, 0.86)
PCB = Color(0.08, 0.42, 0.20)
CHIP = Color(0.12, 0.20, 0.45)
SPRING = Color(0.72, 0.16, 0.12)


# =============================================================================
# PRIMITIVES
# =============================================================================
def box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN3)


def rbox(x0, x1, y0, y1, z0, z1, r) -> Part:
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * extrude(
        RectangleRounded(x1 - x0, y1 - y0, r), z1 - z0)


def cz(r, z0, z1, x=0.0, y=0.0) -> Part:
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=CCM)


def cx(r, x0, x1, y=0.0, z=0.0) -> Part:
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=CCM)


def cy(r, y0, y1, x=0.0, z=0.0) -> Part:
    y0, y1 = min(y0, y1), max(y0, y1)
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=CCM)


def tube_z(ro, ri, z0, z1, x=0.0, y=0.0) -> Part:
    return cz(ro, z0, z1, x, y) - cz(ri, z0 - 1, z1 + 1, x, y)


def bearing_z(d, D, B) -> Part:
    """Deep-groove bearing on +Z from z=0, with shallow seal grooves."""
    b = tube_z(D / 2, d / 2, 0, B)
    r1, r2 = d / 2 + (D - d) * 0.27, D / 2 - (D - d) * 0.2
    b -= tube_z(r2, r1, -1, 0.3) + tube_z(r2, r1, B - 0.3, B + 1)
    return b


def on_x(shape: Part, x0, y, z) -> Part:
    """Move a part built along +Z (from z=0) onto an X axis starting at x0."""
    return Pos(x0, y, z) * Rot(0, 90, 0) * shape


def on_y(shape: Part, y0, x, z) -> Part:
    return Pos(x, y0, z) * Rot(-90, 0, 0) * shape


def spring_z(od, wire, length, turns) -> Part:
    """Helical compression spring on +Z from z=0 (tube fallback)."""
    r = od / 2 - wire / 2
    try:
        path = Helix(pitch=(length - wire) / turns, height=length - wire, radius=r,
                     center=(0, 0, wire / 2))
        prof = Pos(r, 0, wire / 2) * Rot(90, 0, 0) * Circle(wire / 2)
        s = sweep(prof, path=path, is_frenet=True)
        if s.volume > 0:
            return s
    except Exception:
        pass
    return tube_z(od / 2, od / 2 - wire, 0, length)


def nema17(body_len, shaft_len) -> Part:
    """NEMA 17: mounting face at z=0, body towards -z, boss + shaft towards +z."""
    h, c = 42.3 / 2, 4.0
    pts = [(h - c, -h), (h, -h + c), (h, h - c), (h - c, h),
           (-h + c, h), (-h, h - c), (-h, -h + c), (-h + c, -h)]
    m = Pos(0, 0, -body_len) * extrude(Polygon(*pts), body_len)
    m -= tube_z(h + 1, h - 0.6, -body_len + 8, -body_len + 8.8)      # end-cap line
    m -= tube_z(h + 1, h - 0.6, -8.8, -8)
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            m -= cz(1.25, -4.5, 0.1, dx, dy)
    m += cz(11.0, 0, 2.0)
    m += cz(2.5, 2.0, shaft_len)
    return m


def arc_slot(R, half_deg, width, z0, z1, centre_deg=90.0) -> Part:
    n = 16
    a0, a1 = centre_deg - half_deg, centre_deg + half_deg
    out, inn = [], []
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        out.append(((R + width / 2) * math.cos(a), (R + width / 2) * math.sin(a)))
        inn.append(((R - width / 2) * math.cos(a), (R - width / 2) * math.sin(a)))
    s = Pos(0, 0, z0) * extrude(Polygon(*(out + inn[::-1])), z1 - z0)
    for a in (a0, a1):
        ar = math.radians(a)
        s += cz(width / 2, z0, z1, R * math.cos(ar), R * math.sin(ar))
    return s


# =============================================================================
# TRACKER PARTS (TRACKER frame)
# =============================================================================
def m01_housing() -> Part:
    h = rbox(-HX / 2, HX / 2, -HY / 2, HY / 2, 0, HZ, R_OUT)
    h -= rbox(-HX / 2 + WALL, HX / 2 - WALL, -HY / 2 + WALL, HY / 2 - WALL, FLOOR, HZ + 1, R_IN)
    h += cz(BOSS_R, FLOOR - 0.01, BOSS_Z1, RA_X, RA_Y)                   # bearing boss
    h -= cz(B6002[1] / 2, BOT_SEAT_Z0, BOSS_Z1 + 1, RA_X, RA_Y)           # 6002 seat
    h -= cz(CIRCLIP_R1, BOSS_TOP, BOSS_TOP + CIRCLIP_GROOVE, RA_X, RA_Y)  # circlip groove
    h -= cz(14.0, -1, BOT_SEAT_Z0 + 0.01, RA_X, RA_Y)                    # nut recess / sight path
    h -= cz(1.25, PIVOT_TAP_Z0, FLOOR + 1, PIVOT_X, WORM_Y)              # M3 pivot shoulder screw
    xw = HX / 2                                                          # motor face (+X wall)
    h -= cx(11.25, xw - 2.2, xw + 1, WORM_Y, WORM_Z)
    h -= cx(4.5, xw - WALL - 1, xw + 1, WORM_Y, WORM_Z)
    for dy in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            h -= cx(1.7, xw - WALL - 1, xw + 1, WORM_Y + dy, WORM_Z + dz)
    h -= cy(2.1, -HY / 2 - 1, -HY / 2 + WALL + 1, SPRING_X, SPRING_Z)    # M5 preload set screw
    h -= box(xw - WALL - 1, xw + 1, USB_Y - 2.8, USB_Y + 2.8, USB_Z - 1.7, USB_Z + 1.7)  # USB-C
    h -= cx(1.7, xw - WALL - 1, xw + 1, USB_Y - 2.8, USB_Z) + cx(1.7, xw - WALL - 1, xw + 1, USB_Y + 2.8, USB_Z)
    for (x, y) in LID_SCREWS:                                            # M3 lid screws
        h -= cz(1.25, HZ - 10, HZ + 1, x, y)
    for (x, y) in LID_DOWELS:                                            # lid dowels, press
        h -= cz(DOWEL_R, HZ - DOWEL_DEPTH, HZ + 1, x, y)
    h -= cz(7.94 / 2, -1, 9, 24, 9)                                      # 3/8"-16 tap drill
    h -= cz(5.1 / 2, -1, 9, 24, -22)                                     # 1/4"-20 tap drill
    for y in (30.0, -30.0):
        h -= cz(4.2 / 2, -1, 8, -34, y)                                  # M5 wedge bolts
    for (x, y) in BOARD_STANDOFFS:
        h -= cz(1.05, FLOOR - 5, FLOOR + 1, x, y)                        # M2.5 standoffs
    return h


def m02_lid() -> Part:
    l = rbox(-HX / 2, HX / 2, -HY / 2, HY / 2, LID_Z0, LID_Z1, R_OUT)
    l += cz(21.0, LID_Z1 - 0.01, LID_BOSS_Z1, RA_X, RA_Y)
    l -= cz(B6002[1] / 2, TOP_BRG_Z0 - TOP_FLOAT, LID_BOSS_Z1 + 1, RA_X, RA_Y)
    l -= cz(14.0, LID_Z0 - 1, TOP_BRG_Z0 - TOP_FLOAT + 0.01, RA_X, RA_Y)
    for (x, y) in LID_SCREWS:
        l -= cz(1.7, LID_Z0 - 1, LID_Z1 + 1, x, y)
        l -= cz(3.0, LID_Z1 - 3.2, LID_Z1 + 1, x, y)
    for (x, y) in LID_DOWELS:                                            # dowels, slip fit
        l -= cz(DOWEL_R, LID_Z0 - 1, LID_Z1 + 1, x, y)
    for (x, y, r) in LID_CONTROLS:
        l -= cz(r, LID_Z0 - 1, LID_Z1 + 1, x, y)
    return l


def m03_ra_shaft() -> Part:
    x, y = RA_X, RA_Y
    s = cz(7.0, NUT_Z0, BOT_SEAT_Z0, x, y)              # M14x1 preload thread
    s += cz(7.5, BOT_SEAT_Z0, BOSS_TOP, x, y)           # bottom journal
    s += cz(9.5, BOSS_TOP, SHOULDER_Z1, x, y)           # wheel shoulder
    s += cz(7.5, SHOULDER_Z1, KNOB_Z1, x, y)            # journal + M15x1 knob thread
    s += cz(6.0, KNOB_Z1, SPIGOT_Z1, x, y)              # output-plate spigot
    s -= cz(4.0, NUT_Z0 - 1, SPIGOT_Z1 + 1, x, y)       # 8 mm sight bore
    s -= cy(1.5, y - 10, y + 10, x, CROSS_PIN_Z)        # 3 mm cross pin
    return s


def m03b_spacer() -> Part:
    return tube_z(10.0, 7.6, SPACER_Z0, TOP_BRG_Z0, RA_X, RA_Y)


def m04_output_plate() -> Part:
    x, y = RA_X, RA_Y
    p = cz(25.0, PLATE_Z0, PLATE_Z1, x, y)
    p -= cz(6.0, PLATE_Z0 - 1, SPIGOT_Z1, x, y)          # spigot counterbore
    p -= cz(7.94 / 2, PLATE_Z0 - 1, PLATE_Z1 + 1, x, y)  # 3/8"-16 tap = sight line
    p -= cy(1.5, y - 26, y + 26, x, CROSS_PIN_Z)
    p -= tube_z(30, 24.2, PLATE_Z1 - 0.8, PLATE_Z1 + 1, x, y)   # edge relief
    return p


def m04b_clutch_knob() -> Part:
    n, ro, ri = 36, 20.0, 19.0
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        for da, r in ((-0.30, ro), (0.30, ro), (0.5, ri)):
            aa = a + da * 2 * math.pi / n
            pts.append((RA_X + r * math.cos(aa), RA_Y + r * math.sin(aa)))
    k = Pos(0, 0, KNOB_Z0) * extrude(Polygon(*pts), KNOB_Z1 - KNOB_Z0)
    k -= cz(7.5, KNOB_Z0 - 1, KNOB_Z1 + 1, RA_X, RA_Y)  # M15x1 thread
    return k


def m05_worm_carriage() -> Part:
    c = box(CAR_X0, CAR_X1, CAR_Y0, CAR_Y1, FLOOR, CAR_BASE_Z1)
    for (u0, u1) in UPRIGHTS:
        c += box(u0, u1, -28.5, -13.5, CAR_BASE_Z1 - 0.01, UPRIGHT_Z1)
    c -= cx(BRG_SHOULDER_R, -40, 30, WORM_Y, WORM_Z)     # 8.5 line bore
    c -= cx(B685[1] / 2, BRG_X[0][0] - 1, BRG_X[0][1], WORM_Y, WORM_Z)   # 685 counterbores
    c -= cx(B685[1] / 2, BRG_X[1][0], BRG_X[1][1] + 1, WORM_Y, WORM_Z)
    c -= cz(PIVOT_HOLE_R, FLOOR - 1, CAR_BASE_Z1 + 1, PIVOT_X, WORM_Y)
    c -= cy(2.5, CAR_Y0 - 1, CAR_Y0 + 4, SPRING_X, SPRING_Z)
    return c


def m06_clutch_bushing() -> Part:
    return tube_z(WHEEL_BORE / 2, 7.5, WHEEL_Z0, WHEEL_Z1, RA_X, RA_Y)


def m07_oldham() -> tuple[Part, Part, Part]:
    y, z, r = WORM_Y, WORM_Z, 6.0
    x0 = OLD_X0
    hub1 = cx(r, x0, x0 + 5, y, z) - cx(2.5, x0 - 1, x0 + 6, y, z)
    sw, tw = OLD_SLOT_W / 2, OLD_TONGUE_W / 2
    hub1 -= box(x0 + 3.8, x0 + 5.1, y - 7, y + 7, z - sw, z + sw)          # slot along Y
    hub1 -= cz(1.25, z, z + r + 1, x0 + 1.9, y)                             # M3 set screw, radial +Z
    a, b = x0 + 5.2, x0 + 6.8
    disc = cx(r, a, b, y, z)
    disc += box(a - 1.0, a, y - 7, y + 7, z - tw, z + tw) & cx(r, a - 1.0, a, y, z)
    disc += box(b, b + 1.0, y - tw, y + tw, z - 7, z + 7) & cx(r, b, b + 1.0, y, z)
    h0 = b + 0.2
    hub2 = cx(r, h0, h0 + 5, y, z) - cx(2.5, h0 - 1, h0 + 6, y, z)
    hub2 -= box(h0 - 0.1, h0 + 1.2, y - sw, y + sw, z - 7, z + 7)          # slot along Z
    hub2 -= cy(1.25, y, y + r + 1, h0 + 3.1, z)                             # M3 set screw, radial +Y
    return hub1, disc, hub2


def worm_wheel() -> Part:
    """Hobbed wheel from worm_drive.py, placed on the RA axis."""
    return Pos(RA_X, RA_Y, WORM_Z) * wd.generate_wheel(verbose=False)


def worm_wheel_placeholder() -> Part:
    m, N = MOD, Z_WHEEL
    rp, rt, rr = m * N / 2, m * N / 2 + m, m * N / 2 - 1.25 * m
    ta = math.tan(math.radians(20))
    hwp = math.pi * m / 4
    hwt, hwr = hwp - m * ta, hwp + 1.25 * m * ta
    pts = []
    for k in range(N):
        c = 2 * math.pi * k / N
        for r, hw, sgn in ((rr, hwr, -1), (rt, hwt, -1), (rt, hwt, 1), (rr, hwr, 1)):
            a = c + sgn * hw / r
            pts.append((RA_X + r * math.cos(a), RA_Y + r * math.sin(a)))
    w = Pos(0, 0, WHEEL_Z0) * extrude(Polygon(*pts), FACE_W)
    w -= cz(WHEEL_BORE / 2, WHEEL_Z0 - 1, WHEEL_Z1 + 1, RA_X, RA_Y)
    w -= tube_z(rr - 2.0, WHEEL_BORE / 2 + 3.0, WHEEL_Z1 - 1.0, WHEEL_Z1 + 1, RA_X, RA_Y)  # web recess
    w -= tube_z(rr - 2.0, WHEEL_BORE / 2 + 3.0, WHEEL_Z0 - 1, WHEEL_Z0 + 1.0, RA_X, RA_Y)
    return w


def worm_placed() -> Part:
    """ZA worm from worm_drive.py on the worm axis, phase 0 (meshes with the wheel)."""
    return Pos(RA_X, RA_Y, WORM_Z) * wd.to_worm_axis(wd.worm_local())


def worm() -> Part:
    """Single-start worm along +Z from z=0 (later turned onto the X axis)."""
    m, L = MOD, WORM_LEN
    lead = math.pi * m
    rp = WORM_PD / 2
    rt, rr = rp + m, rp - 1.25 * m
    ta = math.tan(math.radians(20))
    hwp = math.pi * m / 4
    hwt, hwr = hwp - m * ta, hwp + 1.25 * m * ta
    core = cz(rr, 0, L)
    thread = None
    try:
        ext = 2 * lead
        r0 = rr - 0.3
        path = Helix(pitch=lead, height=L + 2 * ext, radius=r0, center=(0, 0, -ext))
        hw0 = hwr + 0.3 * ta
        prof = [(r0, -hw0), (rt, -hwt), (rt, hwt), (r0, hw0)]
        face = Face(Wire.make_polygon([Vector(px, 0, pz - ext) for px, pz in prof], close=True))
        t = sweep(face, path=path, is_frenet=True)
        t = t & cz(rt + 1, 0, L)
        if t.volume > 1:
            thread = t
    except Exception as exc:  # pragma: no cover - geometry kernel fallback
        print("  worm sweep failed, using ring approximation:", exc)
    if thread is None:  # rings fallback
        thread = None
        for k in range(int(L / lead) + 1):
            zc = (k + 0.5) * lead
            ring = tube_z(rt, rr - 0.2, zc - hwt, zc + hwt)
            thread = ring if thread is None else thread + ring
        thread = thread & cz(rt + 1, 0, L)
    w = core + thread
    w -= cz(WORM_BORE / 2, -1, L + 1)
    return w


def tracker_parts() -> list["P"]:
    hub1, disc, hub2 = m07_oldham()
    x, y = RA_X, RA_Y
    parts = [
        P("M01", "Housing", m01_housing(), ALU, "machined", "6061-T6"),
        P("M02", "Lid", m02_lid(), ALU, "machined", "6061-T6"),
        P("M03", "RA shaft", m03_ra_shaft(), STEEL, "machined", "416 SS or 6061"),
        P("M03b", "Clutch spacer sleeve", m03b_spacer(), ALU2, "machined", "6061-T6"),
        P("M04", "Output plate", m04_output_plate(), ANOD, "machined", "6061-T6"),
        P("M04b", "Clutch knob", m04b_clutch_knob(), ANOD, "machined", "6061-T6"),
        P("M05", "Worm carriage", m05_worm_carriage(), ALU2, "machined", "6061-T6"),
        P("M06", "Clutch bushing", m06_clutch_bushing(), BRONZE, "machined", "SAE 841 bronze"),
        P("M07a", "Oldham hub, worm side", hub1, ALU2, "machined", "6061-T6"),
        P("M07b", "Oldham disc", disc, DELRIN, "machined", "Delrin"),
        P("M07c", "Oldham hub, motor side", hub2, ALU2, "machined", "6061-T6"),
        # bought
        P("B01", "Worm wheel m0.5 100T", worm_wheel(), BRONZE, "bought"),
        P("B02", "Worm m0.5 single start", worm_placed(), STEEL, "bought"),
        P("B03", "Worm shaft 5 mm", cx(2.5, *WORM_SHAFT, WORM_Y, WORM_Z), STEEL, "bought"),
        P("B04", "6002-2RS bearing (bottom)", Pos(x, y, BOT_SEAT_Z0) * bearing_z(*B6002), BEARING, "bought"),
        P("B05", "6002-2RS bearing (top)", Pos(x, y, TOP_BRG_Z0) * bearing_z(*B6002), BEARING, "bought"),
        P("B06", "685-2RS bearing (left)", on_x(bearing_z(*B685), BRG_X[0][0], WORM_Y, WORM_Z), BEARING, "bought"),
        P("B07", "685-2RS bearing (right)", on_x(bearing_z(*B685), BRG_X[1][0], WORM_Y, WORM_Z), BEARING, "bought"),
        P("B08", "Pancake NEMA 17 (25 mm)",
          Pos(HX / 2, WORM_Y, WORM_Z) * Rot(0, -90, 0) * nema17(PANCAKE_L, 12.0), MOTOR, "bought"),
        P("B09", "Clutch friction washer (below wheel)", tube_z(12, 7.6, SHOULDER_Z1, WHEEL_Z0, x, y), PTFE, "bought"),
        P("B10", "Clutch friction washer (above wheel)", tube_z(12, 7.6, WHEEL_Z1, SPACER_Z0, x, y), PTFE, "bought"),
        P("B11", "Thrust washer 15x19x1", tube_z(9.5, 7.6, LID_BOSS_Z1, WASHER_Z1, x, y), STEEL, "bought"),
        P("B12", "M14x1 slotted preload nut", preload_nut(), STEEL, "bought"),
        P("B13", "Pivot shoulder screw M3, 4x6 shoulder", pivot_screw(), STEEL, "bought"),
        P("B14", "Mesh preload spring 0.6x3.4, 15 free", on_y(spring_z(4.0, 0.6, 12.5, 6), -37.5, SPRING_X, SPRING_Z), SPRING, "bought"),
        P("B15", "M5 preload set screw", cy(2.1, -HY / 2, -37.5, SPRING_X, SPRING_Z), STEEL, "bought"),
        P("B16", "Drive pins 3x20.5 (2)", cy(1.5, y + DRIVE_PIN_R0, y + 24.6, x, CROSS_PIN_Z)
          + cy(1.5, y - 24.6, y - DRIVE_PIN_R0, x, CROSS_PIN_Z), STEEL, "bought"),
        P("B17", "Worm spacer, left 5x7", tube_x(3.5, 2.5, BRG_X[0][1], WORM_X0), STEEL, "bought"),
        P("B18", "Worm spacer, right 5x7", tube_x(3.5, 2.5, WORM_X0 + WORM_LEN, BRG_X[1][0]), STEEL, "bought"),
        P("B19", "Shaft collar 5 mm, stepped face", worm_collar(), STEEL, "bought"),
        P("B20", "Shim washer 5x7x0.7", tube_x(3.5, 2.5, BRG_X[1][1], OLD_X0), STEEL, "bought"),
        P("B21", "Internal circlip DIN 472-32", tube_z(CIRCLIP_R1, CIRCLIP_R0, BOSS_TOP, BOSS_TOP + CIRCLIP_T, x, y), STEEL, "bought"),
        P("B60", "Lid dowel pins 3x10 m6 (2)", lid_dowels(), STEEL, "bought"),
    ]
    parts += electronics()
    return parts


def lid_dowels() -> Part:
    d = None
    for (x, y) in LID_DOWELS:
        p = cz(DOWEL_R, HZ - DOWEL_DEPTH, HZ - DOWEL_DEPTH + DOWEL_L, x, y)
        d = p if d is None else d + p
    return d


def tube_x(ro, ri, x0, x1) -> Part:
    return cx(ro, x0, x1, WORM_Y, WORM_Z) - cx(ri, x0 - 1, x1 + 1, WORM_Y, WORM_Z)


def worm_collar() -> Part:
    """Clamp collar on the worm shaft outside the left 685: a 0.5 mm, 7 mm step
    presses the inner ring only; the 10 mm body carries the M3 set screw."""
    x1 = BRG_X[0][0]
    c = cx(3.5, x1 - 0.5, x1, WORM_Y, WORM_Z) + cx(5.0, WORM_SHAFT[0] + 0.5, x1 - 0.5, WORM_Y, WORM_Z)
    return c - cx(2.5, WORM_SHAFT[0] - 1, x1 + 1, WORM_Y, WORM_Z)


def pivot_screw() -> Part:
    """M3 shoulder screw: thread into the floor, 4 mm shoulder through the
    carriage, head 0.05 mm above it so the carriage swings freely."""
    x, y = PIVOT_X, WORM_Y
    return (cz(1.25, PIVOT_TAP_Z0, FLOOR, x, y) + cz(2.0, FLOOR, CAR_BASE_Z1 + 0.05, x, y)
            + cz(3.0, CAR_BASE_Z1 + 0.05, CAR_BASE_Z1 + 2.5, x, y))


def preload_nut() -> Part:
    n = tube_z(11.0, 7.0, NUT_Z0, BOT_SEAT_Z0, RA_X, RA_Y)
    for a in (0, 90):
        n -= Pos(RA_X, RA_Y, NUT_Z0) * Rot(0, 0, a) * box(-12, 12, -1.25, 1.25, -1, 1.5)
    return n


def electronics() -> list["P"]:
    bx0, bx1, by0, by1 = BOARD
    z0 = BOARD_Z0
    out = [P("E01", "Perfboard", box(bx0, bx1, by0, by1, z0, z0 + 1.6), PCB, "electronics"),
           P("E02", "ESP32-C3 SuperMini", box(21, 39, 3.5, 26, z0 + 1.6, z0 + 5.1), CHIP, "electronics"),
           P("E03", "TMC2209 module (under board)", box(22, 37.2, 6, 26.3, z0 - 9, z0), CHIP, "electronics"),
           P("E04", "USB-C 5 V breakout", box(31, 40.5, 27, 34.5, z0 + 1.6, z0 + 4.8), CHIP, "electronics")]
    so = None
    for (x, y) in BOARD_STANDOFFS:
        s = cz(2.5, FLOOR, z0, x, y)
        so = s if so is None else so + s
    out.append(P("E05", "M2.5 standoffs x4", so, BRASS, "electronics"))
    return out


# =============================================================================
# WEDGE PARTS
# =============================================================================
def m09_seat_plate() -> Part:
    h = SEAT_T / 2
    s = box(0, SEAT_U1, -SEAT_W / 2, SEAT_W / 2, -h, h) + cy(h, -SEAT_W / 2, SEAT_W / 2, 0, 0)
    s -= cy(3.0, -SEAT_W / 2 - 1, SEAT_W / 2 + 1, 0, 0)                 # hinge pin bore
    tu = TRACKER_U
    s -= cz(6.0, -h - 1, h + 1, tu + RA_X, RA_Y)                         # pole sight hole
    s -= cz(5.0, -h - 1, h + 1, tu + 24, 9) + cz(9.0, -h - 1, 0, tu + 24, 9)            # 3/8"
    s -= cz(3.3, -h - 1, h + 1, tu + 24, -22) + cz(5.5, -h - 1, -2, tu + 24, -22)      # 1/4"
    for yy in (30.0, -30.0):
        s -= cz(2.75, -h - 1, h + 1, tu - 34, yy) + cz(4.75, -h - 1, -0.5, tu - 34, yy)  # M5
    for yy in (16.0, -16.0):
        for uu in (NUT_D - 4, NUT_D + 4):
            s -= cz(2.25, -h - 1, h + 1, uu, yy) + cz(4.0, h - 4.5, h + 1, uu, yy)     # M4
    return s


def m09b_hanger(side: int) -> Part:
    h = SEAT_T / 2
    y0, y1 = (13.0, 19.0) if side > 0 else (-19.0, -13.0)
    zc = -h - NUT_E
    g = box(NUT_D - 8, NUT_D + 8, y0, y1, zc, -h) + cy(8.0, y0, y1, NUT_D, zc)
    g -= cy(2.5, y0 - 1, y1 + 1, NUT_D, zc)
    for uu in (NUT_D - 4, NUT_D + 4):
        g -= cz(1.65, -h - 8, -h + 0.01, uu, 16.0 * side)
    return g


def m10a_motor_cradle() -> Part:
    """ALTMOTOR frame. Motor face at z=31 bolts to the front plate; arms pivot at z=0."""
    c = box(-21.15, 21.15, -27.65, 27.65, 31.0, 36.0)
    c -= cz(11.25, 30, 37)
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            c -= cz(1.7, 30, 37, dx, dy)
    for sgn in (1, -1):
        y0, y1 = sorted((21.65 * sgn, 27.65 * sgn))
        arm = box(-8, 8, y0, y1, 0, 31.01) + cy(8.0, y0, y1, 0, 0)
        arm -= cy(2.5, y0 - 1, y1 + 1, 0, 0)
        c += arm
    return c


def m10b_nut_trunnion() -> Part:
    b = box(-8, 8, -12.5, 12.5, -8, 8)
    b -= cz(5.25, -9, 9)
    for sgn in (1, -1):
        b -= cy(2.5, 7.5 * sgn, 12.6 * sgn, 0, 0)
    for sgn in (1, -1):
        b -= cz(1.25, -8.1, -2, 5.5 * sgn, 0)                             # flange screws (M3)
    return b


def brass_nut() -> Part:
    n = cz(11.0, -11.5, -8.0) + cz(5.1, -8.0, 3.5)
    n -= cz(4.0, -12, 4)
    for sgn in (1, -1):
        n -= cz(1.7, -12, -7.9, 5.5 * sgn, 0)
    return n


def m11_az_plate() -> Part:
    sk = (Pos(26, 0) * Rectangle(132, 120)) & Circle(102)
    sk += Pos(109, 0) * Rectangle(38, 16)
    a = Pos(0, 0, AZ_Z0) * extrude(sk, AZ_T)
    a -= cz(13.0, AZ_Z0 - 1, AZ_Z1 + 1)                                   # bushing bore
    a -= arc_slot(35.0, AZ_RANGE + 2, 6.5, AZ_Z0 - 1, AZ_Z1 + 1)          # clamp slot
    for (x, y) in M4_AZ_HOLES:
        a -= cz(2.25, AZ_Z0 - 1, AZ_Z1 + 1, x, y) + cz(4.0, AZ_Z0 - 1, AZ_Z0 + 4.5, x, y)
    for (x, y) in M3_LUG_HOLES:
        a -= cz(1.7, AZ_Z0 - 1, AZ_Z1 + 1, x, y) + cz(3.0, AZ_Z0 - 1, AZ_Z0 + 3.5, x, y)
    a -= rbox(-30, 10, -38, 38, AZ_Z0 - 1, AZ_Z0 + 5, 6) - cz(22, AZ_Z0 - 2, AZ_Z0 + 6)  # lightening
    return a


M4_AZ_HOLES = [(-26.0, 52.0), (-14.0, 52.0), (-26.0, -52.0), (-14.0, -52.0),
               (60.0, 32.15), (70.0, 32.15), (60.0, -32.15), (70.0, -32.15)]
M3_LUG_HOLES = [(110.75, 0.0), (125.25, 0.0)]


def m11b_hinge_cheek(side: int) -> Part:
    y0, y1 = sorted((48.0 * side, 56.0 * side))
    c = box(PIN_X - 12, PIN_X + 12, y0, y1, AZ_Z1, PIN_Z) + cy(12.0, y0, y1, PIN_X, PIN_Z)
    c = c & box(PIN_X - 13, PIN_X + 13, y0, y1, AZ_Z1, PIN_Z + 13)      # flat on the az plate
    c -= cy(3.0, y0 - 1, y1 + 1, PIN_X, PIN_Z)
    for x in (-26.0, -14.0):
        c -= cz(1.65, AZ_Z1 - 0.01, AZ_Z1 + 8, x, 52.0 * side)
    return c


def m11c_alt_cheek(side: int) -> Part:
    ax, azz = PIN_X + ALT_AX, PIN_Z + ALT_AZ
    y0, y1 = sorted((28.15 * side, 36.15 * side))
    c = box(ax - 8, ax + 8, y0, y1, AZ_Z1, azz) + cy(8.0, y0, y1, ax, azz)
    c -= cy(2.5, y0 - 1, y1 + 1, ax, azz)
    for x in (60.0, 70.0):
        c -= cz(1.65, AZ_Z1 - 0.01, AZ_Z1 + 8, x, 32.15 * side)
    return c


def m11d_az_lug() -> Part:
    g = box(108, 128, -6, 6, AZ_Z1, 50)
    g -= box(113.5, 122.5, -7, 7, AZ_Z1 - 0.1, AZ_DRV_Z + 4)            # screw slot
    for (x, y) in M3_LUG_HOLES:
        g -= cz(1.25, AZ_Z1 - 0.01, AZ_Z1 + 7, x, y)
    return g


def m12_base() -> Part:
    b = rbox(-45, 142, -60, 60, 0, BASE_T, 8)
    b -= cz(7.94 / 2, -1, 10)                                            # 3/8"-16 tripod thread
    b -= cz(6.0, 11, BASE_T + 1)                                         # pivot stud press fit
    b -= cz(2.5, 6, BASE_T + 1, 0, 35)                                   # M6 clamp thread
    for (x, y) in ((103, -49), (133, -49), (112, 38), (132, 38)):
        b -= cz(1.65, 8, BASE_T + 1, x, y)                               # M4 bracket/end block
    b -= rbox(20, 90, -45, 45, -1, 8, 6)                                 # underside pockets
    b -= rbox(-38, -12, -45, 45, -1, 8, 6)
    return b


def m12b_pivot_stud() -> Part:
    s = cz(10.0, BASE_T, AZ_Z1 + 0.2) + cz(6.0, 11.0, BASE_T + 0.01)
    s -= cz(2.1, AZ_Z1 + 0.2 - 8, AZ_Z1 + 1)
    return s


def m13a_az_bracket() -> Part:
    g = box(96, 140, -60, -44, BASE_T, BASE_T + 6) + box(96, 140, -60, -54, BASE_T, 62)
    g -= cy(11.25, -61, -57.8, AZ_ARM, AZ_DRV_Z)
    g -= cy(4.5, -61, -53, AZ_ARM, AZ_DRV_Z)
    for dx in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            g -= cy(1.7, -61, -53, AZ_ARM + dx, AZ_DRV_Z + dz)
    g -= cy(2.0, -61, -53, AZ_GUIDE_X, AZ_DRV_Z)
    for x in (103.0, 133.0):
        g -= cz(2.25, BASE_T - 1, BASE_T + 7, x, -49) + cz(4.0, BASE_T + 2, BASE_T + 7, x, -49)
    return g


def m13c_carrier(yc: float) -> Part:
    c = box(111, 135, yc - 10, yc, 32, 50)
    c -= cy(2.1, yc - 11, yc + 1, AZ_ARM, AZ_DRV_Z)                       # M5 thread
    c -= cy(2.15, yc - 11, yc + 1, AZ_GUIDE_X, AZ_DRV_Z)                  # guide rod
    c -= Pos(AZ_ARM, yc - 1, 46) * Sphere(3.0)                            # ball seat
    return c


def m13d_end_block() -> Part:
    e = box(108, 136, 34, 42, BASE_T, 50)
    e -= cy(2.6, 33, 43, AZ_ARM, AZ_DRV_Z)
    e -= cy(2.0, 33, 43, AZ_GUIDE_X, AZ_DRV_Z)
    for x in (112.0, 132.0):
        e -= cz(1.65, BASE_T - 0.01, BASE_T + 8, x, 38)
    return e


def alt_geometry(lat: float) -> dict:
    th = math.radians(90.0 - lat)
    u = (math.cos(th), math.sin(th))
    n = (-math.sin(th), math.cos(th))
    ax, az = PIN_X + ALT_AX, PIN_Z + ALT_AZ
    off = SEAT_T / 2 + NUT_E
    bx = PIN_X + NUT_D * u[0] - off * n[0]
    bz = PIN_Z + NUT_D * u[1] - off * n[1]
    vx, vz = bx - ax, bz - az
    s = math.hypot(vx, vz)
    return dict(tilt=math.degrees(th), A=(ax, az), B=(bx, bz), s=s,
                gamma=math.degrees(math.atan2(vx, vz)))


def az_drive_positions(az_deg: float) -> dict:
    a = math.radians(az_deg)
    yb = (-9.0 + AZ_ARM * math.sin(a)) / math.cos(a)        # ball centre (ball r=3 touches lug face)
    y_lug_plus = (6.0 + AZ_ARM * math.sin(a)) / math.cos(a)
    return dict(yb=yb, yc=yb + 1.0, spring_y0=y_lug_plus + 0.8)


def wedge_parts(lat: float, az: float) -> list["P"]:
    g = alt_geometry(lat)
    d = az_drive_positions(az)
    ax, azz = g["A"]
    P_ = P
    parts = [
        # BASE frame
        P_("M12", "Wedge base", m12_base(), ALU2, "machined", "6061-T6", "base"),
        P_("M12b", "Azimuth pivot stud", m12b_pivot_stud(), STEEL, "machined", "steel", "base"),
        P_("M13a", "Az motor bracket", m13a_az_bracket(), ALU2, "machined", "6061-T6", "base"),
        P_("M13d", "Az screw end block", m13d_end_block(), ALU2, "machined", "6061-T6", "base"),
        P_("B20", "PTFE washer 40x20.5x0.5", tube_z(20, 10.25, BASE_T, AZ_Z0), PTFE, "bought", "", "base"),
        P_("B21", "Retaining washer 30 mm", tube_z(15, 2.75, AZ_Z1 + 0.2, AZ_Z1 + 2.2), STEEL, "bought", "", "base"),
        P_("B22", "M5 retaining screw", cz(4.25, AZ_Z1 + 2.2, AZ_Z1 + 7.2) + cz(2.1, AZ_Z1 + 0.2 - 8, AZ_Z1 + 2.2),
           STEEL, "bought", "", "base"),
        P_("B23", "M6 azimuth clamp knob",
           cz(2.5, 6, AZ_Z1 + 0.5, 0, 35) + tube_z(6, 3.2, AZ_Z1, AZ_Z1 + 0.5, 0, 35) + cz(9, AZ_Z1 + 0.5, AZ_Z1 + 6.5, 0, 35),
           ANOD, "bought", "", "base"),
        P_("B24", "NEMA 17 (34 mm) azimuth",
           Pos(AZ_ARM, -60, AZ_DRV_Z) * Rot(-90, 0, 0) * nema17(34.0, 14.0), MOTOR, "bought", "", "base"),
        P_("B25", "Rigid coupler 5-5", cy(5.0, -53.5, -37.5, AZ_ARM, AZ_DRV_Z) - cy(2.5, -54, -37, AZ_ARM, AZ_DRV_Z),
           STEEL, "bought", "", "base"),
        P_("B26", "M5 drive screw (threaded rod)", cy(2.1, -45.5, 40, AZ_ARM, AZ_DRV_Z), STEEL, "bought", "", "base"),
        P_("B27", "Guide rod 4 mm", cy(2.0, -60, 42, AZ_GUIDE_X, AZ_DRV_Z), STEEL, "bought", "", "base"),
        # az-dependent, BASE frame
        P_("M13c", "Az nut carrier", m13c_carrier(d["yc"]), ALU2, "machined", "6061-T6", "azdrive"),
        P_("B28", "6 mm steel ball", Pos(AZ_ARM, d["yb"], 46) * Sphere(3.0), STEEL, "bought", "", "azdrive"),
        P_("B29", "Az return spring",
           on_y(spring_z(11.0, 1.0, 34.0 - d["spring_y0"], 7), d["spring_y0"], AZ_ARM, AZ_DRV_Z),
           SPRING, "bought", "", "azdrive"),
        # AZ frame
        P_("M11", "Azimuth plate", m11_az_plate(), ALU, "machined", "6061-T6", "az"),
        P_("M11b+", "Hinge cheek +Y", m11b_hinge_cheek(1), ALU2, "machined", "6061-T6", "az"),
        P_("M11b-", "Hinge cheek -Y", m11b_hinge_cheek(-1), ALU2, "machined", "6061-T6", "az"),
        P_("M11c+", "Alt motor cheek +Y", m11c_alt_cheek(1), ALU2, "machined", "6061-T6", "az"),
        P_("M11c-", "Alt motor cheek -Y", m11c_alt_cheek(-1), ALU2, "machined", "6061-T6", "az"),
        P_("M11d", "Az push lug", m11d_az_lug(), ALU2, "machined", "6061-T6", "az"),
        P_("M11e", "Az pivot bushing", tube_z(13, 10, AZ_Z0, AZ_Z1), BRONZE, "machined", "SAE 841 bronze", "az"),
        P_("B30", "Hinge pin 6x112", cy(3.0, -56, 56, PIN_X, PIN_Z), STEEL, "bought", "", "az"),
        P_("B31", "Alt trunnion pin +Y", cy(2.5, 21.65, 36.15, ax, azz), STEEL, "bought", "", "az"),
        P_("B32", "Alt trunnion pin -Y", cy(2.5, -36.15, -21.65, ax, azz), STEEL, "bought", "", "az"),
        # SEAT frame
        P_("M09", "Seat plate", m09_seat_plate(), ALU, "machined", "6061-T6", "seat"),
        P_("M09b+", "Nut hanger +Y", m09b_hanger(1), ALU2, "machined", "6061-T6", "seat"),
        P_("M09b-", "Nut hanger -Y", m09b_hanger(-1), ALU2, "machined", "6061-T6", "seat"),
        P_("B33", "Nut pivot pin +Y", cy(2.5, 7.5, 19.5, NUT_D, -SEAT_T / 2 - NUT_E), STEEL, "bought", "", "seat"),
        P_("B34", "Nut pivot pin -Y", cy(2.5, -19.5, -7.5, NUT_D, -SEAT_T / 2 - NUT_E), STEEL, "bought", "", "seat"),
        # ALTMOTOR frame
        P_("M10a", "Alt motor trunnion cradle", m10a_motor_cradle(), ALU2, "machined", "6061-T6", "altmotor"),
        P_("B35", "NEMA 17 (34 mm) altitude", Pos(0, 0, 31.0) * nema17(34.0, 8.0), MOTOR, "bought", "", "altmotor"),
        P_("B36", "Rigid coupler 5-8",
           cz(7.0, *ALT_COUPLER) - cz(2.5, ALT_COUPLER[0] - 1, ALT_SCREW[0]) - cz(4.0, ALT_SCREW[0], ALT_COUPLER[1] + 1),
           STEEL, "bought", "", "altmotor"),
        P_("B37", "T8x2 lead screw 100 mm", cz(4.0, *ALT_SCREW), STEEL, "bought", "", "altmotor"),
        # NUT frame
        P_("M10b", "Nut trunnion block", m10b_nut_trunnion(), ALU2, "machined", "6061-T6", "nut"),
        P_("B38", "T8 brass flange nut", brass_nut(), BRASS, "bought", "", "nut"),
    ]
    return parts


# =============================================================================
# ASSEMBLY
# =============================================================================
@dataclass
class P:
    pid: str
    name: str
    shape: Part
    color: Color
    kind: str
    material: str = ""
    frame: str = "tracker"

    @property
    def label(self) -> str:
        return f"{self.pid} {self.name}"


def frame_locations(lat: float, az: float) -> dict[str, Location]:
    g = alt_geometry(lat)
    L_az = Location((0, 0, 0), (0, 0, az))
    L_seat = L_az * Location((PIN_X, 0, PIN_Z), (0, -g["tilt"], 0))
    return {
        "base": Location(),
        "azdrive": Location(),
        "az": L_az,
        "seat": L_seat,
        "tracker": L_seat * Location((TRACKER_U, 0, SEAT_T / 2)),
        "altmotor": L_az * Location((g["A"][0], 0, g["A"][1]), (0, g["gamma"], 0)),
        "nut": L_az * Location((g["B"][0], 0, g["B"][1]), (0, g["gamma"], 0)),
    }


def place(parts: list[P], locs: dict[str, Location]) -> list[P]:
    out = []
    for p in parts:
        shp = locs[p.frame] * p.shape
        out.append(P(p.pid, p.name, shp, p.color, p.kind, p.material, p.frame))
    return out


def to_compound(parts: list[P], label: str) -> Compound:
    kids = []
    for p in parts:
        s = p.shape
        s.label = p.label
        s.color = p.color
        kids.append(s)
    return Compound(children=kids, label=label)


# =============================================================================
# CHECKS
# =============================================================================
RIGID_GROUP = {"tracker": "seat", "seat": "seat", "base": "base", "azdrive": "azdrive",
               "az": "az", "altmotor": "altmotor", "nut": "nut"}
EXPECTED = set()                         # the hobbed wheel and the worm mesh without overlap


def bb_overlap(a, b, eps=0.01) -> bool:
    return (a.min.X < b.max.X - eps and b.min.X < a.max.X - eps and
            a.min.Y < b.max.Y - eps and b.min.Y < a.max.Y - eps and
            a.min.Z < b.max.Z - eps and b.min.Z < a.max.Z - eps)


def interferences(parts: list[P], only_cross_group=False, tol=0.5, skip_frame=None) -> list[dict]:
    bbs = [p.shape.bounding_box() for p in parts]
    hits = []
    for i, j in combinations(range(len(parts)), 2):
        a, b = parts[i], parts[j]
        if only_cross_group and RIGID_GROUP[a.frame] == RIGID_GROUP[b.frame]:
            continue
        if skip_frame and a.frame == skip_frame and b.frame == skip_frame:
            continue
        if not bb_overlap(bbs[i], bbs[j]):
            continue
        try:
            v = (a.shape & b.shape).volume
        except Exception:
            v = float("nan")
        if v > tol or v != v:
            hits.append(dict(a=a.label, b=b.label, volume_mm3=round(v, 2),
                             expected=frozenset((a.pid, b.pid)) in EXPECTED))
    return hits


def design_numbers() -> dict:
    num = {}
    num["ra_arcsec_per_ustep_64"] = 1296000 / (200 * 64 * Z_WHEEL)
    num["sidereal_ustep_per_s"] = 200 * 64 * Z_WHEEL / 86164.1
    rows = []
    for lat in (LAT_MIN, 30.0, 40.0, 50.0, LAT_MAX):
        g = alt_geometry(lat)
        g2 = alt_geometry(lat + 0.01)
        ds_dth = abs(g2["s"] - g["s"]) / math.radians(0.01)            # mm per rad
        arcsec = (T8_LEAD / USTEPS) / ds_dth * 206264.8
        flange_gap = g["s"] - 11.5 - ALT_COUPLER[1]
        end_margin = ALT_SCREW[1] - (g["s"] + 8.0)
        rows.append(dict(lat=lat, seat_tilt=round(g["tilt"], 1), screw_s=round(g["s"], 1),
                         alt_arcsec_per_ustep=round(arcsec, 2),
                         nut_to_coupler_mm=round(flange_gap, 1), nut_to_screw_end_mm=round(end_margin, 1)))
    num["alt"] = rows
    num["az_arcsec_per_ustep"] = (AZ_M5_PITCH / USTEPS) / AZ_ARM * 206264.8
    num["az_travel_mm_for_8deg"] = AZ_ARM * math.sin(math.radians(AZ_RANGE))
    return num


# =============================================================================
# MAIN
# =============================================================================
def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--lat", type=float, default=40.0, help="latitude for the full assembly")
    ap.add_argument("--out", default=str(Path(__file__).parent / "out"))
    ap.add_argument("--no-check", action="store_true")
    args = ap.parse_args(argv)

    out = Path(args.out)
    (out / "step").mkdir(parents=True, exist_ok=True)
    (out / "stl").mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    print("building tracker ...")
    tparts = tracker_parts()
    print(f"  {len(tparts)} parts  ({time.time() - t0:.1f}s)")
    print("building wedge ...")
    wparts = wedge_parts(args.lat, 0.0)
    print(f"  {len(wparts)} parts  ({time.time() - t0:.1f}s)")

    for p in tparts + wparts:
        if p.shape.volume <= 0 or not p.shape.is_valid:
            print(f"  WARNING {p.label}: volume={p.shape.volume:.1f} valid={p.shape.is_valid}")

    # ---- exports --------------------------------------------------------
    print("exporting ...")
    for p in tparts + wparts:
        if p.kind == "machined":
            stem = p.label.replace(" ", "_").replace(",", "").replace("+", "p").replace("-Y", "mY")
            export_step(p.shape, out / "step" / f"{stem}.step")
            export_stl(p.shape, out / "stl" / f"{stem}.stl", tolerance=0.02, angular_tolerance=0.2)
    export_step(to_compound(tparts, "Tracker Mk1"), out / "step" / "ASSY_tracker_mk1.step")
    full = place(tparts, frame_locations(args.lat, 0)) + place(wparts, frame_locations(args.lat, 0))
    export_step(to_compound(full, f"Tracker Mk1 on auto-PA wedge, lat {args.lat:g}"),
                out / "step" / f"ASSY_full_lat{args.lat:g}.step")
    print(f"  done ({time.time() - t0:.1f}s)")

    report = dict(design=design_numbers(), parts=[], checks={})
    for p in tparts + wparts:
        report["parts"].append(dict(id=p.pid, name=p.name, kind=p.kind, material=p.material,
                                    frame=p.frame, volume_cm3=round(p.shape.volume / 1000, 2),
                                    mass_g_alu=round(p.shape.volume / 1000 * 2.70, 1)))
    bb = to_compound(tparts, "t").bounding_box()
    report["tracker_bbox_mm"] = [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)]

    if not args.no_check:
        print("checking tracker interferences ...")
        report["checks"]["tracker"] = interferences(tparts)
        print(f"  {len(report['checks']['tracker'])} hits ({time.time() - t0:.1f}s)")
        print("checking wedge (static, lat 40 az 0) ...")
        static = place(tparts, frame_locations(40, 0)) + place(wedge_parts(40, 0), frame_locations(40, 0))
        report["checks"]["static"] = interferences(static, skip_frame="tracker")
        print(f"  {len(report['checks']['static'])} hits ({time.time() - t0:.1f}s)")
        sweep_hits = {}
        for lat in (LAT_MIN, 40.0, LAT_MAX):
            for az in (-AZ_RANGE, 0.0, AZ_RANGE):
                ps = place(tparts, frame_locations(lat, az)) + place(wedge_parts(lat, az), frame_locations(lat, az))
                hits = interferences(ps, only_cross_group=True)
                sweep_hits[f"lat{lat:g}_az{az:+g}"] = hits
                print(f"  lat {lat:>4g} az {az:+4g}: {len(hits)} hits ({time.time() - t0:.1f}s)")
        report["checks"]["sweep"] = sweep_hits

    (out / "report.json").write_text(json.dumps(report, indent=2, default=str))
    print(json.dumps(report["design"], indent=2))
    print("tracker bbox:", report["tracker_bbox_mm"])
    if not args.no_check:
        for k, v in report["checks"].items():
            items = v if isinstance(v, list) else [h for hh in v.values() for h in hh]
            bad = [h for h in items if not h["expected"]]
            print(f"check {k}: {len(bad)} unexpected / {len(items)} total")
            for h in bad[:40]:
                print("   ", h)
    print(f"total {time.time() - t0:.1f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
