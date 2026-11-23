"""
Shop drawings for the Tracker Mk1 box's machined parts (M01-M07c).

Each drawing is an A3 sheet, third-angle projection, generated from the same
build123d solids as the STEP files.  Views are hidden-line projections of the
real geometry, sections are cut from it, and every dimension is measured from
the model's parameters, so the drawings can't drift from the CAD.

    .venv\\Scripts\\python cad\\drawings.py            # all parts -> cad/out/drawings/
    .venv\\Scripts\\python cad\\drawings.py M01 M05    # just these

Output: <ID>.pdf and <ID>.png per part, plus Tracker_Mk1_box_drawings.pdf
(all sheets in one file).
"""
from __future__ import annotations

import datetime
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import FancyArrowPatch, PathPatch, Polygon, Rectangle  # noqa: E402
from matplotlib.path import Path as MPath  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
import box_checks as bc  # noqa: E402
import star_tracker as st  # noqa: E402
from box_parts import INFO  # noqa: E402

OUT = Path(__file__).parent / "out" / "drawings"
A3 = (420.0, 297.0)
plt.rcParams["hatch.linewidth"] = 0.35
plt.rcParams["font.family"] = "DejaVu Sans"

LW_THICK, LW_THIN = 1.1, 0.45          # points
TXT = 7.2                               # dimension text, pt (~2.5 mm cap height)
SCALES = [10, 5, 2, 1, 0.5, 0.2]       # ISO 5455
REV = "C1"


def fmt(v):
    s = f"{abs(v):.2f}".rstrip("0").rstrip(".")
    return s


def scale_txt(s):
    return f"{fmt(s)}:1" if s >= 1 else f"1:{fmt(1 / s)}"


# =============================================================================
# VIEWS
# =============================================================================
VIEW_DIR = {          # viewport origin direction, up, (u, v) from a 3D point
    "top": ((0, 0, 1), (0, 1, 0), lambda p: (p[0], p[1])),
    "front": ((0, -1, 0), (0, 0, 1), lambda p: (p[0], p[2])),
    "right": ((1, 0, 0), (0, 0, 1), lambda p: (p[1], p[2])),
    "iso": ((1, -1, 0.8), (0, 0, 1), None),
}


def edge_points(e, step=0.6):
    if e.geom_type.name == "LINE":
        a, b = e.position_at(0), e.position_at(1)
        return [(a.X, a.Y), (b.X, b.Y)]
    n = max(8, min(200, int(e.length / step)))
    return [(p.X, p.Y) for p in (e.position_at(i / n) for i in range(n + 1))]


class View:
    def __init__(self, name, shape, section=None):
        self.name, self.section = name, section
        d, up, uv = VIEW_DIR[name]
        bb = shape.bounding_box()
        c = bb.center()
        R = 1000.0
        org = (d[0] * R, d[1] * R, d[2] * R)      # look at the world origin: 2D coords = world coords
        src = shape
        self.cut_polys = []
        if section:
            ax, val, keep = section            # e.g. ("y", 9.0, +1): keep y >= 9
            big = 500
            lo = [-big] * 3
            hi = [big] * 3
            i = "xyz".index(ax)
            if keep > 0:
                lo[i] = val
            else:
                hi[i] = val
            src = shape & st.box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
            for f in src.faces():
                fc = f.center()
                if abs((fc.X, fc.Y, fc.Z)[i] - val) < 1e-3 and f.geom_type.name == "PLANE":
                    loops = []
                    for w in [f.outer_wire()] + list(f.inner_wires()):
                        n = max(40, int(w.length / 0.5))
                        pts = [w.position_at(k / n) for k in range(n + 1)]
                        loops.append([uv((p.X, p.Y, p.Z)) for p in pts])
                    self.cut_polys.append(loops)
        vis, hid = src.project_to_viewport(org, up, (0, 0, 0))
        self.vis = [edge_points(e) for e in vis]
        self.hid = [edge_points(e) for e in hid]
        self.circles = []
        for e in vis + hid:
            if e.geom_type.name == "CIRCLE" and e.is_closed and name != "iso":
                cc = e.arc_center
                self.circles.append((cc.X, cc.Y, e.radius))
        pts = [p for pl in self.vis + self.hid for p in pl]
        self.u0, self.v0 = min(p[0] for p in pts), min(p[1] for p in pts)
        self.u1, self.v1 = max(p[0] for p in pts), max(p[1] for p in pts)
        self.uv = uv
        self.ox = self.oy = 0.0
        self.s = 1.0

    @property
    def w(self):
        return self.u1 - self.u0

    @property
    def h(self):
        return self.v1 - self.v0

    def place(self, x, y, s):
        """Lower-left of the view's box at sheet (x, y)."""
        self.ox, self.oy, self.s = x, y, s

    def sxy(self, u, v):
        return self.ox + self.s * (u - self.u0), self.oy + self.s * (v - self.v0)

    def P(self, p3):
        return self.sxy(*self.uv(p3))

    def box(self):
        x0, y0 = self.sxy(self.u0, self.v0)
        x1, y1 = self.sxy(self.u1, self.v1)
        return x0, y0, x1, y1


# =============================================================================
# SHEET
# =============================================================================
class Sheet:
    def __init__(self, pid, name, material, scale):
        self.fig = plt.figure(figsize=(A3[0] / 25.4, A3[1] / 25.4))
        ax = self.fig.add_axes([0, 0, 1, 1])
        ax.set_xlim(0, A3[0])
        ax.set_ylim(0, A3[1])
        ax.set_aspect("equal")
        ax.axis("off")
        self.ax = ax
        self.pid, self.name, self.material, self.scale = pid, name, material, scale
        self.notes, self.holes = [], []
        self.labels = []          # (view, text), drawn under everything else for that view
        self.low = {}             # lowest sheet y used by each view's annotations

    # ---- primitives
    def line(self, pts, lw=LW_THIN, ls="-", color="k", z=3):
        xs, ys = zip(*pts)
        self.ax.plot(xs, ys, lw=lw, ls=ls, color=color, solid_capstyle="butt", zorder=z)

    def text(self, x, y, s, size=TXT, ha="center", va="center", rot=0, weight="normal", color="k", z=6, bg=False):
        kw = dict(bbox=dict(fc="white", ec="none", pad=0.6)) if bg else {}
        self.ax.text(x, y, s, fontsize=size, ha=ha, va=va, rotation=rot, fontweight=weight, color=color,
                     zorder=z, **kw)

    def arrow(self, a, b):
        self.ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>,head_length=2.6,head_width=0.9",
                                          mutation_scale=1, lw=LW_THIN, color="k", shrinkA=0, shrinkB=0, zorder=4))

    # ---- views
    def draw_view(self, v: View, label=None, centers=True):
        for pl in v.hid:
            self.line([v.sxy(*p) for p in pl], lw=LW_THIN, ls=(0, (3.0, 1.6)), color="0.35", z=2)
        for loops in v.cut_polys:
            verts, codes = [], []
            for lp in loops:
                pts = [v.sxy(*p) for p in lp]
                verts += pts
                codes += [MPath.MOVETO] + [MPath.LINETO] * (len(pts) - 2) + [MPath.CLOSEPOLY]
            self.ax.add_patch(PathPatch(MPath(verts, codes), fc="white", ec="0.25", lw=0, hatch="////", zorder=2.5))
        for pl in v.vis:
            self.line([v.sxy(*p) for p in pl], lw=LW_THICK, z=3)
        if centers and v.name != "iso":
            seen = set()
            for (cu, cv, r) in v.circles:
                key = (round(cu, 2), round(cv, 2))
                if key in seen:
                    continue
                seen.add(key)
                x, y = v.sxy(cu, cv)
                L = v.s * max(r for (a, b, r) in v.circles if (round(a, 2), round(b, 2)) == key) + 2.0
                self.line([(x - L, y), (x + L, y)], lw=0.35, ls=(0, (8, 1.5, 1.5, 1.5)), color="0.3", z=1)
                self.line([(x, y - L), (x, y + L)], lw=0.35, ls=(0, (8, 1.5, 1.5, 1.5)), color="0.3", z=1)
        if label:
            self.labels.append((v, label))

    def _used(self, v, y):
        self.low[id(v)] = min(self.low.get(id(v), 1e9), y)

    def axis_line(self, v, p1, p2, ext=3.0):
        (x1, y1), (x2, y2) = v.P(p1), v.P(p2)
        L = math.hypot(x2 - x1, y2 - y1) or 1
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        self.line([(x1 - ux * ext, y1 - uy * ext), (x2 + ux * ext, y2 + uy * ext)],
                  lw=0.35, ls=(0, (8, 1.5, 1.5, 1.5)), color="0.3", z=1)

    def cut_marker(self, v, p1, p2, letter="A", look=(0, 1)):
        """Cutting-plane line in view v from p1 to p2; arrows show the viewing direction."""
        (x1, y1), (x2, y2) = v.P(p1), v.P(p2)
        L = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        a, b = (x1 - ux * 6, y1 - uy * 6), (x2 + ux * 6, y2 + uy * 6)
        self.line([a, b], lw=0.4, ls=(0, (10, 2, 2, 2)), color="k", z=4)
        for (x, y) in (a, b):
            self.line([(x, y), (x + ux * 0.01, y + uy * 0.01)], lw=LW_THICK)
            self.arrow((x, y), (x + look[0] * 7, y + look[1] * 7))
            self.text(x + look[0] * 10, y + look[1] * 10, letter, size=10, weight="bold")

    # ---- dimensions
    def dim(self, v, p1, p2, orient, off, text=None, prefix="", suffix="", tol=""):
        """Linear dimension between 3D points p1 and p2 as seen in view v.
        orient 'h' measures along sheet X, 'v' along sheet Y; off is the sheet
        distance (mm) of the dimension line from p1 (+ = up / right)."""
        (x1, y1), (x2, y2) = v.P(p1), v.P(p2)
        if orient == "h":
            yd = y1 + off
            val = abs(x2 - x1) / v.s
            self.line([(x1, y1 + math.copysign(1.0, off)), (x1, yd + math.copysign(1.6, off))])
            self.line([(x2, y2 + math.copysign(1.0, yd - y2)), (x2, yd + math.copysign(1.6, off))])
            self._dimline((x1, yd), (x2, yd))
            t = text or f"{prefix}{fmt(val)}{suffix}"
            self.text((x1 + x2) / 2, yd + 1.9, t + (f" {tol}" if tol else ""), va="bottom", bg=True)
            self._used(v, yd - 2)
        else:
            xd = x1 + off
            val = abs(y2 - y1) / v.s
            self.line([(x1 + math.copysign(1.0, off), y1), (xd + math.copysign(1.6, off), y1)])
            self.line([(x2 + math.copysign(1.0, xd - x2), y2), (xd + math.copysign(1.6, off), y2)])
            self._dimline((xd, y1), (xd, y2))
            t = text or f"{prefix}{fmt(val)}{suffix}"
            self.text(xd - 1.9, (y1 + y2) / 2, t + (f" {tol}" if tol else ""), rot=90, ha="center", va="bottom", bg=True)
            self._used(v, min(y1, y2) - 2)

    def _dimline(self, a, b):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 7:      # arrows outside
            ux, uy = (b[0] - a[0]) / (L or 1), (b[1] - a[1]) / (L or 1)
            self.line([(a[0] - ux * 7, a[1] - uy * 7), (b[0] + ux * 7, b[1] + uy * 7)])
            self.arrow((a[0] - ux * 6, a[1] - uy * 6), a)
            self.arrow((b[0] + ux * 6, b[1] + uy * 6), b)
        else:
            self.line([a, b])
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            self.arrow((mx, my), a)
            self.arrow((mx, my), b)

    def lead(self, v, p, text, dx, dy):
        x, y = v.P(p)
        tx, ty = x + dx, y + dy
        self.arrow((tx, ty), (x, y))
        shelf = 3.0 if dx >= 0 else -3.0
        self.line([(tx, ty), (tx + shelf, ty)])
        self.text(tx + shelf + (0.8 if dx >= 0 else -0.8), ty, text, ha="left" if dx >= 0 else "right", bg=True)
        self._used(v, ty - 3.5 * (text.count(chr(10)) + 1))

    def hole(self, tag, v, p, desc, datum):
        x, y = v.P(p)
        self.text(x + 2.2, y + 2.6, tag, size=6.2, ha="left", color="#a01818", weight="bold", z=7)
        rel = [p[i] - datum[i] for i in range(3)]
        self.holes.append((tag, rel, desc))

    # ---- frame
    def frame(self, holes_cols=("X", "Y")):
        ax = self.ax
        for (v, label) in self.labels:
            x0, y0, x1, y1 = v.box()
            yl = min(y0, self.low.get(id(v), 1e9)) - 7
            self.text((x0 + x1) / 2, yl, label, size=8.5, weight="bold")
        ax.add_patch(Rectangle((10, 10), A3[0] - 20, A3[1] - 20, fill=False, lw=1.4))
        # title block
        x0, y0, w, h = 245, 10, 165, 46
        ax.add_patch(Rectangle((x0, y0), w, h, fill=False, lw=1.2))
        rows = [(y0 + 34, 12), (y0 + 22, 12), (y0 + 11, 11), (y0, 11)]
        for (yy, hh) in rows:
            ax.plot([x0, x0 + w], [yy + hh, yy + hh], lw=0.6, color="k")
        self.text(x0 + 3, y0 + 42.5, "TRACKER MK1 · BOX", size=6.2, ha="left", color="0.35")
        self.text(x0 + 3, y0 + 37.5, f"{self.pid}  {self.name}", size=12, ha="left", weight="bold")
        cells = [
            (y0 + 22, [("MATERIAL", self.material, 70), ("QTY", "1", 20), ("SCALE", scale_txt(self.scale), 25),
                       ("REV", REV, 20), ("SHEET", "A3", 30)]),
            (y0 + 11, [("UNITS", "mm", 25), ("PROJECTION", "third angle", 45),
                       ("GENERAL TOL.", "ISO 2768-mK", 50), ("DATE", datetime.date.today().isoformat(), 45)]),
            (y0, [("SOURCE", "cad/star_tracker.py (build123d) · STEP: cad/out/box/", 165)]),
        ]
        for (yy, cs) in cells:
            xx = x0
            for (k, val, cw) in cs:
                ax.plot([xx, xx], [yy, yy + 11 if yy > y0 else yy + 11], lw=0.6, color="k")
                self.text(xx + 1.5, yy + 8.4, k, size=4.8, ha="left", color="0.35")
                self.text(xx + 1.5, yy + 3.6, val, size=7.4, ha="left")
                xx += cw
        self._projection_symbol(x0 + w - 26, y0 + 37)
        # notes
        nx, ny = 15, 14
        for i, n in enumerate(reversed(self.notes)):
            self.text(nx, ny + i * 4.1, n, size=6.4, ha="left")
        self.text(nx, ny + len(self.notes) * 4.1 + 1.5, "NOTES", size=7, ha="left", weight="bold")
        # hole table
        if self.holes:
            tx, ty = 300, A3[1] - 16
            cols = [("HOLE", 13), (holes_cols[0], 15), (holes_cols[1], 15), ("SIZE / DEPTH", 62)]
            xx = tx
            for (c, cw) in cols:
                self.text(xx + 1.2, ty, c, size=6.0, ha="left", weight="bold")
                xx += cw
            ax.plot([tx, tx + 105], [ty - 2.4, ty - 2.4], lw=0.6, color="k")
            for i, (tag, rel, desc) in enumerate(self.holes):
                yy = ty - 6.2 - i * 4.4
                xx = tx
                a, b = {"X": 0, "Y": 1, "Z": 2}[holes_cols[0]], {"X": 0, "Y": 1, "Z": 2}[holes_cols[1]]
                for (val, cw) in ((tag, 13), (fmt(rel[a]), 15), (fmt(rel[b]), 15), (desc, 62)):
                    self.text(xx + 1.2, yy, val, size=6.0, ha="left", color="#a01818" if val == tag else "k")
                    xx += cw
            ax.plot([tx, tx + 105], [ty - 6.2 - len(self.holes) * 4.4 + 2, ty - 6.2 - len(self.holes) * 4.4 + 2],
                    lw=0.6, color="k")

    def _projection_symbol(self, x, y):
        # third angle: truncated cone, small circle view on the RIGHT
        self.ax.add_patch(Polygon([(x, y + 1.5), (x + 9, y), (x + 9, y + 7), (x, y + 5.5)], fill=False, lw=0.6))
        self.ax.add_patch(plt.Circle((x + 16, y + 3.5), 3.5, fill=False, lw=0.6))
        self.ax.add_patch(plt.Circle((x + 16, y + 3.5), 2.0, fill=False, lw=0.6))
        self.line([(x - 1.5, y + 3.5), (x + 21, y + 3.5)], lw=0.3, ls=(0, (6, 1.2, 1.2, 1.2)))

    def save(self, pdf=None):
        OUT.mkdir(parents=True, exist_ok=True)
        self.fig.savefig(OUT / f"{self.pid}.pdf")
        self.fig.savefig(OUT / f"{self.pid}.png", dpi=150)
        if pdf is not None:
            pdf.savefig(self.fig)
        plt.close(self.fig)


# =============================================================================
# LAYOUT
# =============================================================================
def layout(views: dict, holes=False, gap=28.0, extra=None, x_pad=0.0):
    """Third-angle layout: front lower-left, top above it, right beside it, iso
    in the free corner.  Picks the largest standard scale that fits."""
    F, T, R = views["front"], views.get("top"), views.get("right")
    x_lo, x_hi = 22.0 + x_pad, (296.0 if holes else 405.0)
    y_lo, y_hi = 64.0, 283.0
    gx, gy = gap, gap
    W = F.w + (R.w if R else 0)
    H = F.h + (T.h if T else 0)
    s_fit = min((x_hi - x_lo - gx * (3 if R else 2)) / W, (y_hi - y_lo - gy * (3 if T else 2)) / H)
    if extra:
        s_fit = min(s_fit, extra)
    s = next(sc for sc in SCALES if sc <= s_fit)
    fx = x_lo + gx
    fy = y_lo + gy * 0.75
    F.place(fx, fy, s)
    if T:
        T.place(fx, fy + s * F.h + gy, s)
    if R:
        R.place(fx + s * F.w + gx, fy, s)
    iso = views.get("iso")
    if iso:
        # free corner: right of the top view, above the right view (or above the hole table)
        left = (R.box()[0] if R else fx + s * F.w + gx)
        bottom = (R.box()[3] + 22 if R else fy)
        top = y_hi
        right = x_hi
        if holes:
            left, right, top = 300, 405, 280 - 6.2 - 4.4 * 22
            bottom = 70
        aw, ah = right - left, top - bottom
        si = min(aw / iso.w, ah / iso.h, s) * 0.85
        iso.place(left + (aw - si * iso.w) / 2, bottom + (ah - si * iso.h) / 2, si)
    return s


# =============================================================================
# PART DRAWINGS
# =============================================================================
P = None


def part(pid):
    return P[pid].shape


def std_notes(sh, pid, extra=()):
    what, make, fits = INFO.get(pid, ("", "", []))
    sh.notes += [f"1. Material: {sh.material}.  Dimensions in mm.  Third-angle projection.",
                 "2. General tolerances ISO 2768-mK.  Break sharp edges 0.2-0.4 x 45 deg, deburr all holes."]
    n = 3
    for f in list(fits) + list(extra):
        sh.notes.append(f"{n}. {f}")
        n += 1


# ---------------------------------------------------------------- M01 housing
def draw_M01(pdf):
    s = part("M01")
    X0, Y0 = -st.HX / 2, -st.HY / 2
    V = dict(top=View("top", s), front=View("front", s, section=("y", st.RA_Y, +1)),
             right=View("right", s), iso=View("iso", s))
    sc = layout(V, holes=True)
    sh = Sheet("M01", "Housing", "6061-T6", sc)
    T, F, R = V["top"], V["front"], V["right"]
    sh.draw_view(T, "TOP")
    sh.draw_view(F, "SECTION A-A (through RA axis)", centers=False)
    sh.draw_view(R, "RIGHT (motor face, +X)")
    sh.draw_view(V["iso"], centers=False)
    sh.cut_marker(T, (X0, st.RA_Y, st.HZ), (-X0, st.RA_Y, st.HZ), "A", look=(0, 1))
    rx, ry = st.RA_X, st.RA_Y
    sh.axis_line(F, (rx, ry, -2), (rx, ry, st.BOSS_Z1 + 2))
    # overall
    sh.dim(T, (X0, -Y0, 0), (-X0, -Y0, 0), "h", 9)
    sh.dim(T, (X0 + st.WALL, -Y0 - st.WALL, 0), (-X0 - st.WALL, -Y0 - st.WALL, 0), "h", st.WALL * sc + 17,
           text=f"{fmt(st.HX - 2 * st.WALL)} cavity")
    sh.dim(T, (X0, Y0, 0), (X0, -Y0, 0), "v", -10)
    sh.dim(T, (X0 + st.WALL, Y0 + st.WALL, 0), (X0 + st.WALL, -Y0 - st.WALL, 0), "v", -st.WALL * sc - 18,
           text=f"{fmt(st.HY - 2 * st.WALL)} cavity")
    sh.dim(F, (-X0, ry, 0), (-X0, ry, st.HZ), "v", 10)
    sh.dim(F, (X0, ry, 0), (X0, ry, st.FLOOR), "v", -9)
    sh.lead(T, (X0 + 1.5, -Y0 - 1.5, st.HZ), f"R{fmt(st.R_OUT)} outside, R{fmt(st.R_IN)} inside", -14, 9)
    # RA boss in the section: diameters below the view
    sh.dim(F, (rx - 14, ry, 0), (rx + 14, ry, 0), "h", -9, prefix="Ø", suffix=" thru")
    sh.dim(F, (rx - st.B6002[1] / 2, ry, st.BOSS_Z1), (rx + st.B6002[1] / 2, ry, st.BOSS_Z1), "h", 7 * sc,
           prefix="Ø", tol="K7")
    sh.dim(F, (rx - st.BOSS_R, ry, st.BOSS_Z1), (rx + st.BOSS_R, ry, st.BOSS_Z1), "h", 16 * sc, prefix="Ø",
           suffix=" boss")
    sh.dim(F, (rx + st.BOSS_R, ry, 0), (rx + st.BOSS_R, ry, st.BOSS_Z1), "v", 7)
    sh.dim(F, (rx + st.B6002[1] / 2, ry, 0), (rx + st.B6002[1] / 2, ry, st.BOT_SEAT_Z0), "v", -4)
    sh.lead(F, (rx - st.CIRCLIP_R1, ry, st.BOSS_TOP + 0.6),
            f"Groove Ø{fmt(2 * st.CIRCLIP_R1)} x {fmt(st.CIRCLIP_GROOVE)} wide,\n{fmt(st.BOSS_TOP)} from bottom (DIN 472-32)", -30, 26)
    # holes: plan (from datum corner, bottom-left of TOP view)
    dat = (X0, Y0, 0)
    tags = []
    for i, (x, y) in enumerate(st.LID_SCREWS):
        tags.append((f"A{i + 1}", T, (x, y, st.HZ), "M3 x 0.5, tap 2.5 x 12, thread 10"))
    tags += [("B1", T, (24, 9, 0), "3/8\"-16 UNC from bottom, tap direct 9 deep"),
             ("B2", T, (24, -22, 0), "1/4\"-20 UNC from bottom, 9 deep"),
             ("C1", T, (-34, 30, 0), "M5 x 0.8 from bottom, tap 4.2, 8 deep"),
             ("C2", T, (-34, -30, 0), "M5 x 0.8 from bottom, tap 4.2, 8 deep")]
    for i, (x, y) in enumerate(st.BOARD_STANDOFFS):
        tags.append((f"D{i + 1}", T, (x, y, st.FLOOR), "M2.5 on floor, tap 2.1, 5 deep"))
    for i, (x, y) in enumerate(st.LID_DOWELS):
        tags.append((f"G{i + 1}", T, (x, y, st.HZ), f"Ø3 H7 ream, {fmt(st.DOWEL_DEPTH)} deep (press 3 m6 dowel)"))
    tags += [("E1", T, (st.PIVOT_X, st.WORM_Y, st.FLOOR), f"M3 on floor, tap 2.5, {fmt(st.FLOOR - st.PIVOT_TAP_Z0)} deep"),
             ("F1", T, (rx, ry, 0), f"RA: Ø28 thru, Ø32 K7 from z {fmt(st.BOT_SEAT_Z0)}")]
    for (tag, v, p, d) in tags:
        sh.hole(tag, v, p, d, dat)
    # motor face (RIGHT view: u = Y, v = Z)
    xw = st.HX / 2
    wy, wz = st.WORM_Y, st.WORM_Z
    sh.dim(R, (xw, Y0, 0), (xw, wy, wz), "h", -10)
    sh.dim(R, (xw, wy, 0), (xw, wy, wz), "v", -36)
    sh.lead(R, (xw, wy + 11.25 * 0.7, wz + 11.25 * 0.7), "Ø22.5 x 2.2 deep (motor spigot)\nØ9 thru", 26, 32)
    sh.dim(R, (xw, wy - 15.5, wz + 15.5), (xw, wy + 15.5, wz + 15.5), "h", 18,
           text="4x Ø3.4 thru on 31 sq")
    sh.dim(R, (xw, st.USB_Y - 4.5, st.USB_Z), (xw, st.USB_Y + 4.5, st.USB_Z), "h", 14,
           text="USB-C slot 9 x 3.4")
    sh.dim(R, (xw, st.USB_Y, 0), (xw, st.USB_Y, st.USB_Z), "v", 14)
    std_notes(sh, "M01", ["Spring set-screw: M5 x 0.8 thru -Y wall at X 15.5, Z 13 from datum (tap 4.2).",
                          "Hole positions: hole table, from datum corner (lower-left of TOP view), Z0 = bottom face.",
                          "Machine the 6002 seat, groove and Ø40 boss face in one setup, square to the floor (0.02)."])
    sh.frame()
    sh.save(pdf)


# ---------------------------------------------------------------- M02 lid
def draw_M02(pdf):
    s = part("M02")
    X0, Y0 = -st.HX / 2, -st.HY / 2
    V = dict(top=View("top", s), front=View("front", s, section=("y", st.RA_Y, +1)), iso=View("iso", s))
    sc = layout(V, holes=True, extra=1.5)
    sh = Sheet("M02", "Lid", "6061-T6", sc)
    T, F = V["top"], V["front"]
    sh.draw_view(T, "TOP")
    sh.draw_view(F, "SECTION A-A", centers=False)
    sh.draw_view(V["iso"], centers=False)
    sh.cut_marker(T, (X0, st.RA_Y, st.LID_Z1), (-X0, st.RA_Y, st.LID_Z1), "A", look=(0, 1))
    rx, ry = st.RA_X, st.RA_Y
    sh.axis_line(F, (rx, ry, st.LID_Z0 - 1), (rx, ry, st.LID_BOSS_Z1 + 1))
    sh.dim(T, (X0, -Y0, 0), (-X0, -Y0, 0), "h", 9)
    sh.dim(T, (X0, Y0, 0), (X0, -Y0, 0), "v", -12)
    sh.dim(F, (-X0, ry, st.LID_Z0), (-X0, ry, st.LID_Z1), "v", 10)
    sh.dim(F, (rx + 21, ry, st.LID_Z0), (rx + 21, ry, st.LID_BOSS_Z1), "v", 26)
    sh.dim(F, (rx - 21, ry, st.LID_Z0), (rx + 21, ry, st.LID_Z0), "h", -25, prefix="Ø", suffix=" boss")
    sh.dim(F, (rx - 16, ry, st.LID_Z0), (rx + 16, ry, st.LID_Z0), "h", -17, prefix="Ø", tol="H7")
    sh.dim(F, (rx - 14, ry, st.LID_Z0), (rx + 14, ry, st.LID_Z0), "h", -9, prefix="Ø")
    sh.dim(F, (rx - 16, ry, st.TOP_BRG_Z0 - st.TOP_FLOAT), (rx - 16, ry, st.LID_BOSS_Z1), "v", -22,
           suffix=" seat depth")
    dat = (X0, Y0, 0)
    for i, (x, y) in enumerate(st.LID_SCREWS):
        sh.hole(f"A{i + 1}", T, (x, y, st.LID_Z1), "Ø3.4 thru, c'bore Ø6 x 3.2", dat)
    names = ["N/S toggle", "Rate button", "Rewind button", "LED"]
    for i, (x, y, r) in enumerate(st.LID_CONTROLS):
        sh.hole(f"B{i + 1}", T, (x, y, st.LID_Z1), f"Ø{fmt(2 * r)} thru ({names[i]})", dat)
    sh.hole("C1", T, (rx, ry, st.LID_Z1), "RA: Ø32 H7 x 9.3 deep from top, Ø28 thru", dat)
    for i, (x, y) in enumerate(st.LID_DOWELS):
        sh.hole(f"D{i + 1}", T, (x, y, st.LID_Z1), "Ø3 G7 thru, ream (dowel, slip fit)", dat)
    std_notes(sh, "M02", ["Hole positions: hole table, from datum corner (lower-left of TOP view).",
                          "Ream D1/D2 first, then bore the Ø32 seat located on them, so it lines up with the housing seat (0.02)."])
    sh.frame()
    sh.save(pdf)


# ---------------------------------------------------------------- turned parts (axis along Z)
def turned(pid, name, material, steps, extra_dims=None, notes=(), cut=st.RA_Y, ax_xy=(st.RA_X, st.RA_Y),
           side=True, max_scale=None):
    """Turned part, axis vertical: full section through the axis + plan view + iso.
    steps: list of (diameter, z0, z1, tol) to dimension."""
    s = part(pid)
    x, y = ax_xy
    V = dict(front=View("front", s, section=("y", cut, +1)), iso=View("iso", s))
    sc = layout(V, extra=max_scale, x_pad=40)
    sh = Sheet(pid, name, material, sc)
    F = V["front"]
    sh.draw_view(F, "SECTION THROUGH AXIS", centers=False)
    sh.draw_view(V["iso"], centers=False)
    bb = s.bounding_box()
    sh.axis_line(F, (x, y, bb.min.Z), (x, y, bb.max.Z), ext=4)
    # diameters on leaders to the left, one per step
    xl = F.P((bb.min.X, cut, 0))[0]
    used = {}
    for (d, z0, z1, tol) in steps:
        zm = (z0 + z1) / 2
        k = used.get(round(zm, 2), 0)
        used[round(zm, 2)] = k + 1
        px, py = F.P((x - d / 2, cut, zm))
        sh.lead(F, (x - d / 2, cut, zm), f"Ø{fmt(d)} {tol}".strip(), -(px - xl) - 14 - 4 * k, 9 * k)
    if side:
        # baseline lengths from the bottom face, on the right
        zs = sorted({round(z, 3) for z in [bb.max.Z] + [z for (_, z0, z1, _) in steps for z in (z0, z1)]
                     if z > bb.min.Z + 1e-3})
        xr = bb.max.X
        for i, z in enumerate(zs):
            sh.dim(F, (xr, cut, bb.min.Z), (xr, cut, z), "v", 8 + 8 * i)
    if extra_dims:
        extra_dims(sh, V, sc)
    std_notes(sh, pid, notes)
    sh.frame()
    sh.save(sh_pdf[0])


sh_pdf = [None]


def draw_M03(pdf):
    x, y = st.RA_X, st.RA_Y

    def extra(sh, V, sc):
        F = V["front"]
        sh.dim(F, (x - 4, y, st.NUT_Z0), (x + 4, y, st.NUT_Z0), "h", -10, prefix="Ø", suffix=" thru (sight bore)")
        sh.lead(F, (x + 6, y, st.CROSS_PIN_Z), f"Ø3 cross hole thru, {fmt(st.CROSS_PIN_Z - st.NUT_Z0)} from bottom\n(drill with the plate M04 fitted)", 20, 10)
        sh.lead(F, (x + 7, y, (st.NUT_Z0 + st.BOT_SEAT_Z0) / 2), "M14 x 1 - 6g", 22, -4)
        sh.lead(F, (x + 7.5, y, (st.WASHER_Z1 + st.KNOB_Z1) / 2), "M15 x 1 - 6g", 26, 0)
    turned("M03", "RA shaft", "416 stainless (303 if a phone compass is used)",
           [(15.0, st.BOT_SEAT_Z0, st.BOSS_TOP, "k5"), (19.0, st.BOSS_TOP, st.SHOULDER_Z1, ""),
            (15.0, st.SHOULDER_Z1, st.TOP_BRG_Z0 + st.B6002[2], "g6"), (12.0, st.KNOB_Z1, st.SPIGOT_Z1, "h7")],
           extra_dims=extra,
           notes=["Turn between centres (60 deg centre chamfers on both ends of the Ø8 bore); journals concentric to 0.01 TIR.",
                  "Thread relief grooves 1 x 0.5 deep at each thread end (not modelled)."])


def draw_M03b(pdf):
    turned("M03b", "Clutch spacer sleeve", "6061-T6",
           [(20.0, st.SPACER_Z0, st.TOP_BRG_Z0, ""), (15.2, st.SPACER_Z0, st.TOP_BRG_Z0, "")],
           notes=["Faces parallel within 0.02."], side=True)


def draw_M04(pdf):
    x, y = st.RA_X, st.RA_Y

    def extra(sh, V, sc):
        F = V["front"]
        sh.dim(F, (x - 6, y, st.PLATE_Z0), (x + 6, y, st.PLATE_Z0), "h", -9, prefix="Ø", tol="H7",
               suffix=f" x {fmt(st.SPIGOT_Z1 - st.PLATE_Z0)} deep")
        sh.lead(F, (x - 3.97, y, st.PLATE_Z1 - 2), "3/8\"-16 UNC thru", -30, 14)
        sh.lead(F, (x + 20, y, st.CROSS_PIN_Z), f"Ø3 cross hole thru, {fmt(st.CROSS_PIN_Z - st.PLATE_Z0)} from bottom face\n2x pin 3 x 20.5, press flush with rim", 16, -16)
        sh.lead(F, (x + 24.6, y, st.PLATE_Z1 - 0.4), "0.8 x 0.8 rim relief", 18, 12)
    turned("M04", "Output plate", "6061-T6, black anodise",
           [(50.0, st.PLATE_Z0, st.PLATE_Z1, "")], extra_dims=extra, max_scale=2,
           notes=["Top face flat within 0.02, square to the Ø12 bore within 0.02."])


def draw_M04b(pdf):
    x, y = st.RA_X, st.RA_Y

    def extra(sh, V, sc):
        sh.lead(V["front"], (x + 20, y, st.KNOB_Z1 - 1), "36 flutes, Ø40 OD / Ø38 root\n(or straight knurl)", 30, 22)
        sh.lead(V["front"], (x + 7.5, y, (st.KNOB_Z0 + st.KNOB_Z1) / 2), "M15 x 1 - 6H thru", 30, -6)
    turned("M04b", "Clutch knob", "6061-T6, black anodise",
           [(40.0, st.KNOB_Z0, st.KNOB_Z1, "")], extra_dims=extra, max_scale=2,
           notes=["Bottom face square to the thread within 0.03 (it clamps the bearing stack)."])


def draw_M06(pdf):
    turned("M06", "Clutch bushing", "SAE 841 oil-impregnated bronze",
           [(20.0, st.WHEEL_Z0, st.WHEEL_Z1, "r6"), (15.0, st.WHEEL_Z0, st.WHEEL_Z1, "H7 after pressing")], max_scale=5,
           notes=["Press into the wheel bore, then size the bore to Ø15 H7."])


# ---------------------------------------------------------------- M05 carriage
def draw_M05(pdf):
    s = part("M05")
    V = dict(top=View("top", s), front=View("front", s, section=("y", st.WORM_Y, +1)),
             right=View("right", s), iso=View("iso", s))
    sc = layout(V, holes=True)
    sh = Sheet("M05", "Worm carriage", "6061-T6", sc)
    T, F, R = V["top"], V["front"], V["right"]
    sh.draw_view(T, "TOP")
    sh.draw_view(F, "SECTION A-A (through worm axis)", centers=False)
    sh.draw_view(R, "RIGHT (+X)")
    sh.draw_view(V["iso"], centers=False)
    x0, x1, y0, y1 = st.CAR_X0, st.CAR_X1, st.CAR_Y0, st.CAR_Y1
    wy, wz = st.WORM_Y, st.WORM_Z
    sh.cut_marker(T, (x0, wy, st.CAR_BASE_Z1), (x1, wy, st.CAR_BASE_Z1), "A", look=(0, 1))
    sh.axis_line(F, (x0, wy, wz), (x1, wy, wz))
    zt = st.UPRIGHT_Z1
    sh.dim(T, (x0, y1, 0), (x1, y1, 0), "h", 9)
    sh.dim(T, (x0, y0, 0), (x0, y1, 0), "v", -10)
    (ul0, ul1), (ur0, ur1) = st.UPRIGHTS
    zb = st.FLOOR
    sh.dim(F, (x0, wy, zb), (ul0, wy, zb), "h", -9)
    sh.dim(F, (ul0, wy, zb), (ul1, wy, zb), "h", -9)
    sh.dim(F, (ul1, wy, zb), (ur0, wy, zb), "h", -9)
    sh.dim(F, (ur0, wy, zb), (ur1, wy, zb), "h", -9)
    sh.dim(F, (ur1, wy, zb), (x1, wy, zb), "h", -9)
    sh.dim(F, (x0, wy, st.FLOOR), (x0, wy, st.CAR_BASE_Z1), "v", -8)
    sh.dim(F, (x0, wy, st.FLOOR), (x0, wy, zt), "v", -16)
    sh.dim(F, (x1, wy, st.FLOOR), (x1, wy, wz), "v", 10)
    sh.lead(F, (st.BRG_X[0][0] + 2.5, wy, wz + 5.5), f"Ø11 K6 x 5 deep from outside\nØ8.5 thru (1 mm shoulder)", -30, 16)
    sh.lead(F, (st.BRG_X[1][1] - 2.5, wy, wz + 5.5), "Ø11 K6 x 5 deep from outside", 12, 16)
    sh.dim(R, (x1, -28.5, zt), (x1, -13.5, zt), "h", 8)
    dat = (x0, y0, st.FLOOR)
    sh.hole("A1", T, (st.PIVOT_X, wy, st.CAR_BASE_Z1), f"Ø{fmt(2 * st.PIVOT_HOLE_R)} H7 thru, ream (pivot, Ø4 shoulder)", dat)
    sh.hole("B1", T, (st.SPRING_X, y0, st.SPRING_Z), f"Ø5 x 4 deep in -Y face, Z {fmt(st.SPRING_Z - st.FLOOR)}", dat)
    std_notes(sh, "M05", ["Line-bore Ø8.5 through both uprights in one pass; counterbore each side, indicating on the Ø8.5.",
                          "Counterbores coaxial within 0.01, square to their shoulders within 0.01.",
                          "Datum: lower-left of TOP view, Z0 = bottom face."])
    sh.frame()
    sh.save(pdf)


# ---------------------------------------------------------------- Oldham parts (axis along X)
def oldham(pid, name, material, dims, notes):
    s = part(pid)
    V = dict(top=View("top", s), front=View("front", s), right=View("right", s), iso=View("iso", s))
    sc = layout(V, extra=5)
    sh = Sheet(pid, name, material, sc)
    sh.draw_view(V["top"], "TOP")
    sh.draw_view(V["front"], "FRONT")
    sh.draw_view(V["right"], "RIGHT")
    sh.draw_view(V["iso"], centers=False)
    bb = s.bounding_box()
    y, z = st.WORM_Y, st.WORM_Z
    sh.axis_line(V["front"], (bb.min.X, y, z), (bb.max.X, y, z))
    sh.axis_line(V["top"], (bb.min.X, y, z), (bb.max.X, y, z))
    dims(sh, V, bb)
    std_notes(sh, pid, notes)
    sh.frame()
    sh.save(sh_pdf[0])


def draw_M07a(pdf):
    y, z = st.WORM_Y, st.WORM_Z
    x0 = st.OLD_X0

    def d(sh, V, bb):
        F, R = V["front"], V["right"]
        sh.dim(F, (x0, y, z + 6), (x0 + 5, y, z + 6), "h", 6)
        sh.dim(F, (x0 + 3.8, y, z + 6), (x0 + 5, y, z + 6), "h", 13, text="1.2 slot depth")
        sh.dim(R, (x0 + 5, y - 6, z), (x0 + 5, y + 6, z), "h", -14, prefix="Ø")
        sh.dim(R, (x0 + 5, y, z - 2.5), (x0 + 5, y, z + 2.5), "v", 16, prefix="Ø", tol="H7")
        sh.dim(F, (x0 + 5, y, z - 1.5), (x0 + 5, y, z + 1.5), "v", 8, text="3.0 slot", tol="+0.02/0")
        sh.lead(V["top"], (x0 + 1.9, y + 1.25, z + 6), "M3 set screw, tap Ø2.5", 14, 10)
    oldham("M07a", "Oldham hub, worm side", "6061-T6", d,
           ["M3 set screw radial at mid-length, 90 deg from the slot.", "Slot runs across Y (parallel to the carriage swing)."])


def draw_M07b(pdf):
    y, z = st.WORM_Y, st.WORM_Z
    a = st.OLD_X0 + 5.2

    def d(sh, V, bb):
        F, R = V["front"], V["right"]
        sh.dim(F, (a - 1, y, z + 6), (a + 2.6, y, z + 6), "h", 8, text="3.6 overall")
        sh.dim(F, (a, y, z - 6), (a + 1.6, y, z - 6), "h", -8, text="1.6 disc")
        sh.dim(R, (a, y - 6, z), (a, y + 6, z), "h", -14, prefix="Ø")
        tw = st.OLD_TONGUE_W / 2
        sh.dim(R, (a, y + 8, z - tw), (a, y + 8, z + tw), "v", 4, text="3.0 tongue", tol="-0.02/-0.04")
    oldham("M07b", "Oldham disc", "Delrin (acetal)", d,
           ["Tongues 1.0 high at 90 deg on opposite faces; fit each tongue to its own slot."])


def draw_M07c(pdf):
    y, z = st.WORM_Y, st.WORM_Z
    h0 = st.OLD_X0 + 6.8 + 0.2

    def d(sh, V, bb):
        F, R = V["front"], V["right"]
        sh.dim(F, (h0, y, z + 6), (h0 + 5, y, z + 6), "h", 6)
        sh.dim(R, (h0, y - 6, z), (h0, y + 6, z), "h", -14, prefix="Ø")
        sh.dim(R, (h0, y, z - 2.5), (h0, y, z + 2.5), "v", 16, prefix="Ø", tol="H7")
        sh.dim(R, (h0, y - 1.5, z + 6), (h0, y + 1.5, z + 6), "h", 6, text="3.0 slot", tol="+0.02/0")
        sh.lead(F, (h0 + 3.1, y, z + 1.25), "M3 set screw, tap Ø2.5", 14, 14)
    oldham("M07c", "Oldham hub, motor side", "6061-T6", d,
           ["M3 set screw radial at mid-length onto the motor shaft flat.", "Slot runs across Z, 3.0 wide x 1.2 deep."])


DRAW = {"M01": draw_M01, "M02": draw_M02, "M03": draw_M03, "M03b": draw_M03b, "M04": draw_M04,
        "M04b": draw_M04b, "M05": draw_M05, "M06": draw_M06, "M07a": draw_M07a, "M07b": draw_M07b,
        "M07c": draw_M07c}


def main(argv):
    global P
    P = bc.parts()
    want = argv or list(DRAW)
    OUT.mkdir(parents=True, exist_ok=True)
    book = PdfPages(OUT / "Tracker_Mk1_box_drawings.pdf") if not argv else None
    sh_pdf[0] = book
    for pid in want:
        DRAW[pid](book)
        print("drew", pid)
    if book:
        book.close()
        print("wrote", OUT / "Tracker_Mk1_box_drawings.pdf")


if __name__ == "__main__":
    main(sys.argv[1:])
