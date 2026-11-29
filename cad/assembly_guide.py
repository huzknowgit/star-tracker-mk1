"""
Tracker Mk1 box: step-by-step assembly guide (PDF).

Every picture is rendered from the same solids as the STEP files: the parts
being fitted in a step are pulled out along the direction they go in, with a
red line back to where they end up; what is already built is drawn in place
(the housing see-through when the work is inside it).

    .venv\\Scripts\\python cad\\assembly_guide.py           # -> cad/out/assembly/
    .venv\\Scripts\\python cad\\assembly_guide.py --pages   # also a PNG of every page

The wheel is drawn with the quick placeholder teeth (it only changes the look;
the hobbed wheel takes minutes to generate and is checked by the tests).
"""
from __future__ import annotations

import argparse
import sys
import textwrap
from dataclasses import dataclass, field
from pathlib import Path

import vtk

sys.path.insert(0, str(Path(__file__).parent))
import render as rd  # noqa: E402
import star_tracker as st  # noqa: E402

OUT = Path(__file__).parent / "out" / "assembly"
IMG_W, IMG_H = 1500, 1150
RED = (0.69, 0.16, 0.13)


# =============================================================================
# STEPS
# =============================================================================
@dataclass
class Step:
    title: str
    new: dict                       # pid -> explode offset (dx, dy, dz)
    context: tuple                  # pids already built and shown in place
    view: tuple                     # camera direction
    text: list                      # numbered instructions
    note: str = ""
    up: tuple = (0, 0, 1)
    zoom: float = 1.0
    ghost: tuple = ()               # context pids drawn see-through
    hardware: list = field(default_factory=list)   # extra bits not in the model
    labels: dict = None             # pid -> label text (default: every new part, by its ID)
    parts: list = None              # (id, name) lines for the PARTS list (default: the new parts)
    label_mode: str = "side"        # "side": labels beside the parts; "updown": above / below


HOUSING_GHOST = ("M01",)
RA_CORE = ("M03", "B04", "B21", "B12")
CLUTCH = ("B09", "B01", "M06", "B10", "M03b")
CARRIAGE = ("M05", "B06", "B07", "B03", "B17", "B02", "B18", "B19", "B20", "M07a", "M07b")
MOTOR = ("B08", "M07c")
ELEC = ("E01", "E02", "E03", "E04", "E05")


def lift(dz, pids):
    return {p: (0, 0, dz) for p in pids}


STEPS = [
    Step("Prepare the housing",
         {"M01": (0, 0, 0), "B60": (0, 0, 22)}, (), (0.9, -1.25, 1.0), zoom=1.25,
         text=["Deburr every edge. Blow out and chase every tapped hole: 5 x M3 lid, M3 pivot, "
               "4 x M2.5 standoffs, M5 spring screw, 3/8\"-16 and 1/4\"-20 in the floor, 2 x M5 wedge bolts.",
               "Press the two B60 dowels into the reamed holes G1 / G2 in the wall tops. "
               "Press against a 4.0 mm spacer so both stand exactly 4 mm proud.",
               "Trial-fit the lid M02: it should slide down the dowels by hand and sit flat with no rock. "
               "Lift it off again and set it aside."],
         note="The dowels are a press fit in the housing and a slip fit in the lid. If the lid binds, "
              "ease the lid holes, never the housing."),

    Step("RA shaft cartridge",
         {"B04": (0, 0, -32)}, ("M03",), (1.0, -1.2, 0.35), zoom=1.15,
         text=["Check the RA shaft M03: both threads clean, the 8 mm sight bore clear end to end, "
               "no burrs on the journals.",
               "Press the bottom bearing B04 onto the bottom 15 k5 journal, up to the 19 mm shoulder. "
               "Push on the inner ring only, with a tube of about 15.5 bore over the shaft end.",
               "Spin the bearing: smooth, no catch."],
         note="Or warm the bearing to 80 C (no hotter: 2RS seals) and it drops on. Never press "
              "through the balls or the seals."),

    Step("Fit the shaft into the housing",
         {"M03": (0, 0, 46), "B04": (0, 0, 46), "B21": (0, 0, 26), "B12": (0, 0, -26)},
         ("M01",), (1.0, -1.3, 0.55), ghost=HOUSING_GHOST, zoom=1.2,
         text=["Warm the housing to about 80 C round the boss (oven or heat gun). The 32 K7 seat grows "
               "about 0.04 mm and the cartridge drops in. Cold, press on the outer ring only with a tube "
               "of about 24 bore x 31 OD.",
               "Lower the cartridge in until the outer ring of B04 sits on the ledge.",
               "Fit the DIN 472-32 circlip B21 in the groove above the bearing with internal circlip pliers. "
               "Check it is seated all the way round.",
               "From underneath, run the M14x1 slotted nut B12 onto the shaft and tighten it against the "
               "inner ring with a pin spanner while you hold the shaft. Thread-locker 243.",
               "Check: the shaft turns freely and has no end play."],
         note="B04 is the locating bearing: ledge below, circlip above, shoulder and nut on the inner ring. "
              "All the RA axial load goes through it."),

    Step("Clutch stack and worm wheel",
         {"B09": (0, 0, 14), "B01": (0, 0, 26), "M06": (0, 0, 26), "B10": (0, 0, 38), "M03b": (0, 0, 54)},
         RA_CORE, (1.0, -1.3, 0.55), ghost=HOUSING_GHOST, zoom=1.2,
         labels={"B09": "B09", "B01": "B01 + M06", "B10": "B10", "M03b": "M03b"},
         text=["Press the bronze bushing M06 into the wheel B01, flush both faces. If the bought wheel's "
               "bore is not 20, bore it first, indicating on the teeth, not the hub.",
               "Check that the bushing still slides on the shaft: 15 H7 on 15 g6.",
               "Slide onto the shaft, in this order: fibre washer B09, the wheel, fibre washer B10, "
               "then the spacer sleeve M03b.",
               "The wheel must turn freely on the bushing with the stack loose."],
         note="The fibre washers are the clutch. Keep them dry and free of grease. One drop of light oil "
              "on the bushing only."),

    Step("Motor and motor-side Oldham hub",
         {"B08": (40, 0, 0), "M07c": (-14, 0, 0)},
         RA_CORE + CLUTCH + ("M01",), (1.0, -0.9, 0.55), ghost=HOUSING_GHOST, zoom=1.2,
         text=["Fit the pancake NEMA 17 B08 on the outside of the +X wall, its spigot in the 22.5 pocket "
               "and its shaft into the box. Turn it so the leads point towards the board corner (+Y).",
               "From inside the box, fit 4 x M3 x 8 cap screws through the wall into the motor. Check your "
               "motor's thread depth first: the screws must not bottom.",
               "Slide the hub M07c onto the motor shaft with its set screw over the shaft flat. Leave it "
               "loose for now: it gets set in step 7.",
               "Turn the motor shaft so the slot in M07c is vertical."],
         hardware=["4 x M3 x 8 socket cap screws"]),

    Step("Worm carriage sub-assembly",
         {"B06": (-16, 0, 0), "B07": (16, 0, 0), "B03": (-46, 0, 0), "B17": (0, 0, 16), "B02": (0, 0, 24),
          "B18": (0, 0, 16), "B19": (-34, 0, 0), "B20": (24, 0, 0), "M07a": (32, 0, 0), "M07b": (42, 0, 0)},
         ("M05",), (0.35, -1.25, 0.75), zoom=1.15, label_mode="updown",
         text=["Press the 685 bearings into the carriage M05 from outside, B06 left (-X) and B07 right, "
               "pushing on the outer ring down onto the 1 mm shoulders.",
               "Hold the left spacer B17, the worm B02 and the right spacer B18 in line between the "
               "uprights. Slide the 5 mm shaft B03 in from the left through B06, B17, B02, B18 and B07.",
               "Right end: shim B20, then the Oldham hub M07a. Left end: the collar B19, step towards the "
               "bearing.",
               "Preload: tighten the M07a set screw, push the collar hard towards the carriage and tighten "
               "its set screw. Then lock the worm's own set screw. Thread-locker 222 on all three.",
               "Check: the shaft turns smoothly with no end play you can feel. Indicate it if you can: "
               "under 0.005 mm. Fit the Oldham disc M07b in the slot of M07a."],
         note="End play in the worm shows up directly as tracking error. This is the step to take time over.",
         hardware=["3 x M3 cup-point set screws (B19, M07a, M07c) if not supplied"]),

    Step("Fit the carriage",
         {**lift(36, CARRIAGE), "B13": (0, 0, 70)},
         RA_CORE + CLUTCH + MOTOR + ("M01",), (0.55, -1.25, 0.9), ghost=HOUSING_GHOST, zoom=1.2,
         labels={"M05": "Carriage (step 6)", "B13": "B13"},
         parts=[("M05", "Worm carriage, built up in step 6"),
                ("B13", "Pivot shoulder screw M3, 4x6 shoulder")],
         text=["Hold the worm towards the -Y wall, away from the wheel, and lower the carriage in. The free "
               "tongue of the disc M07b drops into the vertical slot of M07c; the pivot bore lands over the "
               "M3 tapped hole at the motor end.",
               "Let the carriage swing in: the worm drops into the wheel at full depth.",
               "Fit the shoulder screw B13 through the pivot bore and tighten it. The head stands 0.05 mm "
               "clear, so the carriage swings freely with no shake.",
               "Slide M07c along the motor shaft until the disc has a little end float, about 0.2 mm each "
               "side, and tighten its set screw on the flat."],
         note="If the worm won't go in, back the carriage further towards -Y: it must come in from the "
              "side, not straight down past the wheel's throat."),

    Step("Mesh preload spring",
         {"B14": (0, -16, 0), "B15": (0, -40, 0)},
         RA_CORE + CLUTCH + MOTOR + CARRIAGE + ("B13", "M01"), (-0.55, -1.25, 0.5),
         ghost=HOUSING_GHOST, zoom=1.35,
         text=["Drop the spring B14 into the pocket at the free (-X) end of the carriage.",
               "From outside, run the M5 set screw B15 into the -Y wall until it just touches the spring, "
               "with the worm fully in mesh.",
               "Then turn it 3 more turns (about 2.4 mm). That compresses the spring from 15 to about "
               "12.5 mm: about 13 N on the mesh.",
               "Turn the motor shaft by hand: the wheel follows smoothly, with no tight spots and no "
               "knocking, all the way round."],
         note="More preload is not better: it adds friction. Less lets the worm climb out under load. "
              "The design value is 1.9 x the separating force."),

    Step("Electronics",
         {"E05": (0, 0, 14), "E03": (0, 0, 30), "E01": (0, 0, 30), "E02": (0, 0, 30), "E04": (0, 0, 30)},
         RA_CORE + CLUTCH + MOTOR + CARRIAGE + ("B13", "B14", "B15", "M01"), (0.85, -1.0, 1.1),
         ghost=HOUSING_GHOST, zoom=1.25,
         text=["Screw the 4 M2.5 standoffs E05 into the floor.",
               "Build the board first: TMC2209 E03 underneath, ESP32-C3 E02 on top, USB-C breakout E04 at "
               "the +X edge so it lines up with the wall cut-out.",
               "Wire the motor to the TMC2209 (A1/A2, B1/B2) and set the driver current before the first "
               "power-up.",
               "Screw the board to the standoffs. Plug a USB-C cable in from outside to check the port "
               "lines up."],
         hardware=["4 x M2.5 x 5 screws", "Hook-up wire, heat shrink"]),

    Step("Top bearing and lid",
         {"B05": (0, 0, 40), "M02": (0, 0, 62)},
         RA_CORE + CLUTCH + MOTOR + CARRIAGE + ELEC + ("B13", "B14", "B15", "B60", "M01"),
         (0.9, -1.25, 0.9), zoom=1.15,
         text=["Wire the lid's switches and LED to the board.",
               "Slide the top bearing B05 down the shaft's top journal (15 g6, a slide fit) onto the "
               "spacer sleeve M03b.",
               "Lower the lid M02 onto the two dowels. Its seat goes over B05 (32 H7, slide fit).",
               "Fit 5 x M3 x 12 cap screws. Snug them in a cross pattern, about 1 Nm.",
               "Check: the shaft still turns freely. A tight shaft here means the two bearing seats are "
               "not lined up."],
         note="B05 floats axially on purpose, with 0.3 mm free under its outer ring. Don't shim it.",
         hardware=["5 x M3 x 12 socket cap screws"]),

    Step("Clutch knob and output plate",
         {"B11": (0, 0, 14), "M04b": (0, 0, 28), "M04": (0, 0, 48), "B16": (0, 34, 48), "B16b": (0, -34, 48)},
         RA_CORE + CLUTCH + MOTOR + CARRIAGE + ELEC + ("B05", "B13", "B14", "B15", "B60", "M01", "M02"),
         (0.9, -1.25, 0.75), zoom=1.15,
         labels={"B11": "B11", "M04b": "M04b", "M04": "M04", "B16": "B16", "B16b": "B16"},
         text=["Drop the thrust washer B11 onto the top bearing's inner ring.",
               "Screw the clutch knob M04b onto the M15x1 thread.",
               "Fit the output plate M04 on the 12 h7 spigot and line up the cross holes with a 3 mm pin "
               "used as a pilot.",
               "Press the two B16 drive pins in from each side until they are flush with the rim, "
               "supporting the plate on the opposite side.",
               "Look down the 3/8\"-16 thread: the 8 mm sight bore must be clear right through the box."],
         note="Pinning the plate makes the knob captive. Do this last, once everything else checks out."),
]


# =============================================================================
# RENDER
# =============================================================================
_PD = {}


def polydata(p):
    if p.pid not in _PD:
        _PD[p.pid] = rd.polydata(p.shape) if p.shape is not None and p.shape.volume > 1e-6 else None
    return _PD[p.pid]


def actor(p, offset=(0, 0, 0), opacity=1.0, edges=True):
    pd = polydata(p)
    if pd is None:
        return []
    nrm = vtk.vtkPolyDataNormals()
    nrm.SetInputData(pd)
    nrm.SetFeatureAngle(32)
    nrm.SplittingOn()
    nrm.ConsistencyOn()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(nrm.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    r, g, b = tuple(p.color)[:3]
    pr = a.GetProperty()
    pr.SetColor(r, g, b)
    pr.SetOpacity(opacity)
    pr.SetAmbient(0.18)
    pr.SetDiffuse(0.78)
    pr.SetSpecular(0.25)
    pr.SetSpecularPower(25)
    a.SetPosition(*offset)
    out = [a]
    if edges:
        fe = vtk.vtkFeatureEdges()
        fe.SetInputData(pd)
        fe.SetFeatureAngle(38)
        fe.BoundaryEdgesOn()
        fe.FeatureEdgesOn()
        fe.ManifoldEdgesOff()
        fe.NonManifoldEdgesOff()
        fe.ColoringOff()
        em = vtk.vtkPolyDataMapper()
        em.SetInputConnection(fe.GetOutputPort())
        ea = vtk.vtkActor()
        ea.SetMapper(em)
        dark = (r + g + b) / 3 < 0.3
        ea.GetProperty().SetColor(*((0.45, 0.47, 0.5) if dark else (0.12, 0.13, 0.15)))
        ea.GetProperty().SetLineWidth(1.2)
        ea.GetProperty().SetOpacity(0.75 * opacity if opacity > 0.5 else 0.25)
        ea.SetPosition(*offset)
        out.append(ea)
    return out


def line(p0, p1):
    ls = vtk.vtkLineSource()
    ls.SetPoint1(*p0)
    ls.SetPoint2(*p1)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(ls.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*RED)
    a.GetProperty().SetLineWidth(2.0)
    a.GetProperty().SetOpacity(0.8)
    return a


def centre(p):
    bb = p.shape.bounding_box()
    return ((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2)


def render_scene(P, new, context, view, path, up=(0, 0, 1), zoom=1.0, ghost=(), labelled=None):
    """Render; return {pid: (x, y)} image-pixel anchor points (origin top-left) for the new parts."""
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.SetUseDepthPeeling(1)
    ren.SetMaximumNumberOfPeels(12)
    lk = vtk.vtkLightKit()
    lk.SetKeyLightIntensity(0.85)
    lk.AddLightsToRenderer(ren)
    for pid in context:
        if pid in new:
            continue
        for a in actor(P[pid], opacity=0.22 if pid in ghost else 1.0):
            ren.AddActor(a)
    for pid, off in new.items():
        for a in actor(P[pid], off):
            ren.AddActor(a)
        if any(abs(v) > 1e-6 for v in off) and (labelled is None or pid in labelled):
            c = centre(P[pid])
            ren.AddActor(line(c, tuple(c[i] + off[i] for i in range(3))))
    rd.camera(ren, view, up=up, zoom=zoom)

    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetAlphaBitPlanes(1)
    rw.SetMultiSamples(0)
    rw.SetSize(IMG_W, IMG_H)
    rw.AddRenderer(ren)
    rw.Render()
    # anchors: the exploded part's centre, projected
    anchors = {}
    for pid, off in new.items():
        if labelled is not None and pid not in labelled:
            continue
        c = centre(P[pid])
        w = tuple(c[i] + off[i] for i in range(3))
        ren.SetWorldPoint(*w, 1.0)
        ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        anchors[pid] = (x, IMG_H - y)
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.SetInputBufferTypeToRGB()
    w2i.ReadFrontBufferOff()
    w2i.Update()
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(str(path))
    wr.SetInputConnection(w2i.GetOutputPort())
    wr.Write()
    rw.Finalize()
    print("wrote", path)
    return anchors


def tracker_parts():
    # quick placeholder teeth for the pictures (see module docstring)
    st.worm_wheel = st.worm_wheel_placeholder
    P = {p.pid: p for p in st.tracker_parts()}
    # the two drive pins as separate solids, so they can be pulled out each way
    x, y, z, r0 = st.RA_X, st.RA_Y, st.CROSS_PIN_Z, st.DRIVE_PIN_R0
    pin = P["B16"]
    P["B16"] = st.P("B16", pin.name, st.cy(1.5, y + r0, y + 24.6, x, z), pin.color, pin.kind)
    P["B16b"] = st.P("B16b", pin.name, st.cy(1.5, y - 24.6, y - r0, x, z), pin.color, pin.kind)
    return P


# =============================================================================
# PDF
# =============================================================================
A4 = (11.69, 8.27)                       # landscape, inches
INK = "#1b1d21"
GREY = "#6b7078"
ACCENT = "#b02a21"
TITLE = "Tracker Mk1 box: assembly guide"


def page(pdf_pages, n, header):
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=A4)
    fig.patch.set_facecolor("white")
    fig.text(0.035, 0.945, header, fontsize=19, weight="bold", color=INK, va="baseline")
    fig.add_artist(plt.Line2D([0.035, 0.965], [0.925, 0.925], color=INK, lw=1.0))
    fig.text(0.035, 0.03, TITLE, fontsize=8, color=GREY)
    fig.text(0.965, 0.03, f"{n}", fontsize=8, color=GREY, ha="right")
    return fig


def wrap_block(fig, x, y, text, width, size=9.2, color=INK, lh=1.38, weight="normal", indent=""):
    lines = textwrap.wrap(text, width, subsequent_indent=indent) or [""]
    step = size * lh / 72 / A4[1]
    for ln in lines:
        fig.text(x, y, ln, fontsize=size, color=color, weight=weight, va="top", family="DejaVu Sans")
        y -= step
    return y


def label_positions(anchors, w, h, mode="side"):
    """Labels beside the parts (mode "side") or above / below them ("updown"),
    then pushed apart so none overlap."""
    if not anchors:
        return {}
    xs = [a[0] for a in anchors.values()]
    ys = [a[1] for a in anchors.values()]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    pos = {}
    for k, (pid, (x, y)) in enumerate(sorted(anchors.items(), key=lambda kv: kv[1][0])):
        if mode == "updown":
            pos[pid] = [x, y + (-110 if k % 2 == 0 else 110)]
        else:
            side = 1 if x >= cx else -1
            if max(xs) - min(xs) < 120:              # a vertical stack: all on one side
                side = 1
            pos[pid] = [x + side * 200, y]
    keys = list(pos)
    for _ in range(400):
        moved = False
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = pos[keys[i]], pos[keys[j]]
                if abs(a[0] - b[0]) < 140 and abs(a[1] - b[1]) < 50:
                    if mode == "updown":
                        sgn = 1 if a[0] <= b[0] else -1
                        a[0] -= 5 * sgn
                        b[0] += 5 * sgn
                    else:
                        sgn = 1 if a[1] <= b[1] else -1
                        a[1] -= 5 * sgn
                        b[1] += 5 * sgn
                    moved = True
        if not moved:
            break
    return {k: (min(max(v[0], 60), w - 60), min(max(v[1], 30), h - 30)) for k, v in pos.items()}


def step_page(pdf, n, i, step, img, anchors, P):
    import matplotlib.image as mpimg
    fig = page(pdf, n, f"Step {i}   {step.title}")
    ax = fig.add_axes([0.02, 0.07, 0.60, 0.84])
    im = mpimg.imread(img)
    ax.imshow(im)
    ax.set_axis_off()
    labels = step.labels or {p: p for p in step.new}
    for pid, (lx, ly) in label_positions(anchors, IMG_W, IMG_H, step.label_mode).items():
        x, y = anchors[pid]
        ax.annotate(labels[pid], xy=(x, y), xytext=(lx, ly), fontsize=9.5, weight="bold", color=INK,
                    ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.28", fc="white", ec=ACCENT, lw=1.0),
                    arrowprops=dict(arrowstyle="-", color=ACCENT, lw=0.9, shrinkA=0, shrinkB=2))

    x0, y = 0.645, 0.885
    fig.text(x0, y, "PARTS", fontsize=8.5, weight="bold", color=ACCENT, va="top")
    y -= 0.03
    lines = step.parts or [(p, P[p].name) for p in step.new if p != "B16b"]
    for pid, name in lines:
        y = wrap_block(fig, x0, y, f"{pid}   {name}", 62, size=8.6, indent="        ")
    for h in step.hardware:
        y = wrap_block(fig, x0, y, f"+     {h}", 62, size=8.6, color=GREY, indent="        ")
    y -= 0.02
    fig.text(x0, y, "DO", fontsize=8.5, weight="bold", color=ACCENT, va="top")
    y -= 0.03
    for k, t in enumerate(step.text, 1):
        fig.text(x0, y, f"{k}", fontsize=9.2, weight="bold", color=ACCENT, va="top")
        y = wrap_block(fig, x0 + 0.018, y, t, 58) - 0.009
    if step.note:
        y -= 0.01
        lines = textwrap.wrap(step.note, 60)
        hgt = len(lines) * 8.8 * 1.38 / 72 / A4[1] + 0.02
        fig.add_artist(__import__("matplotlib.patches", fromlist=["x"]).FancyBboxPatch(
            (x0 - 0.006, y - hgt + 0.006), 0.326, hgt, boxstyle="round,pad=0.004,rounding_size=0.006",
            fc="#f6efe6", ec="#d9c3a6", lw=0.8, transform=fig.transFigure))
        wrap_block(fig, x0 + 0.004, y - 0.004, step.note, 60, size=8.8, color="#4a3a28")
    pdf.savefig(fig)
    return fig


def cover_page(pdf, img):
    import matplotlib.image as mpimg
    fig = page(pdf, 1, "Tracker Mk1 box")
    fig.text(0.035, 0.885, "Assembly guide: RA drive, worm carriage, motor, electronics, lid, clutch",
             fontsize=11, color=GREY, va="top")
    ax = fig.add_axes([0.05, 0.08, 0.56, 0.78])
    ax.imshow(mpimg.imread(img))
    ax.set_axis_off()
    x0, y = 0.64, 0.80
    rows = [("Steps", f"{len(STEPS)}, in order: each one needs the one before"),
            ("Parts", "11 machined (M01-M07c), 21 bought, 5 electronics"),
            ("Worm set", "bought as a matched m0.5 100:1 pair (B01 + B02)"),
            ("Box", "95 x 85 x 48 mm, 120 x 85 x 81 with motor, knob, plate"),
            ("Drawings", "Tracker_Mk1_box_drawings.pdf (M01-M07c)"),
            ("Part sheets", "cad/out/box/<ID>/README.md: fits, mates, clearances")]
    for k, v in rows:
        fig.text(x0, y, k.upper(), fontsize=8, weight="bold", color=ACCENT, va="top")
        y = wrap_block(fig, x0 + 0.095, y, v, 40, size=9.5) - 0.012
    y -= 0.02
    y = wrap_block(fig, x0, y, "How to read the pictures", 60, size=9.5, weight="bold")
    wrap_block(fig, x0, y - 0.006,
               "The parts fitted in each step are pulled out along the way they go in; the red line runs "
               "back to where they end up. Parts already fitted are drawn in place, the housing "
               "see-through when the work is inside it. Pictures come from the same CAD solids as the STEP "
               "files.", 60, size=9)
    pdf.savefig(fig)


def prep_page(pdf, n):
    fig = page(pdf, n, "Before you start")
    cols = [
        ("TOOLS", [
            "Arbor press, or a vice with soft jaws",
            "Press tubes: ~15.5 bore (inner ring of the 6002 on the shaft), ~24 bore x 31 OD (outer ring of "
            "the 6002), ~11 OD (685 outer rings)",
            "Internal circlip pliers (32 mm)",
            "Pin spanner for the M14x1 slotted nut",
            "Hex keys 1.5, 2, 2.5; small torque screwdriver",
            "Taps to chase threads: M2.5, M3, M5, 1/4\"-20, 3/8\"-16",
            "Dial indicator for the worm end play (recommended)",
            "Oven or heat gun for the housing (step 3)"]),
        ("CONSUMABLES", [
            "Thread-locker 222 (set screws) and 243 (preload nut)",
            "Light machine oil for the bronze bushing",
            "A light grease for the worm mesh (a thin film on the worm)",
            "Isopropyl alcohol: clean every part before it goes in",
            "Keep the fibre clutch washers B09 / B10 dry: no oil, no grease"]),
        ("CHECK FIRST", [
            "Every machined part against its drawing, especially the fits: 32 K7 housing seat, 32 H7 lid seat, "
            "15 k5 / 15 g6 shaft journals, 11 K6 carriage counterbores, 4 H7 pivot",
            "The bought worm set against its spec: a = 30, wheel bore 20, face 6, worm 10 dia with a 5 bore. "
            "If it differs, update cad/worm_drive.py and rerun the checks before you machine",
            "Deburr everything. Chips in a bearing or the mesh show up as tracking error"]),
    ]
    x = 0.035
    for head, items in cols:
        y = 0.87
        fig.text(x, y, head, fontsize=9, weight="bold", color=ACCENT, va="top")
        y -= 0.04
        for it in items:
            fig.text(x, y, "-", fontsize=9.5, color=INK, va="top")
            y = wrap_block(fig, x + 0.014, y, it, 46, size=9.5) - 0.014
        x += 0.315
    pdf.savefig(fig)


BOM_STEP = {}
for _i, _s in enumerate(STEPS, 1):
    for _p in _s.new:
        BOM_STEP.setdefault(_p, _i)
QTY = {"B16": 2, "B60": 2, "E05": 4}
EXTRA = [("-", "M3 x 12 socket cap screws (lid)", "5", "bought", 10),
         ("-", "M3 x 8 socket cap screws (motor)", "4", "bought", 5),
         ("-", "M3 cup-point set screws (B19, M07a, M07c)", "3", "bought", 6),
         ("-", "M2.5 x 5 screws (board)", "4", "bought", 9)]


def bom_page(pdf, n, P):
    fig = page(pdf, n, "Parts checklist")
    rows = []
    for pid, p in P.items():
        if pid in BOM_STEP and pid != "B16b":
            rows.append((pid, p.name, str(QTY.get(pid, 1)), p.kind, BOM_STEP[pid]))
    rows += EXTRA
    order = {"machined": 0, "bought": 1, "electronics": 2}
    rows.sort(key=lambda r: (order.get(r[3], 3), r[0] == "-", r[0]))
    half = (len(rows) + 1) // 2
    for c, chunk in enumerate((rows[:half], rows[half:])):
        x = 0.035 + c * 0.475
        y = 0.88
        for hx, h in ((0, "ID"), (0.055, "PART"), (0.33, "QTY"), (0.37, "KIND"), (0.43, "STEP")):
            fig.text(x + hx, y, h, fontsize=8, weight="bold", color=ACCENT, va="top")
        y -= 0.032
        for r in chunk:
            fig.text(x, y, "□", fontsize=10, color=GREY, va="top")
            fig.text(x + 0.018, y, r[0], fontsize=8.8, weight="bold", color=INK, va="top")
            fig.text(x + 0.055, y, r[1][:46], fontsize=8.8, color=INK, va="top")
            fig.text(x + 0.335, y, r[2], fontsize=8.8, color=INK, va="top")
            fig.text(x + 0.37, y, r[3], fontsize=8.8, color=GREY, va="top")
            fig.text(x + 0.445, y, str(r[4]), fontsize=8.8, color=INK, va="top")
            y -= 0.0355
    pdf.savefig(fig)


def final_page(pdf, n, img):
    import matplotlib.image as mpimg
    fig = page(pdf, n, "Set up and check")
    ax = fig.add_axes([0.02, 0.07, 0.52, 0.80])
    ax.imshow(mpimg.imread(img))
    ax.set_axis_off()
    fig.text(0.035, 0.885, "Section through the RA axis, as built", fontsize=9, color=GREY, va="top")
    items = [
        ("Clutch", "Tighten the knob M04b by hand: the plate is now locked to the wheel and turns only with "
                   "the worm. Loosen it about a quarter turn and the plate swings freely by hand, so you can "
                   "point the camera. A firm hand grip (about 1 Nm) holds 2.1 x the torque of a 2 kg payload "
                   "40 mm off-axis."),
        ("Sight line", "Look down the plate's 3/8\"-16 thread: you should see straight out of the floor "
                       "through the 8 mm bore. Nothing may cross it."),
        ("Drive", "Power it from USB-C (5 V). Run a fast slew for a full turn of the wheel (100 worm turns) "
                  "and listen: no tight spots, no knocking. At the tracking rate the worm turns once every "
                  "862 s."),
        ("Mesh", "If the worm ever lifts or rattles under load, add half a turn on B15. If it is stiff, take "
                 "half a turn off. Change it half a turn at a time."),
        ("Mounting", "3/8\"-16 or 1/4\"-20 in the floor goes to the tripod or the wedge; 2 x M5 in the floor "
                     "for the wedge bolts. The ball head or phone cradle screws onto the plate's 3/8\"-16."),
        ("Taking it apart", "The B16 pins make the plate and knob captive. Everything below the lid comes "
                            "apart in reverse order of the steps."),
    ]
    x0, y = 0.575, 0.87
    for k, v in items:
        fig.text(x0, y, k.upper(), fontsize=8.5, weight="bold", color=ACCENT, va="top")
        y = wrap_block(fig, x0, y - 0.028, v, 66, size=9.2) - 0.018
    pdf.savefig(fig)


# =============================================================================
def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--pages", action="store_true", help="also write a PNG of every page")
    a = ap.parse_args(argv)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages

    img_dir = OUT / "img"
    img_dir.mkdir(parents=True, exist_ok=True)
    P = tracker_parts()

    cover = img_dir / "00_cover.png"
    render_scene(P, {}, tuple(P), (0.9, -1.2, 0.8), cover, zoom=1.25)
    shots = []
    for i, s in enumerate(STEPS, 1):
        path = img_dir / f"{i:02d}_{''.join(c if c.isalnum() else '_' for c in s.title.lower())}.png"
        anchors = render_scene(P, s.new, s.context + tuple(s.new), s.view, path, up=s.up, zoom=s.zoom,
                               ghost=s.ghost, labelled=s.labels)
        shots.append((path, anchors))

    section = Path(__file__).parent / "out" / "renders" / "05_section_ra_axis.png"
    pdf_path = OUT / "Tracker_Mk1_assembly_guide.pdf"
    figs = []
    with PdfPages(pdf_path) as pdf:
        cover_page(pdf, cover)
        figs.append(plt.gcf())
        prep_page(pdf, 2)
        figs.append(plt.gcf())
        bom_page(pdf, 3, P)
        figs.append(plt.gcf())
        for i, (s, (img, anchors)) in enumerate(zip(STEPS, shots), 1):
            figs.append(step_page(pdf, 3 + i, i, s, img, anchors, P))
        final_page(pdf, 4 + len(STEPS), section if section.exists() else cover)
        figs.append(plt.gcf())
        d = pdf.infodict()
        d["Title"] = TITLE
    print("wrote", pdf_path)
    if a.pages:
        pg = OUT / "pages"
        pg.mkdir(exist_ok=True)
        for k, f in enumerate(figs, 1):
            f.savefig(pg / f"page_{k:02d}.png", dpi=80)
    plt.close("all")


if __name__ == "__main__":
    main()
