"""Off-screen VTK renders of the Tracker Mk1 model.  Run after star_tracker.py.

    .venv\\Scripts\\python cad\\render.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import vtk

sys.path.insert(0, str(Path(__file__).parent))
import star_tracker as st  # noqa: E402

OUT = Path(__file__).parent / "out" / "renders"
W, H = 1600, 1100


# ----------------------------------------------------------------------------
def polydata(shape, tol=0.03, ang=0.15):
    verts, tris = shape.tessellate(tol, ang)
    pts = vtk.vtkPoints()
    for v in verts:
        pts.InsertNextPoint(v.X, v.Y, v.Z)
    cells = vtk.vtkCellArray()
    for t in tris:
        cells.InsertNextCell(3)
        for i in t:
            cells.InsertCellPoint(i)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    return pd


def add_shape(ren, shape, color, opacity=1.0, edges=True):
    if shape is None or shape.volume <= 1e-6:
        return
    pd = polydata(shape)
    nrm = vtk.vtkPolyDataNormals()
    nrm.SetInputData(pd)
    nrm.SetFeatureAngle(32)
    nrm.SplittingOn()
    nrm.ConsistencyOn()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(nrm.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    r, g, b = tuple(color)[:3]
    pr = a.GetProperty()
    pr.SetColor(r, g, b)
    pr.SetOpacity(opacity)
    pr.SetAmbient(0.18)
    pr.SetDiffuse(0.78)
    pr.SetSpecular(0.25)
    pr.SetSpecularPower(25)
    ren.AddActor(a)
    if edges:
        cl = vtk.vtkCleanPolyData()
        cl.SetInputData(pd)
        fe = vtk.vtkFeatureEdges()
        fe.SetInputConnection(cl.GetOutputPort())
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
        ea.GetProperty().SetOpacity(0.75 * opacity)
        ren.AddActor(ea)


def renderer(viewport=(0, 0, 1, 1), title=None):
    ren = vtk.vtkRenderer()
    ren.SetViewport(*viewport)
    ren.GradientBackgroundOn()
    ren.SetBackground(0.86, 0.88, 0.90)
    ren.SetBackground2(1.0, 1.0, 1.0)
    lk = vtk.vtkLightKit()
    lk.SetKeyLightIntensity(0.85)
    lk.AddLightsToRenderer(ren)
    if title:
        t = vtk.vtkTextActor()
        t.SetInput(title)
        tp = t.GetTextProperty()
        tp.SetFontSize(22)
        tp.SetColor(0.1, 0.1, 0.12)
        tp.BoldOn()
        t.SetPosition(16, 14)
        ren.AddViewProp(t)
    return ren


def caption(ren, text, xyz, offset=(40, 40)):
    c = vtk.vtkCaptionActor2D()
    c.SetCaption(text)
    c.SetAttachmentPoint(*xyz)
    c.BorderOff()
    c.LeaderOn()
    c.ThreeDimensionalLeaderOff()
    c.GetCaptionTextProperty().SetFontSize(17)
    c.GetCaptionTextProperty().SetColor(0.08, 0.08, 0.1)
    c.GetCaptionTextProperty().BoldOff()
    c.GetCaptionTextProperty().ItalicOff()
    c.GetCaptionTextProperty().ShadowOff()
    c.GetCaptionTextProperty().SetJustificationToLeft()
    c.GetProperty().SetColor(0.69, 0.16, 0.13)
    c.GetProperty().SetLineWidth(1.5)
    c.GetTextActor().SetTextScaleModeToNone()
    c.SetPosition(*offset)
    c.SetWidth(0.22)
    c.SetHeight(0.03)
    ren.AddViewProp(c)


def camera(ren, direction, up=(0, 0, 1), zoom=1.0, parallel=False, focal=None):
    ren.ResetCamera()
    cam = ren.GetActiveCamera()
    fp = focal or cam.GetFocalPoint()
    d = cam.GetDistance()
    n = sum(c * c for c in direction) ** 0.5
    cam.SetFocalPoint(*fp)
    cam.SetPosition(*(fp[i] + d * direction[i] / n for i in range(3)))
    cam.SetViewUp(*up)
    cam.SetParallelProjection(parallel)
    ren.ResetCamera()
    if focal:
        cam.SetFocalPoint(*focal)
        cam.SetPosition(*(focal[i] + cam.GetDistance() * direction[i] / n for i in range(3)))
    cam.Zoom(zoom)
    ren.ResetCameraClippingRange()


def save(renderers, path, size=(W, H)):
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetSize(*size)
    rw.SetMultiSamples(8)
    for r in renderers:
        rw.AddRenderer(r)
    rw.Render()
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


def add_parts(ren, parts, hide=(), opacity=None, cut=None):
    for p in parts:
        if p.pid in hide:
            continue
        s = p.shape
        if cut is not None:
            try:
                s = s & cut
            except Exception:
                continue
        op = (opacity or {}).get(p.pid, 1.0)
        add_shape(ren, s, p.color, op)


# ----------------------------------------------------------------------------
def main():
    OUT.mkdir(parents=True, exist_ok=True)
    tparts = st.tracker_parts()

    # 1. full assembly, iso, latitude 40
    lat = 40.0
    locs = st.frame_locations(lat, 0)
    full = st.place(tparts, locs) + st.place(st.wedge_parts(lat, 0), locs)
    ren = renderer(title="Tracker Mk1 on the auto polar align wedge  -  latitude 40 deg")
    add_parts(ren, full)
    g = st.alt_geometry(lat)

    def wpt(frame, x, y, z):
        v = locs[frame] * st.Pos(x, y, z)
        return tuple(v.position)

    caption(ren, "Output plate M04 (ball head here)", wpt("tracker", st.RA_X, st.RA_Y - 25, 81), (-330, 40))
    caption(ren, "Clutch knob M04b", wpt("tracker", st.RA_X, st.RA_Y - 20, 64), (-300, -10))
    caption(ren, "Tracker housing M01 + lid M02", wpt("tracker", -20, -42.5, 30), (-330, -60))
    caption(ren, "Seat plate M09 on hinge pin", wpt("seat", 4, -47.5, -6), (-300, -40))
    caption(ren, "T8x2 lead screw + nut trunnion M10b", wpt("altmotor", 0, 0, 120), (60, 30))
    caption(ren, "Alt motor in trunnion cradle M10a", wpt("altmotor", 21, -21, 20), (90, 10))
    caption(ren, "Az motor + M5 drive (M13)", (118, -94, 61), (70, 30))
    caption(ren, "Base M12, 3/8\"-16 tripod thread", (-45, -40, 8), (-200, -80))
    camera(ren, (-0.75, -1.1, 0.7), zoom=1.15)
    save([ren], OUT / "01_full_assembly_lat40.png")

    # 2. side views at 20 / 40 / 60
    rens = []
    for i, la in enumerate((st.LAT_MIN, 40.0, st.LAT_MAX)):
        lc = st.frame_locations(la, 0)
        ps = st.place(tparts, lc) + st.place(st.wedge_parts(la, 0), lc)
        r = renderer((i / 3, 0, (i + 1) / 3, 1), title=f"latitude {la:g} deg")
        add_parts(r, ps)
        camera(r, (0, -1, 0), zoom=1.0, parallel=True, focal=(40, 0, 80))
        r.GetActiveCamera().SetParallelScale(150)
        rens.append(r)
    save(rens, OUT / "02_side_lat20_40_60.png", size=(2100, 900))

    # 3. tracker iso
    ren = renderer(title="Tracker Mk1  -  95 x 85 mm box, 200 mm lens build")
    add_parts(ren, tparts)
    caption(ren, "M04 output plate (3/8\"-16)", (st.RA_X - 25, st.RA_Y, 80), (-200, 40))
    caption(ren, "M04b clutch knob", (st.RA_X - 20, st.RA_Y - 5, 64), (-200, 10))
    caption(ren, "M02 lid", (-40, -42.5, 53), (-150, -10))
    caption(ren, "M01 housing", (-30, -42.5, 20), (-160, -40))
    caption(ren, "Pancake NEMA 17", (72.5, -21, 40), (60, 40))
    caption(ren, "USB-C 5 V in", (47.5, st.USB_Y, st.USB_Z), (60, 30))
    camera(ren, (0.9, -1.2, 0.8), zoom=1.3)
    save([ren], OUT / "03_tracker_iso.png")

    # 4. tracker, lid off, from above
    hide = {"M02", "M04", "M04b", "B05", "B11", "B16"}
    ren = renderer(title="Inside the box (lid, knob, output plate removed)")
    add_parts(ren, tparts, hide=hide)
    caption(ren, "Worm wheel m0.5 x 100T", (st.RA_X - 19, st.RA_Y + 16, 32), (-120, 110))
    caption(ren, "Spacer M03b on RA shaft M03", (st.RA_X + 3, st.RA_Y + 9, 51), (60, 170))
    caption(ren, "Worm on spring-loaded carriage M05", (st.RA_X + 4, st.WORM_Y - 5, 33), (-120, -130))
    caption(ren, "Carriage pivot", (st.PIVOT_X, st.WORM_Y - 5, 16), (-170, -70))
    caption(ren, "Oldham coupler M07", (35, st.WORM_Y - 6, 29), (20, -150))
    caption(ren, "Preload set screw + spring", (st.SPRING_X, -42.5, st.SPRING_Z), (40, -60))
    caption(ren, "ESP32-C3 + TMC2209 board", (35, 20, 27), (90, 80))
    camera(ren, (0.25, -0.55, 1.0), up=(0, 1, 0), zoom=1.35)
    save([ren], OUT / "04_tracker_lid_off.png")

    # 5. section through the RA axis (plane X = RA_X), looking from +X
    cut = st.box(-200, st.RA_X, -200, 200, -200, 200)
    ren = renderer(title="Section through the RA axis  (X = -7.5)")
    add_parts(ren, tparts, cut=cut)
    caption(ren, "6002 (lid)", (st.RA_X, st.RA_Y + 14, 55.5), (90, 40))
    caption(ren, "6002 (floor)", (st.RA_X, st.RA_Y + 14, 12.5), (90, -30))
    caption(ren, "M14x1 preload nut", (st.RA_X, st.RA_Y + 9, 5.5), (90, -70))
    caption(ren, "Wheel + bronze bushing M06", (st.RA_X, st.RA_Y + 20, 29), (110, 0))
    caption(ren, "Worm (section)", (st.RA_X, st.WORM_Y, st.WORM_Z), (-200, -40))
    caption(ren, "8 mm sight bore", (st.RA_X, st.RA_Y, 40), (-200, 60))
    caption(ren, "Clutch: knob clamps the stack", (st.RA_X, st.RA_Y - 17, 64.5), (-260, 40))
    camera(ren, (1, 0, 0), zoom=1.12, parallel=False)
    save([ren], OUT / "05_section_ra_axis.png")

    # 6. section along the worm axis (plane Y = WORM_Y), looking from -Y
    cut = st.box(-200, 200, st.WORM_Y, 200, -200, 200)
    ren = renderer(title="Section along the worm axis  (Y = -21)")
    add_parts(ren, tparts, hide={"M02", "M04", "M04b", "B05", "B11", "B16"}, cut=cut)
    caption(ren, "685 bearings in the carriage", (st.BRG_X[1][0] + 2.5, st.WORM_Y, st.WORM_Z + 5.5), (-40, 90))
    caption(ren, "Oldham coupler", (33, st.WORM_Y, st.WORM_Z + 6), (40, 70))
    caption(ren, "Motor boss in wall recess", (46.5, st.WORM_Y, st.WORM_Z + 11), (60, 30))
    camera(ren, (0, -1, 0.15), zoom=1.45)
    save([ren], OUT / "06_section_worm_axis.png")

    # 7. wedge only, iso from the back (south-east)
    locs = st.frame_locations(40, 0)
    wp = st.place(st.wedge_parts(40, 0), locs)
    ren = renderer(title="Auto polar align wedge M09-M13 (tracker removed)  -  latitude 40 deg")
    add_parts(ren, wp)
    caption(ren, "Nut trunnion M10b + hangers M09b", wpt("nut", 0, -12, 8), (80, 40))
    caption(ren, "Hinge cheeks M11b", (st.PIN_X, -56, st.PIN_Z + 6), (-200, 40))
    caption(ren, "Az push lug M11d", (118, -6, 48), (40, 90))
    caption(ren, "Nut carrier + ball M13c", (123, -14, 50), (60, 40))
    caption(ren, "Return spring", (118, 25, 45), (60, 60))
    caption(ren, "Az clamp knob", (0, 35, st.AZ_Z1 + 6), (-160, 70))
    camera(ren, (1.0, -0.9, 0.75), zoom=1.0)
    save([ren], OUT / "07_wedge_only.png")


if __name__ == "__main__":
    main()
