"""
CAM-ready models (cad/cam_models.py) against the design models (cad/star_tracker.py).

    .venv\\Scripts\\python -m pytest cad\\tests\\test_cam_models.py -v

Each CAM model may differ from its design model only by the listed fit, thread and
manufacturability changes. The checks measure that difference and the key diameters.
"""
import math
import sys
from pathlib import Path

import pytest
from build123d import GeomType

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cam_models as cm  # noqa: E402
import star_tracker as st  # noqa: E402


@pytest.fixture(scope="session")
def design():
    h1, d, h2 = st.m07_oldham()
    return {"M01": st.m01_housing(), "M02": st.m02_lid(), "M03": st.m03_ra_shaft(),
            "M03b": st.m03b_spacer(), "M04": st.m04_output_plate(), "M04b": st.m04b_clutch_knob(),
            "M05": st.m05_worm_carriage(), "M06": st.m06_clutch_bushing(),
            "M07a": h1, "M07b": d, "M07c": h2}


@pytest.fixture(scope="session")
def cam():
    """CAM shapes in the TRACKER frame (before they are moved to their machining frames)."""
    h1, d, h2 = cm.m07()
    return {"M01": cm.m01(), "M02": cm.m02(), "M03": cm.m03(), "M03b": cm.m03b(), "M04": cm.m04(),
            "M04b": cm.m04b(), "M05": cm.m05(), "M06": cm.m06(), "M07a": h1, "M07b": d, "M07c": h2}


# Largest allowed |volume change|, mm3. Fits move walls by microns; the thread, relief,
# chamfer and flute changes are bigger and are listed here on purpose. (A XOR volume
# would be better, but OCC booleans fail on faces a few microns apart.)
MAX_DIFF = {"M01": 3.0, "M02": 7.0, "M03": 150.0, "M03b": 0.001, "M04": 2.5,
            "M04b": 700.0, "M05": 1.0, "M06": 8.0, "M07a": 1.0, "M07b": 0.001, "M07c": 1.0}
BBOX_CHANGES = {"M04b": 0.2, "M06": 0.03}     # flutes trim the knob's max; bushing OD +0.0285


@pytest.mark.parametrize("pid", list(MAX_DIFF))
def test_cam_model_matches_design(pid, design, cam):
    a, b = design[pid], cam[pid]
    dv = abs(b.volume - a.volume)
    assert dv <= MAX_DIFF[pid], f"{pid}: volume changed by {dv:.3f} mm3"
    ba, bb = a.bounding_box(), b.bounding_box()
    tol = BBOX_CHANGES.get(pid, 1e-3)
    for u, v in zip((ba.min.X, ba.min.Y, ba.min.Z, ba.max.X, ba.max.Y, ba.max.Z),
                    (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)):
        assert abs(u - v) <= tol, f"{pid}: envelope moved {u:.3f} -> {v:.3f}"
    # every feature is still there: same number of faces, or the listed extra ones
    if pid == "M04b":       # 36 V flutes (108 faces) became 18 round ones (36 faces)
        assert len(b.faces()) == len(a.faces()) - 108 + 36, f"M04b: {len(b.faces())} faces"
        return
    extra = {"M03": 6}      # thread relief (3), two centre chamfers, thread-zone step
    assert abs(len(b.faces()) - len(a.faces())) <= extra.get(pid, 0), \
        f"{pid}: {len(a.faces())} faces in the design, {len(b.faces())} in the CAM model"


@pytest.mark.parametrize("pid", list(MAX_DIFF))
def test_cam_model_is_one_valid_solid(pid, cam):
    s = cam[pid]
    assert s.is_valid and len(s.solids()) == 1


def _cyl_diameters(shape):
    return sorted({round(2 * f.radius, 4) for f in shape.faces()
                   if f.geom_type == GeomType.CYLINDER and f.radius is not None})


@pytest.mark.parametrize("pid,key", [
    ("M01", "seat_32K7"), ("M01", "dowel_3H7"), ("M02", "seat_32H7"), ("M02", "dowel_3H7"),
    ("M03", "journal_15k5"), ("M03", "journal_15g6"), ("M03", "spigot_12h7"), ("M03", "m14x1_major"),
    ("M03", "m15x1_major"), ("M03", "pin_3H7"), ("M04", "cbore_12H7"), ("M04", "pin_3H7"),
    ("M04b", "m15x1_minor"), ("M05", "cbore_11K6"), ("M05", "pivot_4H7"), ("M06", "bush_od_p6"),
    ("M06", "bush_id_15H7"), ("M07a", "hub_5H7"), ("M07c", "hub_5H7")])
def test_fit_is_modelled_mid_tolerance(pid, key, cam):
    want = round(cm.FITS[key], 4)
    assert any(abs(d - want) < 2e-4 for d in _cyl_diameters(cam[pid])), \
        f"{pid}: no Ø{want} face, has {_cyl_diameters(cam[pid])}"


def test_mid_tolerance_values():
    f = cm.FITS
    assert f["seat_32K7"] == pytest.approx(31.9945)
    assert f["seat_32H7"] == pytest.approx(32.0125)
    assert f["journal_15k5"] == pytest.approx(15.005)
    assert f["journal_15g6"] == pytest.approx(14.9885)
    assert f["cbore_11K6"] == pytest.approx(10.9965)
    # threads inside their 6g / 6H bands
    assert 13.794 <= f["m14x1_major"] <= 13.974
    assert 14.794 <= f["m15x1_major"] <= 14.974
    assert 13.917 <= f["m15x1_minor"] <= 14.153


def test_slot_and_tongue_fit():
    play = cm.FITS["slot_3"] - st.OLD_TONGUE_W
    assert 0.02 <= play <= 0.06


def test_cross_holes_line_up(cam):
    """M03 and M04 are drilled and reamed together, so their holes share one axis."""
    def hole_axis(s):
        fs = [f for f in s.faces() if f.geom_type == GeomType.CYLINDER and f.radius is not None
              and abs(2 * f.radius - cm.FITS["pin_3H7"]) < 1e-3]
        bb = fs[0].bounding_box()
        for f in fs[1:]:
            bb = bb.add(f.bounding_box())
        return round(bb.center().X, 3), round(bb.center().Z, 3)
    assert hole_axis(cam["M03"]) == hole_axis(cam["M04"]) == (round(st.RA_X, 3), st.CROSS_PIN_Z)


def test_m03_thread_relief_and_centres(cam):
    s = cam["M03"]
    d = _cyl_diameters(s)
    assert 12.6 in d                              # relief at the M14x1 shoulder
    cones = [f for f in s.faces() if f.geom_type == GeomType.CONE]
    assert len(cones) == 2                        # 60 deg centre chamfer at each end of the bore


def test_m04b_knob_flutes_clear_the_lid(cam):
    """Round flutes stay inside the Ø40 the design gave the knob (1 mm from the lid)."""
    bb = cam["M04b"].bounding_box()
    assert bb.size.X <= 40.0 + 1e-6 and bb.size.Y <= 40.0 + 1e-6
    # the flutes leave a land between them
    pitch = 2 * math.pi * 20.0 / cm.KNOB_FLUTES
    chord = 2 * math.sqrt(cm.KNOB_FLUTE_R ** 2 - (cm.KNOB_FLUTE_PCR - 20.0) ** 2)
    assert pitch - chord > 2.0


def test_turned_parts_sit_on_their_axis():
    for pid, name, machine, mat, stock, shape, frame in cm.parts():
        s = cm._to_frame(shape, frame)
        bb = s.bounding_box()
        assert bb.min.Z == pytest.approx(0, abs=1e-6), pid
        if frame in ("axis_z", "axis_x"):
            assert (bb.min.X + bb.max.X) / 2 == pytest.approx(0, abs=0.2), pid
            assert (bb.min.Y + bb.max.Y) / 2 == pytest.approx(0, abs=0.2), pid
        else:
            assert bb.min.X == pytest.approx(0, abs=1e-6) and bb.min.Y == pytest.approx(0, abs=1e-6), pid
