"""
Tracker Mk1 box: rigorous checks on the real CAD solids.

    .venv\\Scripts\\python -m pytest cad\\tests -v

Covers: solid validity, every part pair (static interference), declared mates,
running clearances between parts that move relative to each other, the RA,
worm and carriage motions swept through their range, axial retention of every
rotating sub-assembly, hole walls, the sight line, the worm mesh geometry, and
the load/torque/stress numbers for a 2 kg payload.
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import box_checks as bc  # noqa: E402
import star_tracker as st  # noqa: E402


@pytest.fixture(scope="session")
def P():
    return bc.parts()


@pytest.fixture(scope="session")
def E():
    return bc.engineering()


# ---------------------------------------------------------------- geometry
def test_every_part_is_a_valid_solid(P):
    assert bc.check_solids() == []


def test_every_part_has_a_motion_group(P):
    missing = [pid for pid in P if pid not in bc.PID_GROUP]
    assert missing == []


def test_no_static_interference(P):
    assert bc.check_static_interference() == []


def test_mates_touch(P):
    bad = [m for m in bc.check_mates() if not m["ok"]]
    assert bad == []


def test_running_clearances(P):
    assert bc.check_clearances() == []


# ---------------------------------------------------------------- motion
def test_ra_turns_full_circle(P):
    # the parts repeat every 3.6 deg (teeth), 10 deg (knurl), 90 deg (nut slots),
    # 180 deg (cross pin): a 0..180 sweep in 7.5 deg steps plus a fine sweep covers it
    angles = [i * 7.5 for i in range(25)] + [0.9, 1.8, 2.7, 4.5]
    assert bc.sweep_ra(angles) == []


def test_worm_spins(P):
    assert bc.sweep_worm([0, 45, 90, 135, 180, 225, 270, 315]) == []


def test_carriage_swings_in_and_out_of_mesh(P):
    hits, oldham = bc.sweep_carriage()
    assert hits == []
    assert oldham < 1.0, f"Oldham must take {oldham:.2f} mm offset"


def test_worm_and_wheel_mesh_as_assembled(P):
    assert bc.mesh_overlap() < 1e-3          # the hobbed wheel and the worm don't overlap


def test_worm_drives_wheel_without_interference(P):
    # worm turned phi, wheel -phi/100: zero overlap everywhere, and the flanks
    # stay within the designed backlash (a loose or mis-phased mesh would show a big gap)
    for s in bc.mesh_run():
        assert s["overlap_mm3"] < 1e-3, s
        assert 0.0 <= s["gap_mm"] < 0.05, s


def test_worm_drive_proportions():
    import worm_drive as wd
    g = wd.gear_data()
    assert wd.L1 >= g["min_worm_length_DIN_mm"]
    assert wd.L1 >= g["contact_length_along_worm_mm"]
    assert wd.L_HOB >= g["contact_length_along_worm_mm"] + 2 * wd.PZ   # hob covers the whole zone
    assert wd.B2 >= 2 * wd.M * math.sqrt(wd.Q + 1)                      # DIN min face width
    assert wd.B2 <= 0.9 * wd.DA1                                        # and not past the worm


# ---------------------------------------------------------------- retention
@pytest.mark.parametrize("name", ["RA cartridge axial", "worm rotor axial",
                                  "carriage vertical", "wheel axial"])
def test_retained_both_ways(P, name):
    r = bc.retention()[name]
    assert all(r.values()), f"{name}: free direction(s) {[k for k, v in r.items() if not v]}"


# ---------------------------------------------------------------- features
def test_top_bearing_floats(P):
    assert bc.top_bearing_floats() < 1e-3


def test_sight_line_is_clear(P):
    assert bc.sight_path_clear() == []


def test_hole_walls(P):
    bad = [h for h in bc.hole_walls(1.0) if not h["ok"]]
    assert bad == []


def test_room_under_lid_controls(P):
    bad = [c for c in bc.control_envelopes() if c["hits"]]
    assert bad == []


def test_usb_lines_up_with_cutout(P):
    u = bc.usb_alignment()
    assert abs(u["dy"]) < 0.05 and abs(u["dz"]) < 0.3
    assert 0 <= u["gap_to_wall"] <= 1.5


def test_lid_screw_holes_line_up(P):
    lid, box = P["M02"].shape, P["M01"].shape
    for (x, y) in st.LID_SCREWS:
        # a screw shank through the lid clearance hole must drop into the tap drill
        shank = st.cz(1.2, st.HZ - 8, st.LID_Z1, x, y)
        assert bc.overlap(shank, lid) < 1e-3, (x, y)
        assert bc.overlap(shank, box) < 1e-3, (x, y)


def test_motor_screw_holes_line_up(P):
    box = P["M01"].shape
    for dy in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            y, z = st.WORM_Y + dy, st.WORM_Z + dz
            # M3 clearance through the wall, then into the motor's own tapped hole
            assert bc.overlap(st.cx(1.45, st.HX / 2 - st.WALL - 0.5, st.HX / 2, y, z), box) < 1e-3
            assert bc.overlap(st.cx(1.2, st.HX / 2 - 0.5, st.HX / 2 + 4.0, y, z), P["B08s"].shape) < 1e-3


# ---------------------------------------------------------------- worm mesh
def test_worm_set_geometry():
    assert math.isclose(st.CENTER_DIST, (st.WHEEL_PD + st.WORM_PD) / 2)
    assert math.isclose(st.RA_Y - st.WORM_Y, st.CENTER_DIST)
    assert math.isclose(st.WORM_Z, (st.WHEEL_Z0 + st.WHEEL_Z1) / 2)   # worm in wheel mid-plane
    # worm centred on the wheel's tangent point
    b = bc.parts()["B02"].shape.bounding_box()
    assert math.isclose((b.min.X + b.max.X) / 2, st.RA_X, abs_tol=0.05)


def test_worm_long_enough(E):
    assert E["worm_length_mm"] >= E["worm_contact_length_mm"]


def test_motor_coaxial_with_worm(P):
    b = P["B08r"].shape.bounding_box()
    assert math.isclose((b.min.Y + b.max.Y) / 2, st.WORM_Y, abs_tol=0.01)
    assert math.isclose((b.min.Z + b.max.Z) / 2, st.WORM_Z, abs_tol=0.01)


def test_pivot_on_worm_axis():
    # worm thrust (along X) then has no moment about the pivot and can't open the mesh
    assert math.isclose(st.WORM_Y, bc.PIVOT_AXIS[0][1])


# ---------------------------------------------------------------- loads
def test_worm_self_locks(E):
    assert E["worm_self_locking"]


def test_motor_torque_margin(E):
    assert E["motor_torque_margin"] >= 2.0


def test_wheel_teeth(E):
    assert E["wheel_tooth_SF"] >= 2.0


def test_ra_bearings(E):
    assert E["ra_bearing_static_SF"] >= 5.0


def test_shaft_and_pin(E):
    assert E["shaft_spigot_SF_6061"] >= 3.0
    assert E["cross_pin_SF"] >= 3.0


def test_worm_bearings(E):
    assert E["worm_bearing_axial_SF"] >= 2.0


def test_clutch_holds_payload(E):
    assert E["clutch_holds_payload"], E["clutch_slip_torque_Nm"]


def test_spring_keeps_mesh_closed(E):
    assert E["spring_vs_separating"] >= 1.5
    assert E["spring_solid_length_mm"] < 12.5 - 2.0     # room to adjust


def test_mass_and_balance():
    m = bc.mass_properties()
    assert m["total_g"] < 1200
