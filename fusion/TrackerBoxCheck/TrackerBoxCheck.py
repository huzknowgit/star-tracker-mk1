"""
Fusion script: import the Tracker Mk1 box STEP, check it with Fusion's own
interference and mass tools, sweep the RA output through a full turn, then
build joints so you can drag the mechanism, and play the drive once.

Run it from Utilities > Scripts and Add-Ins (Shift+S) > + > pick this folder.
It writes fusion/out/fusion_report.json next to this repo's other outputs.
"""
import adsk.core
import adsk.fusion
import json
import math
import os
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
STEP = os.path.join(REPO, "cad", "out", "step", "ASSY_tracker_mk1.step")
OUT = os.path.join(REPO, "fusion", "out")

CM = 0.1                                # Fusion's API works in cm
RA_PT = (-7.5 * CM, 9.0 * CM, 0.0)      # RA axis, TRACKER frame (mm in star_tracker.py)
WORM_PT = (0.0, -21.0 * CM, 29.0 * CM)  # worm axis, along X
RA_IDS = {"M03", "M03b", "M04", "M04b", "B09", "B10", "B11", "B12", "B16", "B01", "M06"}
WORM_IDS = {"B02", "B03", "M07a", "B17", "B18", "B19", "B20"}
ALU = ["Aluminum 6061", "Aluminum"]
STEEL = ["Steel", "Steel, Mild"]
MATERIALS = {"M03": ["Stainless Steel", "Steel"], "M06": ["Bronze", "Brass"], "B01": ["Bronze", "Brass"],
             "M07b": ["Acetal Resin, Black", "Acetal", "ABS Plastic"]}


def pid_of(name):
    return name.split(" ")[0]


def starts(name, ids):
    return pid_of(name) in ids


def rot_z(pt, deg):
    a = math.radians(deg)
    m = adsk.core.Matrix3D.create()
    m.setToRotation(a, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(*pt))
    return m


def leaf_occurrences(root):
    """Occurrences that own bodies (STEP import may nest them one level)."""
    out = []
    for o in root.allOccurrences:
        if o.bRepBodies.count > 0 and o.childOccurrences.count == 0:
            out.append(o)
    return out


def bodies_to_components(comp):
    """If the STEP came in as loose bodies, turn each into its own component."""
    for b in list(comp.bRepBodies):
        try:
            b.createComponent()
        except Exception:
            pass


def interference(design, occs, only_with=None):
    coll = adsk.core.ObjectCollection.create()
    for o in occs:
        coll.add(o)
    ii = design.createInterferenceInput(coll)
    ii.areCoincidentFacesIncluded = False
    res = design.analyzeInterference(ii)
    hits = []
    for r in res:
        def nm(e):
            try:
                return e.assemblyContext.name if e.assemblyContext else e.parentComponent.name
            except Exception:
                return getattr(e, "name", "?")
        a, b = nm(r.entityOne), nm(r.entityTwo)
        if only_with and not (starts(a, only_with) ^ starts(b, only_with)):
            continue
        v = r.interferenceBody.volume * 1000.0 if r.interferenceBody else float("nan")
        hits.append(dict(a=a, b=b, mm3=round(v, 3)))
    return hits


def set_materials(app, occs):
    lib = None
    for i in range(app.materialLibraries.count):
        L = app.materialLibraries.item(i)
        if "Fusion" in L.name and "Material" in L.name:
            lib = L
    if lib is None:
        return "no material library"
    done = 0
    for o in occs:
        pid = pid_of(o.name)
        if pid.startswith("E"):
            continue
        cands = MATERIALS.get(pid) or (ALU if pid.startswith("M") else STEEL)
        for cand in cands:
            m = lib.materials.itemByName(cand)
            if m is None:     # names differ between Fusion versions: fall back to a substring match
                key = {"Aluminum 6061": "6061", "Stainless Steel": "Stainless", "Bronze": "Bronze",
                       "Acetal Resin, Black": "Acetal", "Steel": "Steel"}.get(cand)
                if key:
                    for i in range(lib.materials.count):
                        if key.lower() in lib.materials.item(i).name.lower():
                            m = lib.materials.item(i)
                            break
            if m:
                for b in o.bRepBodies:
                    b.material = m
                done += 1
                break
    return f"{done} occurrences given materials"


def first_circular_edge(occ, axis):
    """A circular edge of this occurrence whose axis is along `axis` ('x' or 'z')."""
    for b in occ.bRepBodies:
        for e in b.edges:
            g = e.geometry
            if isinstance(g, adsk.core.Circle3D):
                n = g.normal
                if (axis == "z" and abs(n.z) > 0.999) or (axis == "x" and abs(n.x) > 0.999):
                    return e
    return None


def revolute(root, moving, fixed, axis):
    edge = first_circular_edge(moving, axis)
    if edge is None:
        return None
    geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    ji = root.asBuiltJoints.createInput(moving, fixed, geo)
    ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    return root.asBuiltJoints.add(ji)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    report = {}
    try:
        if not os.path.exists(STEP):
            ui.messageBox("Run cad/star_tracker.py first:\n" + STEP)
            return
        os.makedirs(OUT, exist_ok=True)
        # import into the open design if it is empty (use an Assembly/Hybrid design
        # in Fusion versions that have intent-driven document types), else a new one
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None or design.rootComponent.allOccurrences.count or design.rootComponent.bRepBodies.count:
            app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
            design = adsk.fusion.Design.cast(app.activeProduct)
        if design.designType != adsk.fusion.DesignTypes.ParametricDesignType:
            design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent
        t0 = time.time()
        opts = app.importManager.createSTEPImportOptions(STEP)
        app.importManager.importToTarget(opts, root)
        occs = leaf_occurrences(root)
        if not occs:
            bodies_to_components(root)
            occs = leaf_occurrences(root)
        report["import_s"] = round(time.time() - t0, 1)
        report["parts"] = sorted(o.name for o in occs)
        report["part_count"] = len(occs)
        app.activeViewport.fit()
        adsk.doEvents()

        # 1. Fusion's own interference check, static
        hits = interference(design, occs)
        report["interference_static"] = hits

        # 2. materials + mass
        report["materials"] = set_materials(app, occs)
        pp = root.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
        c = pp.centerOfMass
        report["mass_g"] = round(pp.mass * 1000, 1)
        report["center_of_mass_mm"] = [round(c.x * 10, 1), round(c.y * 10, 1), round(c.z * 10, 1)]

        # 3. RA sweep: turn the output + wheel about the RA axis and re-check
        ra = [o for o in occs if starts(o.name, RA_IDS)]
        base = {o.entityToken: o.transform2.copy() for o in ra}
        sweep = {}
        for ang in (30, 60, 90, 135, 180, 270):
            for o in ra:
                m = base[o.entityToken].copy()
                m.transformBy(rot_z(RA_PT, ang))
                o.transform2 = m
            adsk.doEvents()
            sweep[str(ang)] = interference(design, occs, only_with=RA_IDS)
        for o in ra:
            o.transform2 = base[o.entityToken]
        report["interference_ra_sweep"] = sweep
        report["ra_parts"] = [o.name for o in ra]

        # 4. joints you can drag: RA output, worm rotor
        try:
            design.snapshots.add()
        except Exception:
            pass
        housing = next((o for o in occs if pid_of(o.name) == "M01"), None)
        joints = {}
        if housing:
            housing.isGrounded = True
            shaft = next((o for o in occs if pid_of(o.name) == "M03"), None)
            wshaft = next((o for o in occs if pid_of(o.name) == "B03"), None)
            if shaft:
                grp = adsk.core.ObjectCollection.create()
                for o in ra:
                    grp.add(o)
                root.rigidGroups.add(grp, False)
                j = revolute(root, shaft, housing, "z")
                if j:
                    j.name = "RA axis"
                    joints["ra"] = j
            if wshaft:
                grp = adsk.core.ObjectCollection.create()
                for o in occs:
                    if starts(o.name, WORM_IDS):
                        grp.add(o)
                root.rigidGroups.add(grp, False)
                j = revolute(root, wshaft, housing, "x")
                if j:
                    j.name = "Worm"
                    joints["worm"] = j
        report["joints"] = sorted(joints)

        # 5. play the drive: 36 deg of RA = 10 worm turns (100:1)
        if "ra" in joints and "worm" in joints:
            jr = adsk.fusion.RevoluteJointMotion.cast(joints["ra"].jointMotion)
            jw = adsk.fusion.RevoluteJointMotion.cast(joints["worm"].jointMotion)
            n = 120
            for i in range(n + 1):
                f = i / n
                jr.rotationValue = math.radians(36.0 * f)
                jw.rotationValue = math.radians(3600.0 * f) % (2 * math.pi)
                adsk.doEvents()
                app.activeViewport.refresh()
            jr.rotationValue = 0.0
            jw.rotationValue = 0.0

        with open(os.path.join(OUT, "fusion_report.json"), "w") as f:
            json.dump(report, f, indent=2)
        bad = [h for h in hits if not ({h["a"][:3], h["b"][:3]} == {"B01", "B02"})]
        sweep_bad = sum(len([h for h in v if {h["a"][:3], h["b"][:3]} != {"B01", "B02"}]) for v in sweep.values())
        ui.messageBox(
            f"Tracker Mk1 box in Fusion\n\n"
            f"Parts imported: {len(occs)}\n"
            f"Static interference (excluding the placeholder worm/wheel mesh): {len(bad)}\n"
            f"RA sweep, 6 angles: {sweep_bad} interferences\n"
            f"Mass: {report['mass_g']} g, centre of mass {report['center_of_mass_mm']} mm\n"
            f"Joints: {', '.join(report['joints']) or 'none'} (drag them, or edit in the timeline)\n\n"
            f"Report: fusion/out/fusion_report.json")
    except Exception:
        report["error"] = traceback.format_exc()
        try:
            os.makedirs(OUT, exist_ok=True)
            with open(os.path.join(OUT, "fusion_report.json"), "w") as f:
                json.dump(report, f, indent=2)
        finally:
            ui.messageBox("Failed:\n{}".format(traceback.format_exc()))
