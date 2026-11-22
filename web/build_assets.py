"""Export the build123d model as a compact mesh pack for the web viewer.

    .venv\\Scripts\\python web\\build_assets.py

Writes web/model.bin (Float32 positions, then Uint32 indices) and web/model.json
(per-part offsets, colours, frames, plus the design constants the page's
kinematics need).  Each part stays in its own CAD frame so the page can move
sub-assemblies with the same maths as star_tracker.py.
"""
from __future__ import annotations

import json
import sys
from array import array
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "cad"))
import star_tracker as st  # noqa: E402

NO_EDGES = {"B01", "B02", "B14", "B29", "M04b", "B04", "B05", "B06", "B07"}


def main():
    parts = st.tracker_parts() + st.wedge_parts(40.0, 0.0)
    pos, idx, manifest = array("f"), array("I"), []
    for p in parts:
        verts, tris = p.shape.tessellate(0.06, 0.3)
        p0, i0 = len(pos) // 3, len(idx)
        for v in verts:
            pos.extend((round(v.X, 3), round(v.Y, 3), round(v.Z, 3)))
        for t in tris:
            idx.extend(t)
        r, g, b = tuple(p.color)[:3]
        manifest.append(dict(pid=p.pid, name=p.name, kind=p.kind, frame=p.frame,
                             material=p.material, color=[round(r, 3), round(g, 3), round(b, 3)],
                             v=[p0, len(verts)], i=[i0, len(tris) * 3], edges=p.pid not in NO_EDGES))
    raw = pos.tobytes() + idx.tobytes()
    (HERE / "model.bin").write_bytes(raw)
    # artifacts only serve text/media types, so ship the pack as gzip + base64 text
    import base64, gzip
    (HERE / "model.txt").write_text(base64.b64encode(gzip.compress(raw, 9)).decode("ascii"))
    az0 = st.az_drive_positions(0.0)
    consts = {k: getattr(st, k) for k in (
        "RA_X", "RA_Y", "WORM_Y", "WORM_Z", "PIVOT_X", "HX", "HY", "HZ", "PLATE_Z1", "Z_WHEEL",
        "PIN_X", "PIN_Z", "SEAT_T", "TRACKER_U", "ALT_AX", "ALT_AZ", "NUT_D", "NUT_E",
        "T8_LEAD", "ALT_SCREW", "AZ_ARM", "AZ_DRV_Z", "AZ_M5_PITCH", "LAT_MIN", "LAT_MAX",
        "AZ_RANGE", "SPRING_X", "SPRING_Z", "OLD_X0")}
    consts["AZ0"] = az0
    consts["DESIGN"] = st.design_numbers()
    meta = dict(nPos=len(pos), nIdx=len(idx), parts=manifest, consts=consts)
    (HERE / "model.json").write_text(json.dumps(meta, separators=(",", ":")))
    print(f"{len(manifest)} parts, {len(pos)//3} verts, {len(idx)//3} tris, "
          f"{(HERE / 'model.bin').stat().st_size/1e6:.2f} MB")


if __name__ == "__main__":
    main()
