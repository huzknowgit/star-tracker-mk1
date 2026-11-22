"""Export the Tracker Mk1 Lite model as a mesh pack for web-lite/index.html.

    .venv\\Scripts\\python web-lite\\build_assets.py

Writes model.json (parts, frames, constants) and model.txt (gzip + base64 of
Float32 positions followed by Uint32 indices).
"""
from __future__ import annotations

import base64
import gzip
import json
import sys
from array import array
from pathlib import Path

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "cad"))
import lite  # noqa: E402
import star_tracker as st  # noqa: E402

NO_EDGES = {"B01", "B02", "B14", "M04b", "B04", "B05", "B06", "B07", "R02", "L05"}


def main():
    parts = lite.lite_tracker_parts() + lite.ballhead_parts()
    pos, idx, manifest = array("f"), array("I"), []
    for p in parts:
        verts, tris = p.shape.tessellate(0.05, 0.3)
        p0, i0 = len(pos) // 3, len(idx)
        for v in verts:
            pos.extend((round(v.X, 3), round(v.Y, 3), round(v.Z, 3)))
        for t in tris:
            idx.extend(t)
        r, g, b = tuple(p.color)[:3]
        manifest.append(dict(pid=p.pid, name=p.name, kind=p.kind, frame=p.frame, material=p.material,
                             color=[round(r, 3), round(g, 3), round(b, 3)],
                             v=[p0, len(verts)], i=[i0, len(tris) * 3], edges=p.pid not in NO_EDGES))
    raw = pos.tobytes() + idx.tobytes()
    (HERE / "model.txt").write_text(base64.b64encode(gzip.compress(raw, 9)).decode("ascii"))
    consts = {k: getattr(st, k) for k in ("RA_X", "RA_Y", "WORM_Y", "WORM_Z", "PIVOT_X", "HX", "HY", "HZ",
                                          "PLATE_Z1", "Z_WHEEL")}
    consts.update({k: getattr(lite, k) for k in ("SIGHT_X", "SIGHT_Y", "TUBE_Z0", "TUBE_Z1", "REAR_CAP", "FRONT_CAP",
                                                 "EYE_Z", "RETICLE_Z", "BASELINE", "FIELD_HALF_DEG", "BH_BALL_Z",
                                                 "BH_PLATFORM", "MOUNT_XY", "MOUNT_ROT", "SITE_LAT")})
    consts["SIGHT"] = lite.sight_numbers()
    (HERE / "model.json").write_text(json.dumps(dict(nPos=len(pos), nIdx=len(idx), parts=manifest, consts=consts),
                                                separators=(",", ":")))
    print(f"{len(manifest)} parts, {len(pos) // 3} verts, {len(idx) // 3} tris, "
          f"model.txt {(HERE / 'model.txt').stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
