#!/usr/bin/env python3
"""Uji Fase 8 (sintetis; memakai data Fase 7 sintetis): JSON valid, kontrak kunci, serial == paralel, idempoten.  python tests/test_fase8.py"""
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase7_road_mask as f7                        # noqa: E402
import fase8_road_polygon as f8                     # noqa: E402
from test_fase7 import build                        # noqa: E402


def main():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = build(tmp, n=90)
        od = out / "fase3_deteksi" / "objects"
        od.mkdir(parents=True)
        for i in range(90):                         # satu mobil di jejak yg sama (kotak di frame ego)
            (od / f"{i:06d}.json").write_text(json.dumps({"objects": [{"center_xyz": [12.0, 3.0, 0.0], "length_m": 4.2, "width_m": 1.8, "yaw_rad": 0.0}]}))
        f7.run(out, force=True, workers=2)
        f8.run(out, force=True, workers=2)
        d = out / "fase8_road_poly"
        S = pd.read_csv(d / "report.csv")
        files = sorted(d.glob("??????.json"))
        assert len(files) == len(S) > 70, (len(files), len(S))
        j = json.loads(files[-1].read_text())
        assert list(j.keys()) == ["idx", "t", "road", "ego_edge_m", "road_type"], list(j.keys())
        for k in ("polygons", "holes", "res_equiv_m", "vq", "inf", "ir"):
            assert k in j["road"], k
        assert len(j["road"]["polygons"]) >= 1 and len(j["road"]["vq"]) == len(j["road"]["polygons"])
        assert (d / "hole_causes.csv").exists() and (d / "fase8_done.json").exists()
        print(f"OK  {len(files)} JSON; median {S['json_bytes_r1'].median()/1024:.1f} KB; tebakan {S['inferred_frac'].median():.1%}; "
              f"lubang {int(S['holes_base'].sum())} -> {int(S['holes_r1'].sum())}")
        # serial == paralel (prior temporal dipanaskan -> identik)
        f8.run(out, force=True, workers=1)
        S1 = pd.read_csv(d / "report.csv")
        assert np.allclose(S1["area_r1_m2"], S["area_r1_m2"]) and np.allclose(S1["inferred_frac"], S["inferred_frac"]), "serial != paralel"
        print("OK  hasil serial == paralel")
        f8.run(out)                                 # idempoten
        f8.run(out, force=True, workers=2, temporal=False, baseline=False)   # mode ablasi tidak crash
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nTEST FASE 8 LULUS")


if __name__ == "__main__":
    main()
