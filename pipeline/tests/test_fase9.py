#!/usr/bin/env python3
"""Uji Fase 9 (sintetis: Fase 7 + 8 sintetis + payload palsu).   python tests/test_fase9.py"""
import json, shutil, sys, tempfile
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase7_road_mask as f7, fase8_road_polygon as f8, fase9_road_scene as f9   # noqa: E402
from test_fase7 import build                                                      # noqa: E402


def main():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = build(tmp, n=80)
        pd_ = out / "fase5_payload"; pd_.mkdir()
        for i in range(80):
            (pd_ / f"{i:06d}.json").write_text('{"idx":%d,"t":%.6f,"pts":[],"obj":[],"wp":[[1.0,0.0]]}' % (i, 1765606289.0 + 0.1 * i))
        (pd_ / "fase5_done.json").write_text("{}")
        f7.run(out, force=True, workers=1); f8.run(out, force=True, workers=1)
        f9.run(out, force=True)
        d = out / "fase9_road_scene"
        files = sorted(d.glob("??????.json"))
        assert len(files) == 80
        r0 = json.loads(files[0].read_text()); r9 = json.loads(files[-1].read_text())
        assert r0["road"] is None and r0["pose"] is None, r0          # awal rekaman tanpa pose
        assert r9["road"] and r9["pose"] and list(r9) == list(f9.STREAM_KEYS) and r9["o"] == [] and r9["wp"] == []
        assert "q" in r9["road"] and r9["t"] == 1765606289.0 + 0.1 * 79 or abs(r9["t"] - (1765606289.0 + 7.9)) < 1e-6
        # pelanggar kontrak harus terdeteksi
        bad = dict(r9); bad["o"] = [[1]]
        assert f9.check_record(bad, r9["i"], "x")
        f9.run(out)                                               # idempoten
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nTEST FASE 9 LULUS")


if __name__ == "__main__":
    main()
