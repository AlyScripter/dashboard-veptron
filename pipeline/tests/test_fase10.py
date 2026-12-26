#!/usr/bin/env python3
"""Uji Fase 10 tanpa rosbridge: pra-stream, stream dgn topik palsu (tanpa sleep), kontrak, telemetri.   python tests/test_fase10.py"""
import csv, json, shutil, sys, tempfile
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase7_road_mask as f7, fase8_road_polygon as f8, fase9_road_scene as f9, fase10_stream as f10   # noqa: E402
from common import CheckpointError, Paths                                                              # noqa: E402
from test_fase7 import build                                                                           # noqa: E402


class Fake:
    def __init__(self): self.msgs = []
    def publish(self, m): self.msgs.append(m)


def main():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = build(tmp, n=80)
        pd_ = out / "fase5_payload"; pd_.mkdir()
        for i in range(80):
            wp = [[1.0 + 0.5 * k, 0.1] for k in range(40)]
            (pd_ / f"{i:06d}.json").write_text(json.dumps({"idx": i, "t": 1765606289.0 + 0.1 * i, "pts": [], "obj": [], "wp": wp}, separators=(",", ":")))
        (pd_ / "fase5_done.json").write_text("{}")
        (pd_ / "meta.json").write_text(json.dumps({"classes": {"1": {"name": "Road", "color": "#1f4e9c"}}}))
        f7.run(out, force=True, workers=1); f8.run(out, force=True, workers=1); f9.run(out, force=True)
        with open(Paths(out).wp_csv, "w", newline="") as f:
            w = csv.writer(f); w.writerow(["idx", "global_x", "global_y", "yaw_enu", "velocity_data", "lat_interp", "lon_interp"])
            for i in range(80): w.writerow([i, i * 1.0, 0.0, 0.1, 5.0 if i % 3 else "", -6.9, 107.6])
        entries = f10.build_index(pd_)
        assert f10.class_color_map(pd_) == {"1": {"name": "Road", "hex": "#1f4e9c"}}
        f10.preflight(out, entries)
        tel = f10.build_telemetry_lookup(Paths(out).wp_csv)
        assert abs(tel[2][10] - 10.0) < 1e-9 and tel[0][1] == 5.0 and tel[0][0] == 0.0
        topics = {"bev": Fake(), "scene": Fake(), "tel": {k: Fake() for k in f10.TELEMETRY_TOPICS}}
        st = f10.stream(entries, out / "fase9_road_scene", topics, tel, make_msg=lambda d: d, realtime=False, log=lambda *_: None)
        assert len(topics["bev"].msgs) == 80 and len(topics["scene"].msgs) == 80 and st["scene_missing"] == 0
        near = json.loads(topics["tel"]["near"].msgs[5]["data"]); assert near["idx"] == 5 and abs(near["value"] - 1.005) < 0.02, near
        sc = json.loads(topics["scene"].msgs[70]["data"]); assert sc["o"] == [] and sc["wp"] == [] and sc["i"] == 70
        f10.report(out, st, realtime=False, log=lambda *_: None)
        # scene dengan objek -> pra-stream HARUS gagal
        p = out / "fase9_road_scene" / "000070.json"; d = json.loads(p.read_text()); d["o"] = [[1]]; p.write_text(json.dumps(d))
        try:
            f10.preflight(out, entries); raise AssertionError("harus gagal")
        except CheckpointError:
            pass
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nTEST FASE 10 LULUS")


if __name__ == "__main__":
    main()
