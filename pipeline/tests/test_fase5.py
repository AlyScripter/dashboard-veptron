#!/usr/bin/env python3
"""Uji Fase 5: downsampling vs notebook, titik objek utuh, payload end-to-end (data sintetis Fase 3/4). python tests/test_fase5.py"""
import json, shutil, sys, tempfile
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase4_segmentation as f4            # noqa: E402
import fase5_payload as f5                 # noqa: E402
import fase2_calibration as f2             # noqa: E402
from test_fase4 import make_frame          # noqa: E402


def old_downsample(xyz, class_id, bands=f5.DISTANCE_BANDS):          # salinan notebook (loop Python)
    dist = np.hypot(xyz[:, 0], xyz[:, 1]); vs = np.zeros(len(xyz)); lower = 0.0
    for upper, v in bands:
        vs[(dist >= lower) & (dist < upper)] = v; lower = upper
    vi = np.floor(xyz / vs[:, None]).astype(np.int64)
    seen, keep = {}, []
    for i, k in enumerate([tuple(a) + (int(c),) for a, c in zip(vi, class_id)]):
        if k not in seen:
            seen[k] = True; keep.append(i)
    return np.array(keep)


def test_downsample():
    rng = np.random.default_rng(3)
    P, h, oi, *_ = make_frame(rng)
    cls = rng.integers(0, 4, len(P))
    new = f5.adaptive_voxel_downsample(P[:, :3], cls, keep_all_classes=())
    old = old_downsample(P[:, :3], cls)
    assert set(old) <= set(new), "versi baru tidak boleh kehilangan titik yang dipertahankan notebook"
    extra = len(new) - len(old)
    assert extra <= 0.01 * len(old), extra
    assert np.all(np.diff(new) > 0)
    print(f"OK  voxel vektorisasi: {len(P)} -> {len(new)} titik (notebook {len(old)}; +{extra} = tabrakan kunci antar-band yg diperbaiki)")
    cls2 = cls.copy(); cls2[oi] = 4
    keep = f5.adaptive_voxel_downsample(P[:, :3], cls2)
    assert set(oi) <= set(keep)
    print(f"OK  semua {len(oi)} titik objek (kelas 4) dipertahankan utuh")
    import time; t = time.time()
    for _ in range(5): f5.adaptive_voxel_downsample(P[:, :3], cls)
    t_new = (time.time() - t) / 5; t = time.time(); old_downsample(P[:, :3], cls); t_old = time.time() - t
    print(f"OK  kecepatan: {1000 * t_new:.1f} ms vs notebook {1000 * t_old:.1f} ms ({t_old / max(t_new, 1e-9):.0f}x)")


def test_fov():
    rig = json.load(open(f2.DEFAULT_RIG)); tmp = Path(tempfile.mkdtemp())
    ci = {"width": 640, "height": 360, "distortion_model": "plumb_bob", "K": [477.94, 0, 331.9, 0, 477.94, 182.9, 0, 0, 1], "D": [0] * 5}
    json.dump(f2.build_calib_config(ci, rig), open(tmp / "c.json", "w"))
    az, hf = f5.camera_fov_sector(tmp / "c.json"); shutil.rmtree(tmp)
    assert abs(az - (-6.5)) < 0.2 and abs(hf - 67.6) < 0.2, (az, hf)
    print(f"OK  sektor FOV kamera di frame LiDAR: pusat {az} deg, lebar {hf} deg")


def S_kb_ok(pd_):
    kb = [f.stat().st_size / 1024 for f in pd_.glob('0*.json')]
    return max(kb) < 150


def test_end_to_end():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = tmp / "out"; f3 = out / "fase3_deteksi"
        for d in ("points", "heights", "objects", "object_point_idx"):
            (f3 / d).mkdir(parents=True)
        rng = np.random.default_rng(0); N = 5
        for f in range(N):
            P, h, oi, *_ = make_frame(rng)
            np.save(f3 / "points" / f"{f:06d}.npy", P); np.save(f3 / "heights" / f"{f:06d}.npy", h)
            objs = [{"class": "Car", "track_id": 1, "center_xyz": [-6.0, 3.0, -1.0], "length_m": 4.2, "width_m": 1.8, "height_m": 1.5,
                     "yaw_rad": 0.5, "status": "lidar_ok", "yaw_confident": f % 2 == 0}]
            if f == 2: objs.append({"class": "Person", "track_id": 7, "center_xyz": [9, 1, -1], "length_m": .6, "width_m": .6, "height_m": 1.7, "yaw_rad": 0.0, "status": "depth_only"})
            json.dump({"objects": objs}, open(f3 / "objects" / f"{f:06d}.json", "w"))
            np.save(f3 / "object_point_idx" / f"{f:06d}.npy", np.c_[np.zeros(len(oi), int), oi].astype(np.int32))
        json.dump({}, open(f3 / "fase3_done.json", "w"))
        (out / "calib").mkdir()
        rig = json.load(open(f2.DEFAULT_RIG))
        ci = {"width": 640, "height": 360, "distortion_model": "plumb_bob", "K": [477.94, 0, 331.9, 0, 477.94, 182.9, 0, 0, 1], "D": [0] * 5}
        json.dump(f2.build_calib_config(ci, rig), open(out / "calib" / "calib_config.json", "w"))
        with open(out / "sync_table_with_waypoints.csv", "w") as fh:
            fh.write("idx,lidar_t\n" + "".join(f"{i},{1000 + 0.1 * i:.6f}\n" for i in range(N)))
        wp = {str(i): [[0.5 * (k + 1), 0.01 * k] for k in range(40)] for i in range(N - 1)}; wp[str(N - 1)] = []
        json.dump(wp, open(out / "waypoints_per_frame.json", "w"))
        try:
            f5.run(out)
        except SystemExit as e:
            print("OK  tanpa Fase 4 -> berhenti:", str(e)[:50])
        f4.run(out, workers=1)
        f5.run(out, workers=1)
        pd_ = out / "fase5_payload"
        A = json.load(open(pd_ / "000002.json"))
        assert set(A) == {"idx", "t", "pts", "obj", "wp"} and len(A["obj"]) == 2 and len(A["wp"]) == 40
        assert A["obj"][0]["st"] == "L" and A["obj"][0]["yc"] == 1 and A["obj"][1]["st"] == "D" and A["obj"][1]["yc"] == 0
        assert all(len(p) == 4 and isinstance(p[3], int) for p in A["pts"][:50])
        assert all(len(str(v)) <= 7 for p in A["pts"] for v in p[:3]), "koordinat harus <= 2 desimal"
        assert S_kb_ok(pd_)
        assert json.load(open(pd_ / "000004.json"))["wp"] == []
        meta = json.load(open(pd_ / "meta.json"))
        assert meta["fov"]["hfov_deg"] > 60 and meta["classes"]["4"]["color"] == "#7b2cbf"
        S = __import__("pandas").read_csv(pd_ / "summary_frames.csv")
        print(f"OK  payload: {len(A['pts'])} titik (dari {int(S.n_before[2])}), {S.kb.mean():.0f} KB/frame, meta.json lengkap")
        first = (pd_ / "000001.json").read_bytes()
        f5.run(out, force=True, workers=2)
        assert (pd_ / "000001.json").read_bytes() == first
        print("OK  paralel identik dengan serial")
        f5.run(out)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    test_downsample(); test_fov(); test_end_to_end()
    print("\nUJI FASE 5 LULUS")
