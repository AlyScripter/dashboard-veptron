#!/usr/bin/env python3
"""Smoke test Fase 3 end-to-end pada adegan SINTETIS (detektor YOLO di-stub; algoritma lain = kode asli).
Adegan: ego diam, satu mobil parkir 12 m di depan-kiri, jalan datar, kalibrasi = rig asli.
Memeriksa: seluruh jalur batch + pass offline berjalan tanpa error, output sesuai kontrak Fase 4/5, mobil ketemu di
tempat yang benar.   python tests/test_fase3_smoke.py"""
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import common                                       # noqa: E402
import fase2_calibration as f2                      # noqa: E402

FX, CX, CY = 477.94281005859375, 331.88763427734375, 182.93783569335938
W, H = 640, 360
CAM_H = 1.5                                         # tinggi kamera di atas jalan (sintetis)
CAR_C = np.array([-3.0, 12.0])                      # pusat mobil (x kanan, z depan) di frame kamera
CAR_L, CAR_W, CAR_HT = 4.2, 1.8, 1.5


def scene(T):
    """depth map + mask mobil + titik LiDAR (frame LiDAR), semuanya konsisten dgn T dan K."""
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    dx, dy = (uu - CX) / FX, (vv - CY) / FX
    depth = np.full((H, W), np.nan, np.float32)
    g = dy > 0.02
    depth[g] = (CAM_H / dy[g]).astype(np.float32)                # jalan: y = CAM_H
    depth[depth > 40] = np.nan
    lo = np.array([CAR_C[0] - CAR_W / 2, CAM_H - CAR_HT, CAR_C[1] - CAR_L / 2])
    hi = np.array([CAR_C[0] + CAR_W / 2, CAM_H, CAR_C[1] + CAR_L / 2])
    with np.errstate(divide="ignore", invalid="ignore"):
        t1x, t2x = lo[0] / dx, hi[0] / dx
        t1y, t2y = lo[1] / dy, hi[1] / dy
        t1z, t2z = lo[2] / 1.0, hi[2] / 1.0
        tmin = np.maximum.reduce([np.minimum(t1x, t2x), np.minimum(t1y, t2y), np.full_like(dx, min(t1z, t2z))])
        tmax = np.minimum.reduce([np.maximum(t1x, t2x), np.maximum(t1y, t2y), np.full_like(dx, max(t1z, t2z))])
    hit = (tmax >= tmin) & (tmin > 0)
    depth[hit] = tmin[hit].astype(np.float32)
    mask = hit
    ys, xs = np.nonzero(mask)
    bbox = [float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())]

    rng = np.random.default_rng(1)
    pts = []
    for yy in (0.15, 0.4, 0.65, 0.9, 1.15, 1.4):                    # 6 scan line di badan mobil (y ke bawah dari atap)
        yv = CAM_H - CAR_HT + yy
        for x in np.arange(lo[0], hi[0], 0.08):                    # sisi belakang (menghadap kamera)
            pts.append((x, yv, lo[2]))
        for z in np.arange(lo[2], hi[2], 0.08):                    # sisi kanan (menghadap kamera karena mobil di kiri)
            pts.append((hi[0], yv, z))
    car = np.array(pts)
    n_g = 14000
    gx = rng.uniform(-12, 12, n_g); gz = rng.uniform(3, 35, n_g)
    inside = (np.abs(gx - CAR_C[0]) < CAR_W / 2 + 0.3) & (np.abs(gz - CAR_C[1]) < CAR_L / 2 + 0.3)
    ground = np.c_[gx, np.full(n_g, CAM_H), gz][~inside]
    pc = np.vstack([car, ground])
    p_l = (np.linalg.inv(T) @ np.c_[pc, np.ones(len(pc))].T).T[:, :3]
    return depth, mask, bbox, p_l, len(car)


def lidar_array(p_l, rng):
    p = p_l + rng.normal(0, 0.01, p_l.shape)
    elev = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    ring = np.clip(np.round((elev + 15) / 2), 0, 15)
    return np.c_[p, rng.uniform(0, 100, len(p)), ring, rng.uniform(0, 0.1, len(p))].astype(np.float32)


def build_out(tmp, n=40):
    out = tmp / "out"
    for d in ("lidar", "rgb", "depth", "calib"):
        (out / d).mkdir(parents=True)
    rig = json.load(open(f2.DEFAULT_RIG))
    ci = {"width": W, "height": H, "distortion_model": "plumb_bob", "K": [FX, 0, CX, 0, FX, CY, 0, 0, 1], "D": [0] * 5}
    json.dump(f2.build_calib_config(ci, rig), open(out / "calib" / "calib_config.json", "w"))
    T = np.array(rig["T_lidar_to_cam"])
    depth, mask, bbox, p_l, n_car = scene(T)
    rng = np.random.default_rng(0)
    rows = []
    for i in range(n):
        t = 1000.0 + 0.1 * i
        np.save(out / "lidar" / f"lidar_{t:.6f}.npy", lidar_array(p_l, rng))
        np.save(out / "depth" / f"depth_{t:.6f}.npy", depth)
        Image.fromarray(rng.integers(60, 200, (H, W, 3), dtype=np.uint8)).save(out / "rgb" / f"rgb_{t:.6f}.png")
        # path ala Windows (backslash) -> menguji resolve()
        rows.append({"idx": i, "lidar_t": t, "lidar_path": str(out).replace("/", "\\") + f"\\lidar\\lidar_{t:.6f}.npy",
                     "rgb_data": f"D:\\x\\rgb\\rgb_{t:.6f}.png", "depth_data": f"D:\\x\\depth\\depth_{t:.6f}.npy"})
    pd.DataFrame(rows).to_csv(out / "sync_table.csv", index=False)
    return out, T, mask, bbox


def main():
    import fase3_detection as f3
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_out(tmp)
        state = {"i": 0}

        def stub_track(rgb_path, model=None, conf_by_class=None):
            i = state["i"]; state["i"] += 1
            tid = None if i == 0 else (1 if i < 20 else (2 if i >= 23 else None))   # ID berganti di frame 20-22 -> uji sambung track
            if i in (20, 21, 22):
                return []                                                          # deteksi putus 3 frame
            return [{"class": "Car", "confidence": 0.9, "bbox2d": bbox, "track_id": tid, "mask": mask.copy()}]

        f3.track_objects_2d = stub_track
        f3._sf_segment = lambda p: [{"bbox2d": list(bbox), "mask": mask.copy()}]
        f3.reset_tracker = lambda: None

        f3.run(out, force=True)

        d3 = out / "fase3_deteksi"
        assert len(list((d3 / "objects").glob("*.json"))) == 40
        assert len(list((d3 / "points").glob("*.npy"))) == 40 == len(list((d3 / "heights").glob("*.npy"))) == len(list((d3 / "object_point_idx").glob("*.npy")))
        P = np.load(d3 / "points" / "000010.npy")
        assert P.shape[1] == 7 and P.dtype == np.float32
        assert set(np.unique(P[:, 6]).astype(int)) <= {0, 4, 5}
        rec = json.load(open(d3 / "objects" / "000010.json"))
        for k in ("frame_idx", "num_points", "num_points_object", "objects", "rejected"):
            assert k in rec, k
        assert rec["num_objects"] >= 1, rec
        o = rec["objects"][0]
        for k in ("track_id", "class", "center_xyz", "length_m", "width_m", "height_m", "yaw_rad", "corners_lidar", "status", "distance_m"):
            assert k in o, k
        # posisi mobil: pusat di kamera (-3, 12) -> frame LiDAR
        cam_c = np.array([CAR_C[0], CAM_H - CAR_HT / 2, CAR_C[1]])
        exp = (np.linalg.inv(T) @ np.r_[cam_c, 1])[:3]
        err = np.hypot(*(np.array(o["center_xyz"][:2]) - exp[:2]))
        print(f"OK  objek ditemukan: status={o['status']} src={o['source']} n_pts={o['num_lidar_points']} "
              f"pusat err {err:.2f} m (jarak {o['distance_m']:.1f} m)")
        assert err < 2.5, err
        ids = {json.load(open(p))["objects"][0]["track_id"] for p in sorted((d3 / "objects").glob("*.json")) if json.load(open(p))["objects"]}
        print("OK  track id setelah sambung:", ids)
        ids.discard(None)                                   # frame 0 di stub memang tanpa track_id
        assert ids == {1}, "sambung track harus menyatukan ID 1 dan 2"
        assert (d3 / "fase3_done.json").exists() and (out / "checkpoints" / "fase3_report.json").exists()
        # idempoten: run kedua dilewati
        f3.run(out)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nSMOKE TEST FASE 3 LULUS")


if __name__ == "__main__":
    main()
