#!/usr/bin/env python3
"""Uji Fase 7 pada adegan sintetis (jalan datar + mobil parkir, ego maju 1 m/s, kalibrasi = rig asli).   python tests/test_fase7.py"""
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase2_calibration as f2                      # noqa: E402
import fase7_road_mask as f7                        # noqa: E402
from test_fase3_smoke import scene, lidar_array, FX, CX, CY, W, H   # noqa: E402


def build(tmp, n=60):
    out = tmp / "out"
    for d in ("lidar", "rgb", "depth", "calib", "meta", "fase4_segmentasi/points", "fase6_seg_cam"):
        (out / d).mkdir(parents=True)
    rig = json.load(open(f2.DEFAULT_RIG))
    ci = {"width": W, "height": H, "K": [FX, 0, CX, 0, FX, CY, 0, 0, 1], "D": [0] * 5}
    json.dump(f2.build_calib_config(ci, rig), open(out / "calib" / "calib_config.json", "w"))
    T = np.array(rig["T_lidar_to_cam"])
    depth, mask, bbox, p_l, n_car = scene(T)
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    codes = np.zeros((H, W), np.uint8)
    codes[np.isfinite(depth) & (vv > CY + 2)] = 1
    codes[mask] = 0
    rng = np.random.default_rng(0)
    t0 = 1765606289.0
    rows = []
    for i in range(n):
        t = t0 + 0.1 * i
        arr = lidar_array(p_l, rng)
        np.save(out / "lidar" / f"lidar_{t:.6f}.npy", arr)
        lab = np.ones(len(arr), np.float32); lab[:n_car] = 4
        P = np.c_[arr[:, :3], np.zeros((len(arr), 3)), lab].astype(np.float32)
        np.save(out / "fase4_segmentasi" / "points" / f"{i:06d}.npy", P)
        np.save(out / "depth" / f"depth_{t:.6f}.npy", depth)
        Image.fromarray(np.zeros((H, W, 3), np.uint8)).save(out / "rgb" / f"rgb_{t:.6f}.png")
        Image.fromarray(codes).save(out / "fase6_seg_cam" / f"{i:06d}.png")
        rows.append({"idx": i, "lidar_t": t, "lidar_path": f"/x/lidar_{t:.6f}.npy",
                     "rgb_data": f"/x/rgb_{t:.6f}.png", "depth_data": f"/x/depth_{t:.6f}.npy"})
    pd.DataFrame(rows).to_csv(out / "sync_table.csv", index=False)
    # odom: mulai di t0+0.55 -> ~6 frame awal tanpa pose valid
    to = np.arange(t0 + 0.55, t0 + 0.1 * n + 1, 0.05)
    od = pd.DataFrame({"t": to, "px": 1.0 * (to - t0), "py": 0.0, "pz": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0})
    od.to_csv(out / "meta" / "odom.csv", index=False)
    (out / "fase4_segmentasi" / "fase4_done.json").write_text("{}")
    (out / "fase6_seg_cam" / "fase6_done.json").write_text("{}")
    return out


def main():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = build(tmp)
        f7.run(out, force=True, workers=2)
        d = out / "fase7_road_mask"
        S = pd.read_csv(d / "report.csv")
        n_npz = len(list((d / "masks").glob("*.npz")))
        assert n_npz == len(S) and 45 <= n_npz <= 58, (n_npz, len(S))          # frame awal tanpa pose dilewati
        z = np.load(d / "masks" / f"{int(S['idx'].iloc[-1]):06d}.npz")
        for k in ("mask_fused", "mask_lidar", "mask_cam", "lidar_hits", "cam_road_hits", "cam_non_hits", "obstacle_hits", "ground_plane", "x_range", "res"):
            assert k in z.files, k
        m = z["mask_fused"]
        assert m.shape == (275, 200) and m.sum() > 500, m.sum()
        # tepat di depan ego (x 3..8, y ~0) harus jalan
        ix = int((5 - -15) / 0.2); iy = int((0 - -20) / 0.2)
        assert m[ix, iy], "jalan di depan ego harus ter-mask"
        print(f"OK  {n_npz} npz; sel jalan {int(m.sum())}; plane_ok {S['plane_ok'].mean():.0%}; ground_z {S['ground_z'].median():.2f}")
        # serial == paralel (hasil per frame)
        f7.run(out, force=True, workers=1)
        S1 = pd.read_csv(d / "report.csv")
        assert (S1["cells_fused"].to_numpy() == S["cells_fused"].to_numpy()).all(), "serial != paralel"
        print("OK  hasil serial == paralel")
        f7.run(out)                                                              # idempoten
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nTEST FASE 7 LULUS")


if __name__ == "__main__":
    main()
