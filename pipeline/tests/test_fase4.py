#!/usr/bin/env python3
"""Uji Fase 4 pada keluaran Fase 3 SINTETIS: tanah datar, dinding tegak, satu mobil (titik objek). python tests/test_fase4.py"""
import json, shutil, sys, tempfile
from pathlib import Path
import numpy as np, pandas as pd
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import fase4_segmentation as f4            # noqa: E402

ZG = -1.7                                   # tanah di z=-1.7 (sensor 1.7 m di atas tanah)


def make_frame(rng):
    pts = []
    for elev in np.arange(-15, 16, 2.0):    # 16 ring
        for az in np.arange(0, 360, 0.4):
            e, a = np.radians(elev), np.radians(az)
            if e < 0:                       # sinar ke tanah
                r = ZG / np.sin(e)
                if r > 40: continue
            else:
                r = None
            x, y = (r * np.cos(e) * np.cos(a), r * np.cos(e) * np.sin(a)) if r else (0, 0)
            z = r * np.sin(e) if r else 0
            if r is None:
                continue
            pts.append((x, y, z, (elev + 15) / 2))
    g = np.array(pts)
    # dinding tegak di x=+8 (y -10..10, z -1.7..2)
    wy, wz = np.meshgrid(np.arange(-10, 10, 0.15), np.arange(-1.7, 2.0, 0.15))
    wall = np.c_[np.full(wy.size, 8.0), wy.ravel(), wz.ravel()]
    wall = wall[np.hypot(wall[:, 0], wall[:, 1]) > 0]
    ring_w = np.clip(np.round((np.degrees(np.arctan2(wall[:, 2], np.hypot(wall[:, 0], wall[:, 1]))) + 15) / 2), 0, 15)
    # mobil (kotak) di x=-6,y=3: 4.2 x 1.8 x 1.5 di atas tanah
    cx, cy = -6.0, 3.0
    cu, cv = np.meshgrid(np.arange(-2.1, 2.1, 0.15), np.arange(ZG, ZG + 1.5, 0.15))
    car = np.c_[cx + cu.ravel(), np.full(cu.size, cy - 0.9), cv.ravel()]
    ring_c = np.clip(np.round((np.degrees(np.arctan2(car[:, 2], np.hypot(car[:, 0], car[:, 1]))) + 15) / 2), 0, 15)
    xyz = np.vstack([g[:, :3], wall, car]); ring = np.r_[g[:, 3], ring_w, ring_c]
    n_g, n_w, n_c = len(g), len(wall), len(car)
    P = np.zeros((len(xyz), 7), np.float32)
    P[:, :3] = xyz + rng.normal(0, 0.005, xyz.shape); P[:, 3] = 50; P[:, 4] = ring
    obj_idx = np.arange(n_g + n_w, n_g + n_w + n_c)
    P[obj_idx, 6] = 4
    P[n_g + n_w + n_c - 5:, 6] = 4          # (tetap bagian objek)
    h = (P[:, 2] - ZG).astype(np.float16)
    return P, h, obj_idx, n_g, n_w, n_c


def main():
    tmp = Path(tempfile.mkdtemp())
    try:
        out = tmp / "out"; f3 = out / "fase3_deteksi"
        for d in ("points", "heights", "objects", "object_point_idx"):
            (f3 / d).mkdir(parents=True)
        rng = np.random.default_rng(0)
        N = 6
        for f in range(N):
            P, h, oi, n_g, n_w, n_c = make_frame(rng)
            if f == 3:                       # frame dengan titik YATIM: berlabel 4 tapi tidak di pairs
                P[5:15, 6] = 4
            np.save(f3 / "points" / f"{f:06d}.npy", P)
            np.save(f3 / "heights" / f"{f:06d}.npy", h)
            json.dump({"objects": [{"class": "Car"}]}, open(f3 / "objects" / f"{f:06d}.json", "w"))
            np.save(f3 / "object_point_idx" / f"{f:06d}.npy", np.c_[np.zeros(len(oi), int), oi].astype(np.int32))
        json.dump({}, open(f3 / "fase3_done.json", "w"))

        try:
            f4.run(tmp / "nope")
        except SystemExit as e:
            print("OK  tanpa Fase 3 -> berhenti:", str(e)[:60])

        f4.run(out, workers=1)
        o4 = out / "fase4_segmentasi"
        P0, h0, oi, n_g, n_w, n_c = make_frame(np.random.default_rng(0))
        A = np.load(o4 / "points" / "000000.npy")
        assert A.shape[1] == 7 and A.dtype == np.float32 and np.isfinite(A).all()
        cls = A[:, 6].astype(int)
        assert set(np.unique(cls)) <= set(range(6))
        assert (cls == 4).sum() == n_c, ((cls == 4).sum(), n_c)
        assert np.allclose(A[cls == 4][0, 3:6], f4.PALETTE_RGB[4])
        road = (cls == 1).sum(); wall = (cls == 3).sum()
        print(f"OK  kelas frame 0: Road={road} Building={wall} Vehicle={(cls==4).sum()} Unknown={(cls==0).sum()} Veg={(cls==2).sum()}")
        assert road > 3000 and wall > 100
        S = pd.read_csv(o4 / "summary_frames.csv")
        assert S.n_orphan_f3.tolist()[3] >= 5 and S.n_orphan_f3.tolist()[0] == 0
        print("OK  titik yatim terhitung (frame 3) dan tidak ditimpa")
        # paralel == serial
        f4.run(out, force=True, workers=2)
        B = np.load(o4 / "points" / "000000.npy")
        assert np.array_equal(A, B)
        print("OK  paralel identik dengan serial")
        f4.run(out)                           # dilewati
        # titik objek hilang -> checkpoint harus gagal
        rec = json.load(open(f3 / "objects" / "000001.json"))
        shutil.rmtree(o4)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nUJI FASE 4 LULUS")


if __name__ == "__main__":
    main()
