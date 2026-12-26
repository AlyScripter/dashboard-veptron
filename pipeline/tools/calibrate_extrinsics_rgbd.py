#!/usr/bin/env python3
"""
calibrate_extrinsics_rgbd.py
============================
Kalibrasi ulang ekstrinsik LiDAR->kamera (T_lidar_to_cam, 6-DOF rigid) menggunakan:
  1. Konsistensi bidang jalan LiDAR vs depth ZED (menghindari degenerasi geser sepanjang jalan miring).
  2. Korespondensi 3D-to-3D KD-tree pada struktur vertikal (mobil, orang, dinding, tiang).
  3. Proyeksi depth & kecocokan bbox2d objek Fase 3.

Penggunaan:
  python tools/calibrate_extrinsics_rgbd.py --out "D:\KULIAH SMT 7\MAGANG\output_rute03"
  python tools/calibrate_extrinsics_rgbd.py --out "D:\KULIAH SMT 7\MAGANG\output_rute03" --apply
"""
from __future__ import annotations

import argparse
import datetime
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

DEFAULT_OBJ_FRAMES = [431, 441, 478, 1075, 1105, 1125, 1150, 1167, 1197, 1217]


def estimate_lidar_road_plane(root: Path, df: pd.DataFrame, n_samples: int = 30):
    """Estimasi bidang jalan di frame LiDAR: dot(up_l, p_l) + d_l = 0."""
    uni = df.iloc[np.linspace(20, max(len(df) - 20, 21), min(n_samples, len(df))).astype(int)]
    road_l = []
    for _, row in uni.iterrows():
        f4p = root / "fase4_segmentasi/points" / f"{int(row['idx']):06d}.npy"
        if not f4p.exists():
            continue
        arr = np.load(f4p)
        rm = (arr[:, 6] == 1) & (arr[:, 0] > 4.0) & (arr[:, 0] < 22.0) & (np.abs(arr[:, 1]) < 5.0)
        if rm.sum() > 20:
            road_l.append(arr[rm, :3].astype(np.float64))
    if not road_l:
        raise RuntimeError("Tidak ada sampel titik jalan di fase4_segmentasi/points")
    pts = np.vstack(road_l)
    a, b, c0 = np.linalg.lstsq(np.c_[pts[:, 0], pts[:, 1], np.ones(len(pts))], pts[:, 2], rcond=None)[0]
    up_l = np.array([-a, -b, 1.0], dtype=np.float64)
    up_l /= np.linalg.norm(up_l)
    d_l = float(-up_l[2] * c0)
    return up_l, d_l


def estimate_zed_road_plane(root: Path, df: pd.DataFrame, K: np.ndarray, W: int, H: int, n_samples: int = 30):
    """Estimasi bidang jalan di frame kamera ZED dari strip bawah-tengah depth map."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    uni = df.iloc[np.linspace(20, max(len(df) - 20, 21), min(n_samples, len(df))).astype(int)]
    n_c_list, d_c_list = [], []
    v0, v1 = int(0.68 * H), int(0.92 * H)
    u0, u1 = int(0.30 * W), int(0.70 * W)
    for _, row in uni.iterrows():
        dp = root / "depth" / Path(str(row["depth_data"])).name
        if not dp.exists():
            continue
        depth = np.load(dp).astype(np.float64)
        sub = depth[v0:v1:2, u0:u1:2]
        vv, uu = np.mgrid[v0:v1:2, u0:u1:2]
        m = np.isfinite(sub) & (sub > 2.0) & (sub < 10.0)
        if m.sum() < 200:
            continue
        z = sub[m]
        x = (uu[m] - cx) / fx * z
        y = (vv[m] - cy) / fy * z
        A = np.c_[x, z, np.ones(len(z))]
        coef = np.linalg.lstsq(A, y, rcond=None)[0]
        inl = np.abs(y - A @ coef) < 0.08
        if inl.sum() < 150:
            continue
        p, q, r = np.linalg.lstsq(A[inl], y[inl], rcond=None)[0]
        nrm = np.linalg.norm([p, -1.0, q])
        n_c_list.append(np.array([-p, -1.0, -q]) / nrm)
        d_c_list.append(r / nrm)
    up_c = np.median(n_c_list, axis=0)
    up_c /= np.linalg.norm(up_c)
    h_c = float(np.median(d_c_list))
    return up_c, h_c


def calibrate(root: Path, n_uniform: int = 14):
    cal_path = root / "calib/calib_config.json"
    rig_path = root / "rig_extrinsics.json"
    cal = json.loads(cal_path.read_text(encoding="utf-8"))
    rig = json.loads(rig_path.read_text(encoding="utf-8"))

    T0 = np.array(rig["T_lidar_to_cam"], dtype=np.float64)
    K = np.array(cal["K"], dtype=np.float64)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    W, H = int(cal["IMG_W"]), int(cal["IMG_H"])
    R0, t0 = T0[:3, :3], T0[:3, 3]

    df = pd.read_csv(root / "sync_table.csv")
    df = df[df["lidar_path"].notna() & df["depth_data"].notna()].reset_index(drop=True)

    up_l, d_l = estimate_lidar_road_plane(root, df)
    up_c, h_c = estimate_zed_road_plane(root, df, K, W, H)

    # Basis bidang jalan kamera
    v1, v2 = R0 @ up_l, up_c
    axis = np.cross(v1, v2)
    s, c = np.linalg.norm(axis), float(np.dot(v1, v2))
    R_align = Rot.from_rotvec(axis / s * np.arctan2(s, c)).as_matrix() if s > 1e-9 else np.eye(3)
    R_ground = R_align @ R0

    f_c = np.array([0.0, 0.0, 1.0]) - up_c[2] * up_c
    f_c /= np.linalg.norm(f_c)
    r_c = np.cross(f_c, up_c)
    r_c /= np.linalg.norm(r_c)
    if r_c[0] < 0:
        r_c = -r_c
    t_up_exact = (d_l - h_c) * up_c

    uni_idx = df.iloc[np.linspace(30, len(df) - 30, n_uniform).astype(int)]["idx"].tolist()
    pick_ids = sorted(set(DEFAULT_OBJ_FRAMES + uni_idx))

    us_grid, vs_grid = np.meshgrid(np.arange(0, W, 3), np.arange(0, H, 3))
    rx_grid = (us_grid.ravel().astype(np.float64) - cx) / fx
    ry_grid = (vs_grid.ravel().astype(np.float64) - cy) / fy

    rng = np.random.default_rng(7)
    frames = []
    for idx in pick_ids:
        rows = df[df["idx"] == idx]
        if len(rows) == 0:
            continue
        row = rows.iloc[0]
        lp = root / "lidar" / Path(str(row["lidar_path"])).name
        dp = root / "depth" / Path(str(row["depth_data"])).name
        if not lp.exists() or not dp.exists():
            continue
        depth = np.load(dp).astype(np.float64)
        d_sub = depth[vs_grid, us_grid].ravel()
        valid = np.isfinite(d_sub) & (d_sub > 1.0) & (d_sub < 16.0)
        if valid.sum() < 500:
            continue
        zed_3d = np.column_stack([rx_grid[valid] * d_sub[valid], ry_grid[valid] * d_sub[valid], d_sub[valid]])
        tree = cKDTree(zed_3d)

        xyz = np.load(lp)[:, :3].astype(np.float64)
        m = (xyz[:, 0] > 0.8) & (xyz[:, 0] < 22.0) & (np.abs(xyz[:, 1]) < xyz[:, 0] * 1.2)
        xyz = xyz[m]
        h_above = xyz @ up_l + d_l
        v_pts = xyz[(h_above > 0.35) & (h_above < 2.8)]
        r_pts = xyz[np.abs(h_above) <= 0.20]
        v_sub = v_pts[rng.choice(len(v_pts), 800, replace=False)] if len(v_pts) > 800 else v_pts
        r_sub = r_pts[rng.choice(len(r_pts), 600, replace=False)] if len(r_pts) > 600 else r_pts

        objs = []
        op = root / "fase3_deteksi/objects" / f"{idx:06d}.json"
        if idx in DEFAULT_OBJ_FRAMES and op.exists():
            objs = json.loads(op.read_text(encoding="utf-8")).get("objects", [])
        frames.append((idx, r_sub, v_sub, v_pts, depth, tree, objs))

    def params_to_Rt(p):
        R_yaw = Rot.from_rotvec(np.radians(p[0]) * up_c).as_matrix()
        R_tilt = Rot.from_euler("xz", [p[3], p[4]], degrees=True).as_matrix()
        R = R_tilt @ R_yaw @ R_ground
        t = t_up_exact + p[5] * up_c + p[1] * r_c + p[2] * f_c
        return R, t

    def eval_joint(p):
        R, t = params_to_Rt(p)
        reg = 0.005 * (p[3] ** 2 + p[4] ** 2) + 0.08 * (p[5] ** 2)
        rl_all, vl_all, icp_v, obj_errs = [], [], [], []
        for idx, r_sub, v_sub, v_full, depth, tree, objs in frames:
            for pts, acc in ((r_sub, rl_all), (v_sub, vl_all)):
                if len(pts) == 0:
                    continue
                pc = (R @ pts.T).T + t
                z = pc[:, 2]
                m = (z > 2.0) & (z < 18.0)
                if not np.any(m):
                    continue
                pc_m, z_m = pc[m], z[m]
                u = fx * pc_m[:, 0] / z_m + cx
                v = fy * pc_m[:, 1] / z_m + cy
                inb = (u >= 2) & (u < W - 2) & (v >= 2) & (v < H - 2)
                if not np.any(inb):
                    continue
                d = depth[v[inb].astype(int), u[inb].astype(int)]
                good = np.isfinite(d) & (d > 1.0) & (d < 20.0)
                if np.any(good):
                    acc.append(np.log(d[good] / z_m[inb][good]))
            if len(v_sub) > 0:
                pc = (R @ v_sub.T).T + t
                z = pc[:, 2]
                u = fx * pc[:, 0] / np.maximum(z, 0.1) + cx
                v = fy * pc[:, 1] / np.maximum(z, 0.1) + cy
                inb = (z > 1.5) & (z < 15.0) & (u >= 10) & (u < W - 10) & (v >= 10) & (v < H - 10)
                if np.any(inb):
                    dists, _ = tree.query(pc[inb], distance_upper_bound=0.60)
                    icp_v.append(np.minimum(dists, 0.60))
            if objs and len(v_full) > 0:
                pc = (R @ v_full.T).T + t
                z = pc[:, 2]
                m = (z > 1.5) & (z < 20.0)
                pc_m, z_m = pc[m], z[m]
                u = fx * pc_m[:, 0] / z_m + cx
                v = fy * pc_m[:, 1] / z_m + cy
                for o in objs:
                    bb = o.get("bbox2d")
                    if not bb:
                        continue
                    x1, y1, x2, y2 = bb
                    bw, bh = x2 - x1, y2 - y1
                    roi = depth[max(0, int(y1 + 0.15 * bh)):min(H, int(y2 - 0.15 * bh)),
                                max(0, int(x1 + 0.15 * bw)):min(W, int(x2 - 0.15 * bw))]
                    vd = roi[np.isfinite(roi) & (roi > 1.0) & (roi < 20.0)]
                    if len(vd) < 25:
                        continue
                    zed_med = float(np.percentile(vd, 35))
                    inbb = (u >= x1) & (u <= x2) & (v >= y1) & (v <= y2)
                    zs = z_m[inbb]
                    near = zs[np.abs(zs - zed_med) < 3.5]
                    if len(near) >= 3:
                        obj_errs.append(min(abs(float(np.median(near)) - zed_med) / max(zed_med, 2.0), 0.5))
                    else:
                        obj_errs.append(0.5)

        loss_r = float(np.mean(np.minimum(np.abs(np.concatenate(rl_all)), 0.30))) if rl_all else 0.3
        loss_v = float(np.mean(np.minimum(np.abs(np.concatenate(vl_all)), 0.30))) if vl_all else 0.3
        loss_icp = float(np.mean(np.concatenate(icp_v))) if icp_v else 0.6
        loss_obj = float(np.mean(obj_errs)) if obj_errs else 0.0
        return 1.0 * loss_r + 1.5 * loss_v + 0.8 * loss_icp + 1.5 * loss_obj + reg

    p0 = np.array([-0.5, 0.20, -0.20, -1.5, 1.0, -0.10], dtype=np.float64)
    simplex = np.tile(p0, (7, 1))
    for i, st in enumerate([1.2, 0.20, 0.25, 1.0, 0.8, 0.10]):
        simplex[i + 1, i] += st

    res = minimize(eval_joint, p0, method="Nelder-Mead",
                   options={"initial_simplex": simplex, "xatol": 1e-3, "fatol": 1e-4, "maxiter": 1000})
    R_opt, t_opt = params_to_Rt(res.x)
    T_opt = np.eye(4, dtype=np.float64)
    T_opt[:3, :3] = R_opt
    T_opt[:3, 3] = t_opt

    # Validasi fisik & metrik Fase 2 + Fase 6b
    t_c2l = -R_opt.T @ t_opt
    h_cam = float(t_c2l @ up_l + d_l)
    z_ax = R_opt.T @ np.array([0.0, 0.0, 1.0])
    pitch_vs_road = float(np.degrees(np.arcsin(np.clip(np.dot(z_ax, up_l), -1, 1))))

    sys.path.insert(0, str(root))
    import fase2_calibration as f2
    from common import Paths

    res2 = f2.depth_consistency(Paths(root), T_opt, K, W, H, n_frames=20)
    f2_med = float(np.median([r["median"] for r in res2]))
    f2_loss = float(np.median([r["loss"] for r in res2]))
    f2_rx = float(np.median([r["rx"] for r in res2]))
    f2_spread = float(np.ptp([r["median"] for r in res2]))

    # Cek road plane sudut & dz ala Fase 6b (kamera road vs LiDAR road)
    up_c_in_l = R_opt.T @ up_c
    road_ang_deg = float(np.degrees(np.arccos(np.clip(abs(up_c_in_l @ up_l), -1, 1))))
    # titik di jalan kamera [0, h_c, 0]_c * up_c ~ -h_c -> di LiDAR: R^T(-h_c*up_c - t_opt)
    p_road_c_in_l = R_opt.T @ (-h_c * up_c - t_opt)
    road_dz_m = abs(float(p_road_c_in_l @ up_l + d_l))

    print(f"Optimization done: loss={res.fun:.4f}, params={np.round(res.x, 4)}")
    print(f"t_l2c = {np.round(t_opt, 4)}")
    print(f"t_c2l = {np.round(t_c2l, 4)} (cam_h={h_cam:.3f} m, pitch_vs_road={pitch_vs_road:+.2f} deg)")
    print(f"FASE 2: med_log={f2_med:+.4f} (ratio={np.exp(f2_med):.3f}), loss={f2_loss:.4f}, rx={f2_rx:+.1f} deg, spread={f2_spread:.4f}")
    print(f"FASE 6b-like road check: dz={road_dz_m:.3f} m (<=0.25), angle={road_ang_deg:.2f} deg (<=3.0)")

    # Per-object check
    diffs, tot_m, tot_in = [], 0, 0
    for idx, _, _, v_full, depth, _, objs in frames:
        if not objs:
            continue
        pc = (R_opt @ v_full.T).T + t_opt
        m = (pc[:, 2] > 1.0) & (pc[:, 2] < 22.0)
        pc_m, z_m = pc[m], pc[m, 2]
        u = fx * pc_m[:, 0] / z_m + cx
        v = fy * pc_m[:, 1] / z_m + cy
        for o in objs:
            bb = o.get("bbox2d")
            if not bb:
                continue
            x1, y1, x2, y2 = bb
            bw, bh = x2 - x1, y2 - y1
            roi = depth[max(0, int(y1 + 0.15 * bh)):min(H, int(y2 - 0.15 * bh)),
                        max(0, int(x1 + 0.15 * bw)):min(W, int(x2 - 0.15 * bw))]
            vd = roi[np.isfinite(roi) & (roi > 1.0) & (roi < 22.0)]
            if len(vd) < 20:
                continue
            zed_med = float(np.percentile(vd, 35))
            inbb = (u >= x1) & (u <= x2) & (v >= y1) & (v <= y2)
            zs = z_m[inbb]
            tot_in += int(inbb.sum())
            tot_m += int(np.sum(np.abs(zs - zed_med) <= 0.6))
            near = zs[np.abs(zs - zed_med) < 3.5]
            if len(near) > 0:
                diffs.append(abs(float(np.median(near)) - zed_med))
                print(f"  f={idx:4d} #{str(o.get('track_id')):>3s} {o.get('class'):10s} zed={zed_med:5.2f}m lid={np.median(near):5.2f}m diff={np.median(near)-zed_med:+5.2f}m match={int(np.sum(np.abs(zs-zed_med)<=0.6))}/{int(inbb.sum())}")
    if diffs:
        print(f"OBJ SUMMARY: med_|diff|={np.median(diffs):.3f}m, matched(+-0.6m)={tot_m}/{tot_in}")
    return T_opt, rig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--apply", action="store_true", help="Tulis hasil T_lidar_to_cam ke rig_extrinsics.json")
    a = ap.parse_args()
    root = Path(a.out)
    T_opt, rig = calibrate(root)
    if a.apply:
        rig["T_lidar_to_cam"] = T_opt.tolist()
        rig["note"] = (
            f"Ekstrinsik LiDAR->kamera dikalibrasi 6-DOF RGB-D (road-plane + 3D KD-tree + bbox2d depth) "
            f"pada {datetime.date.today().isoformat()}. Menggantikan hasil ICP lama yang bergeser ~2.8m di Z."
        )
        (root / "rig_extrinsics.json").write_text(json.dumps(rig, indent=2), encoding="utf-8")
        print(f"[APPLIED] {root / 'rig_extrinsics.json'} diperbarui.")


if __name__ == "__main__":
    main()

