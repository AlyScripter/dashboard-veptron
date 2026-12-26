#!/usr/bin/env python3
r"""
fase3_fast.py
=============
Fase 3 -- TAHAP A: percepatan TANPA mengubah algoritma/hasil. `fase3_detection.py` (kode asli notebook) TIDAK diubah; modul ini
mengganti dua fungsi di namespace-nya saat dipanggil `install(fase3_detection)`:

  1. lift_bbox_to_3d  -- diprofil (Rute_03, GTX 1650): ~85% waktu fusi 3D; ~5.450 evaluasi _lift_cost per frame, tiap evaluasi
     memanggil puluhan operasi numpy kecil. Perubahan: (a) grid awal (z x yaw, ~1.800 titik, saling bebas) dihitung SEKALIGUS
     secara vektor; (b) evaluasi skalar Nelder-Mead memakai konstanta yang di-cache di ctx + aritmetika float murni utk bagian
     geometri (sudut, proyeksi, edge-loss, IoU) dan numpy hanya utk uji sinar (probe + LiDAR digabung satu lintasan);
     (c) np.cross/stack/moveaxis/nanmax per evaluasi dibuang. Urutan pencarian, kandidat, titik awal, opsi Nelder-Mead,
     hipotesis cermin, dan seluruh logika pasca-pencarian = SAMA dengan aslinya.
  2. _ransac_wall_lines -- (OPSIONAL, default mati; install(f3, ransac=True)) pengundian acak identik, jarak 400 iterasi dalam satu
     perkalian matriks. Terbukti setara, tetapi TIDAK lebih cepat dari aslinya (terikat memori) -> tidak dipasang. Percepatannya
     butuh perubahan hasil (subsampling/cache antar-frame) = Tahap B.

Hasil numerik identik sampai pembulatan floating point (~1e-12); Nelder-Mead boleh berbeda di batas toleransi optimizer bila
dua nilai biaya hampir seri. Pembuktian: tests/test_fase3_fast.py (acak + sintetis) dan tools/verify_fase3_fast.py (data nyata).

PAKAI:  import fase3_fast; fase3_fast.install(fase3_detection)     # run_pipeline.py --fast3
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import minimize

_F3 = None                                   # modul fase3_detection (konstanta & fungsi pembantu dibaca dinamis)
_ORIG = {}
_SX = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]], float)
_SXL = ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0))
_CHUNK = 96                                  # kandidat grid per potongan (membatasi memori: n x probe x 3 float64)

# Usaha pencarian lift_bbox_to_3d. CFG_FULL = perilaku asli (Tahap A, hasil identik). fase3_warm.py (Tahap B) memasang
# konfigurasi lebih ringan lewat set_cfg() HANYA untuk track yang sudah punya riwayat.
CFG_FULL = dict(tops=6, mirror_z=(0.0, -1.5, 1.5), maxiter=600, fatol=1e-5)
_ACTIVE = {"cfg": CFG_FULL}
STATS = {"nm_evals": 0, "grid_pts": 0, "lifts": 0}     # penghitung DETERMINISTIK usaha pencarian (waktu dinding berfluktuasi antarjalan)


def set_cfg(cfg=None):
    _ACTIVE["cfg"] = CFG_FULL if cfg is None else cfg


def bind(f3):
    global _F3
    _F3 = f3


def install(f3, ransac=False):
    """Ganti lift_bbox_to_3d di modul f3 (dan _ransac_wall_lines bila ransac=True -- default MATI: pada uji, versi vektor
    tidak lebih cepat dari aslinya karena biayanya terikat memori, bukan overhead Python). Aman dipanggil berulang."""
    bind(f3)
    if "lift_bbox_to_3d" not in _ORIG:
        _ORIG["lift_bbox_to_3d"] = f3.lift_bbox_to_3d
        _ORIG["_ransac_wall_lines"] = f3._ransac_wall_lines
    f3.lift_bbox_to_3d = lift_bbox_to_3d_fast
    if ransac:
        f3._ransac_wall_lines = ransac_wall_lines_fast
    return f3


def uninstall(f3):
    for k, v in _ORIG.items():
        setattr(f3, k, v)
    _ORIG.clear()
    return f3


# ---------------------------------------------------------------------------------------------------------------------
# Konstanta per-ctx (dihitung sekali per pemanggilan lift_bbox_to_3d)
# ---------------------------------------------------------------------------------------------------------------------
def _ray_dirs(uv, K):
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.stack([(uv[:, 0] - cx) / fx, (uv[:, 1] - cy) / fy, np.ones(len(uv))], 1)


def _prep(ctx):
    c = ctx.get("_fast")
    if c is not None:
        return c
    f3 = _F3
    r, f, up, O = (np.asarray(x, float) for x in ctx["gf"])
    K = np.asarray(ctx["K"], float)
    x1, y1, x2, y2 = (float(v) for v in ctx["bbox"])
    c = dict(r=r, f=f, up=up, O=O, rl=tuple(r.tolist()), fl=tuple(f.tolist()), ul=tuple(up.tolist()), Ol=tuple(O.tolist()),
             K=K, kk=tuple(K[:3, :3].ravel().tolist()), bbox=(x1, y1, x2, y2), wbb=max(x2 - x1, 8.0), hbb=max(y2 - y1, 8.0),
             trunc=tuple(bool(t) for t in ctx["trunc"]), L=float(ctx["L"]), W=float(ctx["W"]), H=float(ctx["H"]),
             s_prior=float(ctx["s_prior"]), w_iou=float(ctx.get("w_iou", 0.0)), w_depth=float(ctx["w_depth"]),
             yaw_priors=[(float(yp["w"]), float(yp["psi"])) for yp in ctx["yaw_priors"]],
             probe=None, lid=None, np_=0)
    pr = ctx["probe"]
    dirs = []
    if c["w_depth"] > 0 and pr is not None:
        z0 = np.asarray(pr[1])                       # dtype asli (float32 dari depth-map): penyebut dihitung dgn dtype itu, seperti aslinya
        c["probe"] = (z0.astype(float), np.maximum(2.0, 0.08 * z0).astype(float))
        zp = z0
        dirs.append(_ray_dirs(np.asarray(pr[0], float), K))
        c["np_"] = len(zp)
    lid = ctx.get("lid")
    if lid is not None:
        z = np.asarray(lid["z"], float)
        c["lid"] = (z, float(f3.LIDAR_HYP_W * lid.get("w_mult", 1.0) * min(1.0, len(z) / f3.LIDAR_HYP_FULL_CONF_PTS)))
        dirs.append(_ray_dirs(np.asarray(lid["uv"], float), K))
    c["dirs"] = np.vstack(dirs) if dirs else None            # probe lalu LiDAR: satu lintasan sinar utk keduanya
    ctx["_fast"] = c
    return c


# ---------------------------------------------------------------------------------------------------------------------
# Biaya skalar (dipakai Nelder-Mead). Setara f3._lift_cost.
# ---------------------------------------------------------------------------------------------------------------------
def _terms_from_rays(c, tmin_all, tmax_all, cost):
    """Tambahkan suku depth-probe & LiDAR (1 titik parameter) dari hasil sinar gabungan. tmin/tmax: (n_sinar,)."""
    n_p = c["np_"]
    if c["probe"] is not None:
        zp, den = c["probe"]
        tmin, tmax = tmin_all[:n_p], tmax_all[:n_p]
        td = np.where(tmax > np.maximum(tmin, 0.1), tmin, np.nan)
        hit = np.isfinite(td)
        if hit.sum() >= 3:
            err = np.abs(td[hit] - zp[hit]) / den[hit]
            cost += c["w_depth"] * (np.mean(np.minimum(err, 1.5)) + 0.5 * (1 - hit.mean()))
        else:
            cost += c["w_depth"] * 1.5
    if c["lid"] is not None:
        z_obs, wconf = c["lid"]
        tmin, tmax = tmin_all[n_p:], tmax_all[n_p:]
        ok = tmax > np.maximum(tmin, 0.1)
        tmin = np.where(ok, tmin, np.nan)
        tmax = np.where(ok, tmax, np.nan)
        e = np.ones(len(z_obs))
        hit = np.isfinite(tmin)
        front = hit & (z_obs < tmin - 0.15)
        inside = hit & ~front & (z_obs <= tmax + 0.3)
        behind = hit & (z_obs > tmax + 0.3)
        e[inside] = 0.0
        e[front] = np.minimum((tmin[front] - z_obs[front]) / 1.0, 1.0)
        e[behind] = 0.3
        cost += wconf * e.mean()
    return cost


def _cost_scalar(c, a, b, psi, sc):
    """a, b, psi: float; sc: float atau None (None = skala = s_prior & tanpa penalti ukuran, seperti len(p) == 3 di aslinya)."""
    f3 = _F3
    if sc is None:
        s = c["s_prior"]
    else:
        lo_s, hi_s = f3.SIZE_SCALE_RANGE
        s = hi_s if sc > hi_s else (lo_s if sc < lo_s else sc)
    Ls, Ws, Hs = c["L"] * s, c["W"] * s, c["H"] * s
    r0, r1, r2 = c["rl"]; f0, f1, f2 = c["fl"]; u0, u1, u2 = c["ul"]; O0, O1, O2 = c["Ol"]
    G0 = O0 + a * r0 + b * f0; G1 = O1 + a * r1 + b * f1; G2 = O2 + a * r2 + b * f2
    cp, sp = math.cos(psi), math.sin(psi)
    h0 = cp * f0 + sp * r0; h1 = cp * f1 + sp * r1; h2 = cp * f2 + sp * r2
    s0 = u1 * h2 - u2 * h1; s1 = u2 * h0 - u0 * h2; s2 = u0 * h1 - u1 * h0
    hl, hw = Ls / 2, Ws / 2
    k00, k01, k02, k10, k11, k12, k20, k21, k22 = c["kk"]
    us, vs = [], []
    for sx0, sx1 in _SXL:
        for top in (0.0, Hs):
            ax, bx = hl * sx0, hw * sx1
            X = G0 + ax * h0 + bx * s0 + top * u0
            Y = G1 + ax * h1 + bx * s1 + top * u1
            Z = G2 + ax * h2 + bx * s2 + top * u2
            if Z < 0.5:
                return 1e3
            w = k20 * X + k21 * Y + k22 * Z
            us.append((k00 * X + k01 * Y + k02 * Z) / w)
            vs.append((k10 * X + k11 * Y + k12 * Z) / w)
    x1, y1, x2, y2 = c["bbox"]
    umin, umax, vmin, vmax = min(us), max(us), min(vs), max(vs)
    t0, t1, t2, t3 = c["trunc"]
    e0 = (umin - x1) / c["wbb"]; e1 = (vmin - y1) / c["hbb"]; e2 = (umax - x2) / c["wbb"]; e3 = (vmax - y2) / c["hbb"]
    if t0 and e0 < 0.0: e0 = 0.0
    if t1 and e1 < 0.0: e1 = 0.0
    if t2 and e2 > 0.0: e2 = 0.0
    if t3 and e3 > 0.0: e3 = 0.0
    cost = (((math.sqrt(e0 * e0 + 1e-4) - 1e-2) + (math.sqrt(e1 * e1 + 1e-4) - 1e-2)) + (math.sqrt(e2 * e2 + 1e-4) - 1e-2)) \
        + (math.sqrt(e3 * e3 + 1e-4) - 1e-2)
    if c["w_iou"] > 0:
        p0, p1, p2, p3 = umin, vmin, umax, vmax
        if t0 and p0 < x1: p0 = x1
        if t1 and p1 < y1: p1 = y1
        if t2 and p2 > x2: p2 = x2
        if t3 and p3 > y2: p3 = y2
        ix1, iy1, ix2, iy2 = max(p0, x1), max(p1, y1), min(p2, x2), min(p3, y2)
        inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
        un = (p2 - p0) * (p3 - p1) + (x2 - x1) * (y2 - y1) - inter
        cost += c["w_iou"] * (1.0 - (inter / un if un > 0 else 0.0))
    dirs = c["dirs"]
    if dirs is not None:
        G = np.array((G0, G1, G2))
        Rm = np.array(((h0, h1, h2), (s0, s1, s2), (u0, u1, u2)))
        d_b = dirs @ Rm.T
        o_b = Rm @ (-G)
        lo = np.array((-Ls / 2, -Ws / 2, 0.0)); hi = np.array((Ls / 2, Ws / 2, Hs))
        t1_ = (lo - o_b) / d_b
        t2_ = (hi - o_b) / d_b
        tmin = np.fmax.reduce(np.minimum(t1_, t2_), 1)
        tmax = np.fmin.reduce(np.maximum(t1_, t2_), 1)
        cost = _terms_from_rays(c, tmin, tmax, cost)
    for w, ps in c["yaw_priors"]:
        cost += w * (1 - math.cos(2 * (psi - ps)))
    if sc is not None:
        cost += f3.SIZE_SCALE_PRIOR_W * (math.log(s) - math.log(c["s_prior"])) ** 2
    return float(cost)


# ---------------------------------------------------------------------------------------------------------------------
# Biaya grid (vektor). Setara f3._lift_cost((a, b, psi), ctx) utk banyak (a, b, psi) sekaligus; skala = s_prior.
# ---------------------------------------------------------------------------------------------------------------------
def _cost_chunk(c, a, b, psi):
    n = len(a)
    r, f, up, O = c["r"], c["f"], c["up"], c["O"]
    s = c["s_prior"]
    Ls, Ws, Hs = c["L"] * s, c["W"] * s, c["H"] * s
    G = O + a[:, None] * r + b[:, None] * f
    hd = np.cos(psi)[:, None] * f + np.sin(psi)[:, None] * r
    sd = np.cross(up, hd)
    bot = G[:, None, :] + ((Ls / 2) * _SX[:, 0])[None, :, None] * hd[:, None, :] + ((Ws / 2) * _SX[:, 1])[None, :, None] * sd[:, None, :]
    C = np.concatenate([bot, bot + Hs * up], axis=1)                          # (n, 8, 3)
    bad = (C[:, :, 2] < 0.5).any(1)
    uvw = np.einsum("ij,nkj->nki", c["K"], C)
    u = uvw[..., 0] / uvw[..., 2]
    v = uvw[..., 1] / uvw[..., 2]
    x1, y1, x2, y2 = c["bbox"]
    umin, umax, vmin, vmax = u.min(1), u.max(1), v.min(1), v.max(1)
    t0, t1, t2, t3 = c["trunc"]
    e0 = (umin - x1) / c["wbb"]; e1 = (vmin - y1) / c["hbb"]; e2 = (umax - x2) / c["wbb"]; e3 = (vmax - y2) / c["hbb"]
    if t0: e0 = np.maximum(e0, 0.0)
    if t1: e1 = np.maximum(e1, 0.0)
    if t2: e2 = np.minimum(e2, 0.0)
    if t3: e3 = np.minimum(e3, 0.0)
    cost = (((np.sqrt(e0 ** 2 + 1e-4) - 1e-2) + (np.sqrt(e1 ** 2 + 1e-4) - 1e-2)) + (np.sqrt(e2 ** 2 + 1e-4) - 1e-2)) \
        + (np.sqrt(e3 ** 2 + 1e-4) - 1e-2)
    if c["w_iou"] > 0:
        p0, p1, p2, p3 = umin.copy(), vmin.copy(), umax.copy(), vmax.copy()
        if t0: p0 = np.maximum(p0, x1)
        if t1: p1 = np.maximum(p1, y1)
        if t2: p2 = np.minimum(p2, x2)
        if t3: p3 = np.minimum(p3, y2)
        inter = np.maximum(0.0, np.minimum(p2, x2) - np.maximum(p0, x1)) * np.maximum(0.0, np.minimum(p3, y2) - np.maximum(p1, y1))
        un = (p2 - p0) * (p3 - p1) + (x2 - x1) * (y2 - y1) - inter
        cost = cost + c["w_iou"] * (1.0 - np.where(un > 0, inter / np.where(un > 0, un, 1.0), 0.0))
    if c["dirs"] is not None:
        Rm = np.stack([hd, sd, np.broadcast_to(up, (n, 3))], axis=1)           # (n, 3, 3): baris = sumbu box
        d_b = c["dirs"] @ Rm.transpose(0, 2, 1)                                # (n, sinar, 3)
        o_b = np.einsum("njk,nk->nj", Rm, -G)
        lo = np.array((-Ls / 2, -Ws / 2, 0.0)); hi = np.array((Ls / 2, Ws / 2, Hs))
        t1_ = (lo - o_b[:, None, :]) / d_b
        t2_ = (hi - o_b[:, None, :]) / d_b
        tmin = np.fmax.reduce(np.minimum(t1_, t2_), 2)
        tmax = np.fmin.reduce(np.maximum(t1_, t2_), 2)
        n_p = c["np_"]
        if c["probe"] is not None:
            zp, den = c["probe"]
            tm, tx = tmin[:, :n_p], tmax[:, :n_p]
            td = np.where(tx > np.maximum(tm, 0.1), tm, np.nan)
            hit = np.isfinite(td)
            cnt = hit.sum(1)
            err = np.where(hit, np.minimum(np.abs(td - zp[None, :]) / den[None, :], 1.5), 0.0)
            mean_err = err.sum(1) / np.maximum(cnt, 1)
            cost = cost + np.where(cnt >= 3, c["w_depth"] * (mean_err + 0.5 * (1 - cnt / n_p)), c["w_depth"] * 1.5)
        if c["lid"] is not None:
            z_obs, wconf = c["lid"]
            tm, tx = tmin[:, n_p:], tmax[:, n_p:]
            ok = tx > np.maximum(tm, 0.1)
            tm = np.where(ok, tm, np.nan)
            tx = np.where(ok, tx, np.nan)
            hit = np.isfinite(tm)
            front = hit & (z_obs[None, :] < tm - 0.15)
            inside = hit & ~front & (z_obs[None, :] <= tx + 0.3)
            e = np.where(~hit, 1.0, np.where(front, np.minimum((tm - z_obs[None, :]) / 1.0, 1.0), np.where(inside, 0.0, 0.3)))
            cost = cost + wconf * e.mean(1)
    for w, ps in c["yaw_priors"]:
        cost = cost + w * (1 - np.cos(2 * (psi - ps)))
    return np.where(bad, 1e3, cost)


def cost_grid(ctx, a, b, psi):
    c = _prep(ctx)
    a, b, psi = (np.asarray(x, float) for x in (a, b, psi))
    out = np.empty(len(a))
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        for s in range(0, len(a), _CHUNK):
            out[s:s + _CHUNK] = _cost_chunk(c, a[s:s + _CHUNK], b[s:s + _CHUNK], psi[s:s + _CHUNK])
    return out


# ---------------------------------------------------------------------------------------------------------------------
# lift_bbox_to_3d (salinan logika asli; hanya evaluasi biaya yang diganti)
# ---------------------------------------------------------------------------------------------------------------------
def lift_bbox_to_3d_fast(bbox, depth, K, gf, dims, img_wh, depth_prior=None, yaw_priors=(), fix_yaw=None,
                         w_depth=None, s_prior=1.0, allow_scale=True,
                         occ_sides=(False, False, False, False), w_iou=None, lid=None):
    f3 = _F3
    if w_depth is None:
        w_depth = f3.LIFT_W_DEPTH
    if w_iou is None:
        w_iou = f3.LIFT_W_IOU
    L, W, H = dims
    r, f, up, O = gf
    Wimg, Himg = img_wh
    trunc_border = (bbox[0] <= 2, bbox[1] <= 2, bbox[2] >= Wimg - 2, bbox[3] >= Himg - 2)
    trunc = tuple(bool(tb or oc) for tb, oc in zip(trunc_border, occ_sides))
    probe = f3._make_probe(bbox, depth) if depth is not None else None
    use_depth = probe is not None and len(probe[0]) >= 6
    ctx = dict(L=L, W=W, H=H, K=K, gf=gf, bbox=bbox, trunc=trunc, probe=probe if use_depth else None,
               w_depth=w_depth if use_depth else 0.0, yaw_priors=list(yaw_priors), s_prior=s_prior, w_iou=w_iou, lid=lid)
    c = _prep(ctx)

    def cost1(p):
        STATS["nm_evals"] += 1
        v = p.tolist()
        return _cost_scalar(c, v[0], v[1], v[2], v[3] if len(v) > 3 else None)

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    xc = ((bbox[0] + bbox[2]) / 2 - cx) / fx
    ray = np.array([xc, (bbox[3] - cy) / fy, 1.0])
    denom = up @ ray
    z_contact = float((up @ O) / denom) if denom < -1e-6 else None
    zs = [z for z in (z_contact if (z_contact and 1 < z_contact < 80) else None, depth_prior) if z]
    z_lo = max(1.5, (min(zs) if zs else 5.0) - 1.5); z_hi = (max(zs) if zs else 40.0) + 1.5 + 0.5 * L
    yaws = np.radians(np.arange(-90, 90, f3.LIFT_YAW_STEP_DEG)) if fix_yaw is None else np.array([fix_yaw])
    # ---- grid awal: semua (z, yaw) sekaligus (aslinya loop skalar; urutan kandidat dipertahankan: z luar, yaw dalam) ----
    zgrid = np.arange(z_lo, z_hi, f3.LIFT_Z_STEP_M)
    a0s = xc * zgrid
    b0s = (zgrid - O[2] - a0s * r[2]) / max(f[2], 1e-6)
    A = np.repeat(a0s, len(yaws)); B = np.repeat(b0s, len(yaws)); PSI = np.tile(yaws, len(zgrid))
    STATS["lifts"] += 1; STATS["grid_pts"] += len(A)
    costs = cost_grid(ctx, A, B, PSI).tolist()
    cand = list(zip(costs, A, B, PSI))
    cand.sort(key=lambda t: t[0])
    tops, seen = [], []
    for cd in cand:
        if not seen or all(f3._ang_diff_mod_pi(cd[3], s_) > np.radians(20) or abs(cd[2] - t_) > 2.0 for s_, t_ in seen):
            tops.append(cd); seen.append((cd[3], cd[2]))
        if len(tops) >= _ACTIVE["cfg"]["tops"]:
            break
    sols = []
    cfg = _ACTIVE["cfg"]
    nm_opt = dict(xatol=1e-3, fatol=cfg["fatol"], maxiter=cfg["maxiter"])
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        for cd in tops:
            if fix_yaw is None:
                x0 = np.array(list(cd[1:]) + ([s_prior] if allow_scale else []))
                res = minimize(cost1, x0, method="Nelder-Mead", options=nm_opt)
                x = res.x if allow_scale else np.r_[res.x, s_prior]
                sols.append((res.fun, x))
            else:
                x0 = np.array(list(cd[1:3]) + ([s_prior] if allow_scale else []))
                res = minimize(lambda p: cost1(np.r_[p[0], p[1], fix_yaw, p[2:]]), x0, method="Nelder-Mead")
                x = np.array([res.x[0], res.x[1], fix_yaw, res.x[2] if allow_scale else s_prior])
                sols.append((res.fun, x))
        sols.sort(key=lambda t: t[0])
        best = sols[0]
        alt = next((s_ for s_ in sols[1:] if f3._ang_diff_mod_pi(s_[1][2], best[1][2]) > np.radians(25)
                    or np.linalg.norm(s_[1][:2] - best[1][:2]) > 2.0), None)
        a, b, psi = best[1][:3]
        sc = float(np.clip(best[1][3], *f3.SIZE_SCALE_RANGE))
        psi = float(((psi + np.pi / 2) % np.pi) - np.pi / 2)
        L0, W0, H0 = L, W, H
        L, W, H = L * sc, W * sc, H * sc
        C = f3.box_corners_cam(a, b, psi, L, W, H, gf)
        mirror = None
        if fix_yaw is None:
            beta = float(np.arctan2(a, b))
            psi_m = float(((2 * beta - psi) + np.pi / 2) % np.pi - np.pi / 2)
            if f3._ang_diff_mod_pi(psi_m, psi) >= np.radians(f3.MIRROR_MIN_SEP_DEG):
                best_m = None
                for z_try in cfg["mirror_z"]:
                    ray_len = np.hypot(a, b)
                    k = (ray_len + z_try) / max(ray_len, 1e-6)
                    x0 = np.array([a * k, b * k] + ([sc] if allow_scale else []))
                    res = minimize(lambda p: cost1(np.r_[p[0], p[1], psi_m, p[2:]]), x0, method="Nelder-Mead",
                                   options=nm_opt)
                    if best_m is None or res.fun < best_m.fun:
                        best_m = res
                scm = float(np.clip(best_m.x[2], *f3.SIZE_SCALE_RANGE)) if allow_scale else s_prior
                Cm = f3.box_corners_cam(best_m.x[0], best_m.x[1], psi_m, L0 * scm, W0 * scm, H0 * scm, gf)
                if np.all(Cm[:, 2] > 0.5):
                    mirror = dict(a=float(best_m.x[0]), b=float(best_m.x[1]), psi=psi_m, size_scale=scm,
                                  dims=(L0 * scm, W0 * scm, H0 * scm), corners_cam=Cm, uv=f3.project_cam(Cm, K),
                                  loss=float(best_m.fun))
    return dict(mirror=mirror, a=float(a), b=float(b), psi=psi, size_scale=sc, dims=(L, W, H), corners_cam=C, uv=f3.project_cam(C, K),
                loss=float(best[0]), alt_loss=(float(alt[0]) if alt else None), alt_psi=(float(alt[1][2]) if alt else None),
                ground_contact_depth=z_contact, used_depth_probe=bool(use_depth), n_probe=int(len(probe[0])) if probe is not None else 0)


# ---------------------------------------------------------------------------------------------------------------------
# RANSAC garis dinding (urutan RNG identik, jarak divektorkan)
# ---------------------------------------------------------------------------------------------------------------------
def ransac_wall_lines_fast(xy, rng):
    f3 = _F3
    iters, max_lines, min_in = f3.OBJSEL_WALL_RANSAC_ITERS, f3.OBJSEL_WALL_MAX_LINES, f3.OBJSEL_WALL_MIN_INLIERS
    thr, min_ext, min_cont = f3.OBJSEL_WALL_LINE_THR_M, f3.OBJSEL_WALL_MIN_EXTENT_M, f3.OBJSEL_WALL_MIN_CONTINUITY
    lines = []
    pool = np.arange(len(xy))
    for _ in range(max_lines):
        if len(pool) < min_in:
            break
        P = xy[pool]
        n = len(P)
        ia = np.empty(iters, np.int64); ib = np.empty(iters, np.int64)
        for k in range(iters):                                   # pengundian: jumlah & urutan sama dgn aslinya (RNG identik)
            ia[k], ib[k] = rng.choice(n, 2, replace=False)
        Pa, Pb = P[ia], P[ib]
        D = Pb - Pa
        nd = np.sqrt(D[:, 0] * D[:, 0] + D[:, 1] * D[:, 1])
        valid = nd >= 2.0
        Dn = D / np.where(valid, nd, 1.0)[:, None]
        # jarak titik-ke-garis utk semua iterasi: satu perkalian matriks (n,2)@(2,iters); beda dgn aslinya hanya ~1e-15 (urutan penjumlahan)
        Nrm = np.stack([Dn[:, 1], -Dn[:, 0]], 0)                  # (2, iters): normal garis
        c0 = (Pa * Nrm.T).sum(1)
        INL = (np.abs(P @ Nrm - c0[None, :]) < thr).T            # (iters, n)
        CNT = INL.sum(1)
        best, best_cnt = None, 0
        for k in range(iters):
            if not valid[k]:
                continue
            cnt = int(CNT[k])
            if cnt <= best_cnt or cnt < min_in:
                continue
            d = Dn[k]
            t = (P[INL[k]] - Pa[k]) @ d
            ext = float(np.percentile(t, 98) - np.percentile(t, 2))
            if ext < min_ext:
                continue
            cells = np.unique(np.floor((t - t.min()) / 0.5).astype(int))
            cont = len(cells) / max(1.0, (t.max() - t.min()) / 0.5 + 1)
            if cont < min_cont:
                continue
            best, best_cnt = (Pa[k].copy(), d.copy()), cnt
        if best is None:
            break
        p0, d = best
        lines.append((p0, d))
        pool = pool[np.abs((xy[pool, 0] - p0[0]) * d[1] - (xy[pool, 1] - p0[1]) * d[0]) >= thr]
    return lines
