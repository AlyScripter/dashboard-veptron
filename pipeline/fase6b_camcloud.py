#!/usr/bin/env python3
r"""
fase6b_camcloud.py
==================
Fase 6b - Point cloud kamera RGB-D bersegmentasi (SETELAH Fase 6). Lapisan visual tambahan untuk dashboard: kerucut 3D dari depth ZED,
berwarna RGB, titik objek (Vehicle/Person) ditandai dari mask YOLO-seg, jalan dari segmentasi kamera Fase 6. Box 3D TIDAK dikirim ulang:
objek tetap hanya dari /bev/frame (Fase 5) -> tidak ada objek dobel.

INPUT : rgb/, depth/, sync_table.csv (Fase 1) | calib/calib_config.json (Fase 2) | fase3_deteksi/objects (bbox2d + corners_lidar)
        | fase6_seg_cam/ (opsional; tanpa itu tak ada titik kelas jalan)
OUTPUT: fase6b_camcloud/<idx:06d>.json  {"sv":1,"i","t","n","fmt","u","p"}  (p = base64 biner, n titik x 10 byte, little-endian:
          x,y,z int16 (satuan u = 0,01 m, FRAME LiDAR: x depan, y kiri, z atas, sama dgn /bev/frame), r,g,b uint8, kelas uint8)
        fase6b_camcloud/summary_frames.csv, objects_stats.csv (diagnostik per objek), fase6b_done.json, checkpoints/fase6b_report.json
KELAS : 0 lainnya | 1 jalan (Fase 6) | 4 Vehicle | 5 Person   (sama dgn palet Fase 4/5)

METODE (tanpa pelatihan, semua sudah ada di pipeline):
  1. depth -> titik 3D dgn K (0,5 < z < 30 m; depth ZED jauh kurang akurat), dipindah ke frame LiDAR dgn T_cam_to_lidar (Fase 2).
  2. titik objek = piksel di dalam mask YOLO-seg DAN di dalam box 3D Fase 3 yang dilebarkan 0,4 m (membuang latar yang bocor di tepi
     mask). Objek tanpa mask -> isi box (margin 0,15 m) di dalam bbox 2D. Mask didapat dgn segmentasi ulang ringan (tanpa tracker) lalu
     dicocokkan ke objek Fase 3 lewat kelas + IoU bbox >= 0,5. Fase 3 tidak disentuh.
  3. downsample voxel adaptif per jarak (0,20/0,30/0,50 m; titik objek 0,08 m): ~9 rb titik, ~120 KB per frame (terukur pd adegan sintetis).
CHECKPOINT (otomatis): satu file per frame ber-RGB+depth & skema valid [FAIL]; titik finite & dalam rentang [FAIL]; offset tinggi + sudut bidang jalan
  kamera vs LiDAR (cek kalibrasi/depth/pitch) [WARN]; titik objek menempel box (persentil-90 jarak keluar) [WARN]; objek <= 12 m yang punya titik kamera
  [WARN] (depth ZED Rute_03 kosong di > ~15 m); kegagalan YOLO-seg per frame [WARN]; ukuran rata-rata [WARN].
  Catatan: ambang cakupan & penempelan dikalibrasi dari run nyata Rute_03 (objects_stats.csv), bukan dari teori.
"""
from __future__ import annotations

import base64
import json
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from common import Checker, Paths, Timer, resolve_by_name

try:
    from tqdm import tqdm
except ImportError:                             # pragma: no cover
    def tqdm(x, **kw):
        return x

SCHEMA_VERSION = 1
FMT = "xyz16_rgb8_cls8"
UNIT_M = 0.01
REC_BYTES = 10

Z_MIN_M, Z_MAX_M = 0.5, 30.0
VOXEL_BANDS = ((10.0, 0.20), (20.0, 0.30), (1e9, 0.50))      # (jarak xy maks, ukuran voxel)
OBJ_VOXEL_M = 0.08
MAX_POINTS = 20000
BOX_MARGIN_MASK_M = 0.40
BOX_MARGIN_NOMASK_M = 0.15
INBOX_TOL_M = 0.10            # toleransi ukur 'di dalam box': titik depth tepat DI PERMUKAAN box, jadi margin 0 sama dgn 50% acak
BBOX_PAD_PX = 10
MATCH_IOU = 0.5
SEG_CONF = 0.30
MIN_INST_PTS = 5

CLS_OTHER, CLS_ROAD, CLS_VEHICLE, CLS_PERSON = 0, 1, 4, 5
OBJECT_CLASS_ID = {"Car": CLS_VEHICLE, "Motorcycle": CLS_VEHICLE, "Bicycle": CLS_VEHICLE, "Person": CLS_PERSON}
YOLO_MODEL_NAME = "yolo11l-seg.pt"                            # SAMA dgn Fase 3 (fase3_detection.YOLO_MODEL_NAME)
COCO_IDS = {"person": 0, "bicycle": 1, "car": 2, "motorcycle": 3, "bus": 5, "truck": 7}
COCO_TO_LOCAL = {"car": "Car", "truck": "Car", "bus": "Car", "person": "Person", "bicycle": "Bicycle", "motorcycle": "Motorcycle"}

MAX_ROAD_ANGLE_DEG = 3.0
MAX_ROAD_DZ_M = 0.25          # |median z jalan kamera - median z jalan LiDAR| (WARN)
MAX_OUT_P90_M = 0.40          # median (antar objek) dari persentil-90 jarak titik objek ke LUAR box; box Fase 3 berukuran kanonik, jadi titik tepi bodi sedikit keluar
MIN_OBJ_COVER = 0.80
OBJ_COVER_RANGE_M = 12.0      # depth ZED di rekaman Rute_03 praktis kosong di > ~15 m -> cakupan hanya dinilai di jangkauan depth
MAX_SEG_ERR_FRAC = 0.02
DEFAULT_IO_THREADS = 2
MAX_AVG_KB = 150.0
N_CAL_FRAMES = 25


# ---------------------------------------------------------------------------------------------------------------------
# Geometri
# ---------------------------------------------------------------------------------------------------------------------
def load_calib(path):
    with open(path, encoding="utf-8") as f:
        c = json.load(f)
    T_lc = np.asarray(c["T_lidar_to_cam"], float)
    return np.linalg.inv(T_lc), np.asarray(c["K"], float).reshape(3, 3), int(c.get("IMG_W", 0)), int(c.get("IMG_H", 0))


def obj_box(o):
    """Objek Fase 3 -> (pusat(3), sumbu(3x3: baris = hadap, lebar, atas), setengah-ukuran(3)) di frame LiDAR.
    Pakai corners_lidar bila ada (urutan box_corners_cam: 0-3 alas, 4-7 atap), selain itu center_xyz + yaw + ukuran."""
    cl = o.get("corners_lidar")
    if cl is not None and np.asarray(cl).shape == (8, 3) and np.isfinite(np.asarray(cl, float)).all():
        C = np.asarray(cl, float)
        c = C.mean(0)
        ev = [C[1] - C[2], C[0] - C[1], C[4] - C[0]]                # panjang, lebar, tinggi
        half = np.array([np.linalg.norm(e) for e in ev]) / 2.0
        if (half > 1e-3).all():
            ax = np.stack([e / np.linalg.norm(e) for e in ev], 0)
            return c, ax, half
    c = np.asarray(o["center_xyz"], float)
    yaw = float(o.get("yaw_rad", 0.0))
    ax = np.array([[np.cos(yaw), np.sin(yaw), 0.0], [-np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
    half = np.array([float(o.get("length_m", 4.0)), float(o.get("width_m", 1.8)), float(o.get("height_m", 1.5))]) / 2.0
    return c, ax, half


def points_in_box(P, box, margin):
    c, ax, half = box
    d = (P - c) @ ax.T
    return (np.abs(d) <= (half + margin)).all(1)


def _outside_dist(P, box):
    """Jarak tiap titik ke LUAR box (0 bila di dalam), norma maks per sumbu -> mendiagnosis box meleset vs titik memang di tepi."""
    c, ax, half = box
    d = np.abs((P - c) @ ax.T) - half
    return np.clip(d, 0.0, None).max(1)


def backproject(depth, K, T_cam_to_lidar):
    """depth (H,W) -> (P lidar (N,3) float32, u (N,), v (N,)) untuk piksel valid."""
    ok = np.isfinite(depth) & (depth > Z_MIN_M) & (depth < Z_MAX_M)
    v, u = np.nonzero(ok)
    z = depth[v, u].astype(np.float64)
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    pc = np.stack([x, y, z], 1)
    P = pc @ T_cam_to_lidar[:3, :3].T + T_cam_to_lidar[:3, 3]
    return P.astype(np.float32), u, v


def voxel_keep(P, cls):
    """Indeks titik yang dipertahankan (naik): 1 titik per (voxel, band, kelas). Titik objek memakai voxel halus."""
    n = len(P)
    if n == 0:
        return np.zeros(0, np.int64)
    r = np.hypot(P[:, 0], P[:, 1])
    size = np.empty(n)
    band = np.zeros(n, np.int64)
    lo = 0.0
    for b, (hi, s) in enumerate(VOXEL_BANDS):
        m = (r >= lo) & (r < hi)
        size[m] = s
        band[m] = b
        lo = hi
    inst = (cls == CLS_VEHICLE) | (cls == CLS_PERSON)
    size[inst] = OBJ_VOXEL_M
    band[inst] = 3
    off = 1 << 14
    vox = np.floor(P.astype(np.float64) / size[:, None]).astype(np.int64) + off
    if vox.min() < 0 or vox.max() >= 2 * off:
        raise ValueError("indeks voxel di luar rentang (koordinat tidak wajar)")
    key = (((vox[:, 0] << 15 | vox[:, 1]) << 15 | vox[:, 2]) << 2 | band) << 3 | cls.astype(np.int64)
    _, first = np.unique(key, return_index=True)
    return np.sort(first)


def build_cloud(rgb, depth, K, T_cam_to_lidar, seg=None, objects=(), masks=None):
    """Satu frame -> dict(P float32 (N,3), rgb uint8 (N,3), cls uint8 (N,), stats).
    rgb (H,W,3) uint8 | depth (H,W) float32 meter | seg (H,W) uint8 Fase 6 atau None | objects: list objek Fase 3 |
    masks: dict {indeks objek: bool (H,W)} (objek tanpa entri -> pakai isi box)."""
    H, W = depth.shape
    P, u, v = backproject(depth, K, T_cam_to_lidar)
    n_raw = len(P)
    cls = np.zeros(n_raw, np.uint8)
    if seg is not None and seg.shape == depth.shape:
        cls[seg[v, u] == 1] = CLS_ROAD
    obj_stats = []
    order = sorted(range(len(objects)), key=lambda i: float(objects[i].get("distance_m") or 1e9))   # objek terdekat memilih titik dulu
    taken = np.zeros(n_raw, bool)
    for oi in order:
        o = objects[oi]
        bb = o.get("bbox2d")
        cid = OBJECT_CLASS_ID.get(o.get("class"))
        if bb is None or cid is None or n_raw == 0:
            continue
        box = obj_box(o)
        x1, y1, x2, y2 = (float(t) for t in bb)
        cand = np.nonzero((u >= x1 - BBOX_PAD_PX) & (u <= x2 + BBOX_PAD_PX) & (v >= y1 - BBOX_PAD_PX) & (v <= y2 + BBOX_PAD_PX) & ~taken)[0]
        mk = None if masks is None else masks.get(oi)
        n_bbox = int(len(cand))
        if mk is not None and mk.shape == depth.shape:
            cand = cand[mk[v[cand], u[cand]]]
            sel = cand[points_in_box(P[cand], box, BOX_MARGIN_MASK_M)]
        else:
            mk = None
            sel = cand[points_in_box(P[cand], box, BOX_MARGIN_NOMASK_M)]
        taken[sel] = True
        cls[sel] = cid
        strict = float(points_in_box(P[sel], box, INBOX_TOL_M).mean()) if len(sel) else None
        out_d = _outside_dist(P[sel], box) if len(sel) else None
        obj_stats.append(dict(i=int(oi), id=o.get("track_id"), cls=o.get("class"), src=o.get("source"), status=o.get("status"),
                              dist=float(o.get("distance_m") or 0.0), mask=mk is not None, n_bbox=n_bbox, n_cand=int(len(cand)),
                              n_inst=int(len(sel)), inbox=strict,
                              inbox30=(float(points_in_box(P[sel], box, 0.30).mean()) if len(sel) else None),
                              out_med=(None if out_d is None else float(np.median(out_d))),
                              out_p90=(None if out_d is None else float(np.percentile(out_d, 90)))))
    keep = voxel_keep(P, cls)
    if len(keep) > MAX_POINTS:                                   # jarang: pertahankan semua titik objek, sisanya subsampel merata
        inst = np.isin(cls[keep], (CLS_VEHICLE, CLS_PERSON))
        rest = keep[~inst]
        stride = int(np.ceil(len(rest) / max(MAX_POINTS - int(inst.sum()), 1)))
        keep = np.sort(np.concatenate([keep[inst], rest[::stride]]))
    colors = rgb[v[keep], u[keep]] if len(keep) else np.zeros((0, 3), np.uint8)
    return dict(P=P[keep], rgb=colors.astype(np.uint8), cls=cls[keep], n_raw=n_raw, objects=obj_stats)


# ---------------------------------------------------------------------------------------------------------------------
# Format kabel
# ---------------------------------------------------------------------------------------------------------------------
def pack_record(idx, t, P, rgb, cls):
    q = np.clip(np.round(P.astype(np.float64) / UNIT_M), -32768, 32767).astype("<i2")
    rec = np.empty((len(P), REC_BYTES), np.uint8)
    rec[:, :6] = q.view(np.uint8).reshape(len(P), 6)
    rec[:, 6:9] = rgb
    rec[:, 9] = cls
    return {"sv": SCHEMA_VERSION, "i": int(idx), "t": (None if t is None else float(t)), "n": int(len(P)), "fmt": FMT, "u": UNIT_M,
            "p": base64.b64encode(rec.tobytes()).decode("ascii")}


def unpack_record(r):
    """Kebalikan pack_record (dipakai tes & checkpoint): -> (P float64 (n,3) meter, rgb uint8 (n,3), cls uint8 (n,))."""
    raw = np.frombuffer(base64.b64decode(r["p"]), np.uint8)
    if len(raw) != r["n"] * REC_BYTES:
        raise ValueError(f"panjang biner {len(raw)} != n*{REC_BYTES} = {r['n'] * REC_BYTES}")
    rec = raw.reshape(-1, REC_BYTES)
    P = np.ascontiguousarray(rec[:, :6]).view("<i2").reshape(-1, 3).astype(np.float64) * r["u"]
    return P, rec[:, 6:9].copy(), rec[:, 9].copy()


# ---------------------------------------------------------------------------------------------------------------------
# Mask YOLO-seg (segmentasi ulang ringan, tanpa tracker) + pencocokan ke objek Fase 3
# ---------------------------------------------------------------------------------------------------------------------
def make_segmenter(model_name=None, device=None):
    """-> segment(rgb_path) -> list dict(cls, bbox2d, mask bool (H,W), conf). ultralytics dimuat malas."""
    from ultralytics import YOLO
    import cv2
    model = YOLO(model_name or YOLO_MODEL_NAME)
    classes = sorted(COCO_IDS.values())
    names = {v: k for k, v in COCO_IDS.items()}

    def segment(rgb_path, size_hw=None):
        r = model.predict(str(rgb_path), verbose=False, conf=SEG_CONF, classes=classes, retina_masks=True, agnostic_nms=True)[0]
        out = []
        if r.masks is None:
            return out
        m = r.masks.data.cpu().numpy()
        b = r.boxes.xyxy.cpu().numpy()
        c = r.boxes.cls.cpu().numpy().astype(int)
        s = r.boxes.conf.cpu().numpy()
        for i in range(len(b)):
            mk = m[i] > 0.5
            if size_hw is not None and mk.shape != tuple(size_hw):
                mk = cv2.resize(mk.astype(np.uint8), (size_hw[1], size_hw[0]), interpolation=cv2.INTER_NEAREST) > 0
            out.append(dict(cls=COCO_TO_LOCAL[names[int(c[i])]], bbox2d=[float(x) for x in b[i]], mask=mk, conf=float(s[i])))
        return out
    return segment


def _iou(a, b):
    ix1, iy1, ix2, iy2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(ix2 - ix1, 0.0) * max(iy2 - iy1, 0.0)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def match_masks(objects, dets, min_iou=MATCH_IOU):
    """Cocokkan objek Fase 3 <-> deteksi (kelas sama, IoU bbox >= min_iou, satu-satu, IoU terbesar dulu) -> {indeks objek: mask}."""
    pairs = []
    for oi, o in enumerate(objects):
        if o.get("bbox2d") is None or o.get("class") not in OBJECT_CLASS_ID:
            continue
        for di, d in enumerate(dets):
            if d["cls"] != o["class"]:
                continue
            v = _iou(o["bbox2d"], d["bbox2d"])
            if v >= min_iou:
                pairs.append((v, oi, di))
    pairs.sort(key=lambda p: (-p[0], p[1], p[2]))              # IoU terbesar dulu; seri -> objek berindeks kecil
    used_o, used_d, out = set(), set(), {}
    for v, oi, di in pairs:
        if oi in used_o or di in used_d:
            continue
        used_o.add(oi); used_d.add(di)
        out[oi] = dets[di]["mask"]
    return out


# ---------------------------------------------------------------------------------------------------------------------
# I/O
# ---------------------------------------------------------------------------------------------------------------------
def _atomic_write_json(path, obj):
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(obj, fh, separators=(",", ":"))
    tmp.replace(path)


def _fit_depth(depth, shape):
    if depth.shape == shape:
        return depth
    yi = (np.arange(shape[0]) * depth.shape[0] / shape[0]).astype(int)
    xi = (np.arange(shape[1]) * depth.shape[1] / shape[1]).astype(int)
    return depth[np.ix_(yi, xi)]


def _load_frame(job):
    from PIL import Image
    rgb = np.asarray(Image.open(job["rgb"]).convert("RGB"))
    depth = _fit_depth(np.load(job["depth"]).astype(np.float32), rgb.shape[:2])
    seg = None
    if job["seg"] is not None and job["seg"].exists():
        seg = np.asarray(Image.open(job["seg"]))
        if seg.shape != rgb.shape[:2]:
            seg = None
    return rgb, depth, seg


def _scaled_K(K, calib_wh, img_hw):
    cw, ch = calib_wh
    if cw and ch and (cw, ch) != (img_hw[1], img_hw[0]):
        K = K.copy()
        K[0] *= img_hw[1] / cw
        K[1] *= img_hw[0] / ch
    return K


def _load_level_tf(out: Path):
    """Muat transformasi perataan bidang tanah dari fase5_payload/meta.json agar /bev/camcloud sebidang dgn /bev/frame."""
    mp = Path(out) / "fase5_payload" / "meta.json"
    if not mp.exists():
        return None
    try:
        lv = json.load(open(mp, encoding="utf-8")).get("level")
        if lv and "R" in lv and "z_offset" in lv:
            return (np.asarray(lv["R"], dtype=np.float64), float(lv["z_offset"]))
    except Exception:                                            # noqa: BLE001
        pass
    return None


def _apply_level(P, level_tf):
    if level_tf is None or len(P) == 0:
        return P
    R_lvl, z_off = level_tf
    return ((P.astype(np.float64) @ R_lvl.T) + np.array([0.0, 0.0, z_off])).astype(np.float32)


def _process(job, K0, calib_wh, Tcl, objects, dets, out_dir, rgb, depth, seg, seg_error=False, level_tf=None):
    K = _scaled_K(K0, calib_wh, depth.shape)
    masks = match_masks(objects, dets) if dets else {}
    res = build_cloud(rgb, depth, K, Tcl, seg=seg, objects=objects, masks=masks)
    P_out = _apply_level(res["P"], level_tf)
    rec = pack_record(job["idx"], job["t"], P_out, res["rgb"], res["cls"])
    _atomic_write_json(out_dir / f"{job['idx']:06d}.json", rec)
    inst = int(np.isin(res["cls"], (CLS_VEHICLE, CLS_PERSON)).sum())
    r_p99 = float(np.percentile(np.hypot(P_out[:, 0], P_out[:, 1]), 99)) if len(P_out) else None
    return dict(idx=job["idx"], n_raw=res["n_raw"], n=rec["n"], n_inst=inst, n_road=int((res["cls"] == CLS_ROAD).sum()),
                kb=len(rec["p"]) / 1000.0, r_p99=r_p99, seg_error=bool(seg_error), objects=res["objects"], had_seg=seg is not None)


# ---------------------------------------------------------------------------------------------------------------------
# Checkpoint
# ---------------------------------------------------------------------------------------------------------------------
def _road_dz(out, frames, d6b, level_tf=None):
    """Bandingkan bidang jalan kamera vs LiDAR di sektor 5-20 m depan (bidang z = a x + b y + c dicocokkan PER awan -> tahan kemiringan
    jalan & beda sebaran titik). Mengembalikan (median |selisih tinggi| di (12,5 ; 0) [m], jumlah frame, median sudut antar normal [derajat],
    median kemiringan bidang kamera thd horizontal frame LiDAR [derajat]); (None, 0, None, None) bila tak ada data."""
    f4 = Path(out) / "fase4_segmentasi" / "points"
    dzs, angs, tilts = [], [], []

    def sector(P):
        return (P[:, 0] > 5) & (P[:, 0] < 20) & (np.abs(P[:, 1]) < 4)

    def plane(P):
        A = np.c_[P[:, 0], P[:, 1], np.ones(len(P))]
        a, b, c0 = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
        n = np.array([-a, -b, 1.0]); n /= np.linalg.norm(n)
        return a * 12.5 + c0, n

    for f in frames[:: max(len(frames) // N_CAL_FRAMES, 1)]:
        p4, pj = f4 / f"{f:06d}.npy", d6b / f"{f:06d}.json"
        if not (p4.exists() and pj.exists()):
            continue
        try:
            L = np.load(p4)
            Pc, _, cc = unpack_record(json.load(open(pj, encoding="utf-8")))
        except Exception:                                        # noqa: BLE001  (berkas rusak dilaporkan oleh pemeriksaan skema, bukan di sini)
            continue
        L_xyz = _apply_level(L[:, :3], level_tf)
        lm = (L[:, 6] == CLS_ROAD) & sector(L_xyz)
        cm = (cc == CLS_ROAD) & sector(Pc)
        if lm.sum() >= 30 and cm.sum() >= 30:
            zc, nc = plane(Pc[cm]); zl, nl = plane(L_xyz[lm].astype(float))
            dzs.append(abs(float(zc - zl)))
            angs.append(float(np.degrees(np.arccos(np.clip(abs(nc @ nl), -1, 1)))))
            tilts.append(float(np.degrees(np.arccos(np.clip(nc[2], -1, 1)))))
    if not dzs:
        return None, 0, None, None
    return float(np.median(dzs)), len(dzs), float(np.median(angs)), float(np.median(tilts))


def run_checkpoints(out, frames_expected, stats, strict=False):
    chk = Checker("Fase 6b", report_path=Paths(out).checkpoints / "fase6b_report.json", strict=strict)
    d = Path(out) / "fase6b_camcloud"
    files = sorted(d.glob("??????.json"))
    chk.ok("satu file per frame ber-RGB+depth", len(files) == len(frames_expected), f"{len(files)} vs {len(frames_expected)}")
    bad_schema, bad_range, n_pts, kbs = [], [], [], []
    for p in files:
        try:
            r = json.load(open(p, encoding="utf-8"))
            if r.get("sv") != SCHEMA_VERSION or r.get("fmt") != FMT or int(p.stem) != r.get("i"):
                bad_schema.append(p.name); continue
            P, rgb, cls = unpack_record(r)
        except Exception:                                        # noqa: BLE001  (berkas rusak = skema tak valid)
            bad_schema.append(p.name); continue
        n_pts.append(len(P)); kbs.append(len(r["p"]) / 1000.0)
        if not np.isfinite(P).all() or (len(P) and (np.abs(P).max() > 320.0)) or not np.isin(cls, (0, 1, 4, 5)).all():
            bad_range.append(p.name)
    chk.ok("skema v1 valid di semua file", not bad_schema, f"{len(bad_schema)} rusak" + (f", mis. {bad_schema[:3]}" if bad_schema else ""))
    chk.ok("titik finite, |koordinat| < 320 m, kelas dalam {0,1,4,5}", not bad_range, f"{len(bad_range)} bermasalah")
    if n_pts:
        chk.info("titik per frame", f"rata-rata {np.mean(n_pts):.0f}, maks {np.max(n_pts)}")
        chk.ok(f"ukuran rata-rata <= {MAX_AVG_KB:.0f} KB", float(np.mean(kbs)) <= MAX_AVG_KB, f"{np.mean(kbs):.0f} KB (maks {np.max(kbs):.0f})", fatal=False)
    objs = [o for s in stats for o in s["objects"]]
    with_mask = [o for o in objs if o["mask"]]
    chk.info("objek Fase 3 diproses", f"{len(objs)} (bermask {len(with_mask)}, isi-box {len(objs) - len(with_mask)})")
    have = [o for o in objs if o["n_inst"] >= MIN_INST_PTS]
    if have:
        ib = float(np.mean([o["inbox"] for o in have])); ib30 = float(np.mean([o["inbox30"] for o in have]))
        op90 = float(np.median([o["out_p90"] for o in have]))
        chk.info("titik objek di dalam box Fase 3", f"{ib:.0%} (tol {INBOX_TOL_M:.1f} m), {ib30:.0%} (tol 0,3 m) dari {len(have)} objek")
        chk.ok(f"titik objek menempel box: median persentil-90 jarak keluar box <= {MAX_OUT_P90_M:.2f} m", op90 <= MAX_OUT_P90_M,
               f"{op90:.2f} m (median jarak keluar {float(np.median([o['out_med'] for o in have])):.2f} m)", fatal=False)
    near = [o for o in objs if 0 < o["dist"] <= OBJ_COVER_RANGE_M]
    if near:
        cover = float(np.mean([o["n_inst"] >= MIN_INST_PTS for o in near]))
        chk.ok(f"objek <= {OBJ_COVER_RANGE_M:.0f} m yang punya >= {MIN_INST_PTS} titik kamera >= {MIN_OBJ_COVER:.0%}", cover >= MIN_OBJ_COVER,
               f"{cover:.1%} dari {len(near)}", fatal=False)
    far = [o for o in objs if o["dist"] > OBJ_COVER_RANGE_M]
    if far:
        chk.info(f"objek > {OBJ_COVER_RANGE_M:.0f} m (di luar jangkauan depth efektif)", f"{len(far)} objek, {np.mean([o['n_inst'] >= MIN_INST_PTS for o in far]):.0%} punya titik kamera")
    rp = [s_["r_p99"] for s_ in stats if s_.get("r_p99") is not None]
    if rp:
        chk.info("jangkauan efektif cloud kamera (p99 jarak mendatar per frame)", f"median {np.median(rp):.1f} m, maks {np.max(rp):.1f} m (Z_MAX {Z_MAX_M:.0f} m)")
    nerr = sum(1 for s_ in stats if s_.get("seg_error"))
    if stats:
        chk.ok(f"kegagalan YOLO-seg per frame <= {MAX_SEG_ERR_FRAC:.0%} (frame gagal dipakai isi-box)", nerr / len(stats) <= MAX_SEG_ERR_FRAC,
               f"{nerr} dari {len(stats)} frame", fatal=False)
    dz, n_dz, ang, tilt = _road_dz(out, [s["idx"] for s in stats], d, level_tf=_load_level_tf(out))
    if dz is None:
        chk.info("offset tinggi jalan kamera vs LiDAR", "tak cukup titik jalan (Fase 4/6 belum ada atau sektor kosong)")
    else:
        chk.ok(f"offset tinggi jalan kamera vs LiDAR <= {MAX_ROAD_DZ_M:.2f} m", dz <= MAX_ROAD_DZ_M, f"median {dz:.3f} m dari {n_dz} frame", fatal=False)
        chk.ok(f"sudut bidang jalan kamera vs LiDAR <= {MAX_ROAD_ANGLE_DEG:.0f} derajat (cek pitch kalibrasi)", ang <= MAX_ROAD_ANGLE_DEG,
               f"median {ang:.2f} derajat", fatal=False)
        chk.info("kemiringan bidang jalan thd horizontal frame LiDAR", f"{tilt:.1f} derajat (bila besar: LiDAR terpasang miring / jalan menanjak; "
                 f"dashboard perlu meratakan bila ingin jalan datar)")
    chk.finish()


# ---------------------------------------------------------------------------------------------------------------------
# Run
# ---------------------------------------------------------------------------------------------------------------------
def run(out, force=False, strict=False, workers=None, max_frames=None, segment=None, use_mask=True, model=None):
    import faulthandler
    import pandas as pd
    try:                                                         # crash native (torch/CUDA/driver) tanpa traceback Python -> tinggalkan jejak di berkas
        _fh = open(Path(out) / "checkpoints" / "fase6b_faulthandler.log", "w") if (Path(out) / "checkpoints").is_dir() else None
        faulthandler.enable(file=_fh or None, all_threads=True)
    except Exception:                                            # noqa: BLE001
        pass
    t_all = time.time()
    out = Path(out)
    d = out / "fase6b_camcloud"
    marker = d / "fase6b_done.json"
    if marker.exists() and not force:
        print(f"[Fase 6b] sudah ada: {marker.name} -> dilewati (pakai --force untuk ulang)")
        return
    f3 = out / "fase3_deteksi"
    for need in (f3 / "fase3_done.json", out / "sync_table.csv", out / "calib" / "calib_config.json"):
        if not need.exists():
            raise SystemExit(f"Tidak ketemu: {need} (jalankan fase sebelumnya dulu)")
    Tcl, K0, cw, ch = load_calib(out / "calib" / "calib_config.json")
    sync = pd.read_csv(out / "sync_table.csv")
    jobs = {}
    for _, r in sync.iterrows():
        i = int(r["idx"])
        rgb = resolve_by_name(out, r.get("rgb_data"), "rgb")
        dep = resolve_by_name(out, r.get("depth_data"), "depth")
        if rgb is not None and dep is not None and rgb.exists() and dep.exists():
            t = r.get("lidar_t")
            jobs[i] = dict(idx=i, t=(None if t is None or (isinstance(t, float) and np.isnan(t)) else float(t)), rgb=rgb, depth=dep,
                           seg=out / "fase6_seg_cam" / f"{i:06d}.png")
    frames_all = sorted(int(p.stem) for p in (f3 / "objects").glob("??????.json"))
    if max_frames:
        frames_all = frames_all[:max_frames]
    frames = [f for f in frames_all if f in jobs]
    n_no_cam = len(frames_all) - len(frames)
    if force and d.exists():
        for p in d.glob("??????.json"):
            p.unlink()
    d.mkdir(parents=True, exist_ok=True)
    todo = [f for f in frames if not (d / f"{f:06d}.json").exists()]
    print(f"[Fase 6b] {len(frames_all)} frame Fase 3 | RGB+depth ada {len(frames)} | tanpa kamera {n_no_cam} | akan diproses {len(todo)}")
    if not (out / "fase6_seg_cam" / "fase6_done.json").exists():
        print("[Fase 6b] PERINGATAN: fase6_seg_cam belum ada -> tanpa titik kelas jalan")

    def objects_of(f):
        with open(f3 / "objects" / f"{f:06d}.json", encoding="utf-8") as fh:
            return json.load(fh).get("objects", [])

    level_tf = _load_level_tf(out)
    if level_tf is not None:
        print("[Fase 6b] ground leveling aktif (memakai transformasi dari fase5_payload/meta.json)")
    stats = {}
    n_seg_err = 0
    if todo:
        if use_mask and segment is None:
            segment = make_segmenter(model)
        n_io = workers or DEFAULT_IO_THREADS
        with ThreadPoolExecutor(max_workers=n_io) as io, Timer("Fase 6b camcloud"):
            ahead = deque()                                      # (job, objects, Future muat)
            pending = deque()                                    # Future hasil bangun+tulis (dibatasi)
            it = iter(todo)

            def feed():
                while len(ahead) < max(3, n_io):
                    f = next(it, None)
                    if f is None:
                        return
                    ahead.append((jobs[f], objects_of(f), io.submit(_load_frame, jobs[f])))
            feed()
            pbar = tqdm(total=len(todo), desc="Fase 6b")
            while ahead:
                job, objs, fut = ahead.popleft()
                feed()
                rgb, depth, seg = fut.result()
                dets, seg_err = [], False
                if segment is not None and any(o.get("bbox2d") is not None and o.get("class") in OBJECT_CLASS_ID for o in objs):
                    try:
                        dets = segment(job["rgb"], rgb.shape[:2])
                    except Exception:                            # noqa: BLE001  (mis. VRAM habis di satu frame): frame ini pakai isi-box, dicatat
                        seg_err = True
                        n_seg_err += 1
                        if n_seg_err <= 3:
                            import traceback
                            print(f"\n[Fase 6b] YOLO-seg gagal di frame {job['idx']} -> isi-box untuk frame ini:\n{traceback.format_exc()}", flush=True)
                pending.append(io.submit(_process, job, K0, (cw, ch), Tcl, objs, dets, d, rgb, depth, seg, seg_err, level_tf))
                while len(pending) > 2 * n_io:
                    s = pending.popleft().result(); stats[s["idx"]] = s; pbar.update(1)
            while pending:
                s = pending.popleft().result(); stats[s["idx"]] = s; pbar.update(1)
    # frame hasil resume: statistik objek tak tersedia (tidak mengubah checkpoint struktural)
    rows = [{k: v for k, v in s.items() if k != "objects"} for s in stats.values()]
    if rows:
        pd.DataFrame(rows).sort_values("idx").to_csv(d / "summary_frames.csv", index=False)
    orows = [dict(frame=s["idx"], **{k: v for k, v in o.items() if k != "i"}) for s in stats.values() for o in s["objects"]]
    if orows:
        pd.DataFrame(orows).sort_values(["frame", "dist"]).to_csv(d / "objects_stats.csv", index=False)
    all_stats = [stats[f] if f in stats else dict(idx=f, objects=[]) for f in frames]
    run_checkpoints(out, frames, all_stats, strict=strict)
    with open(marker, "w", encoding="utf-8") as fh:
        json.dump({"frames": len(frames), "no_camera": n_no_cam, "processed_now": len(todo), "seconds": round(time.time() - t_all, 1),
                   "mask": bool(use_mask), "model": (model or YOLO_MODEL_NAME) if use_mask else None, "fmt": FMT, "sv": SCHEMA_VERSION}, fh, indent=1)
    print(f"[Fase 6b] SELESAI dalam {time.time() - t_all:.0f} s -> {d}")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--strict", action="store_true")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--no-mask", action="store_true", help="tanpa YOLO-seg: titik objek = isi box 3D saja (tanpa GPU)")
    ap.add_argument("--model", default=None)
    a = ap.parse_args()
    run(a.out, force=a.force, strict=a.strict, workers=a.workers, max_frames=a.max_frames, use_mask=not a.no_mask, model=a.model)
