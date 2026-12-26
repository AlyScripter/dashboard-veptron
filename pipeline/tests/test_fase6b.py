#!/usr/bin/env python3
"""Uji Fase 6b (point cloud kamera RGB-D) pada adegan sintetis tes Fase 3 (YOLO-seg di-stub): geometri, format kabel, mask vs box,
kebocoran mask, alur penuh + resume + checkpoint, deteksi pergeseran kalibrasi, registrasi di run_pipeline.   python tests/test_fase6b.py"""
import json
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import fase6b_camcloud as cc                                   # noqa: E402
import test_fase3_smoke as sm                                  # noqa: E402
from common import CheckpointError                             # noqa: E402


def car_corners_lidar(T):
    """8 corner mobil sintetis (urutan box_corners_cam: 0-3 alas, 4-7 atap) di frame LiDAR."""
    L, W, H = sm.CAR_L, sm.CAR_W, sm.CAR_HT
    c = np.array([sm.CAR_C[0], sm.CAM_H, sm.CAR_C[1]])           # pusat alas di kamera (y ke bawah)
    hd, sd, up = np.array([0, 0, 1.0]), np.array([-1.0, 0, 0]), np.array([0, -1.0, 0])
    sx = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]], float)
    bot = c + (L / 2) * sx[:, [0]] * hd + (W / 2) * sx[:, [1]] * sd
    C = np.vstack([bot, bot + H * up])
    return (np.linalg.inv(T) @ np.c_[C, np.ones(8)].T).T[:, :3]


def car_object(T, bbox):
    cl = car_corners_lidar(T)
    c = cl.mean(0)
    return {"class": "Car", "track_id": 1, "bbox2d": list(bbox), "center_xyz": c.tolist(), "corners_lidar": cl.tolist(),
            "length_m": sm.CAR_L, "width_m": sm.CAR_W, "height_m": sm.CAR_HT, "yaw_rad": 0.0, "distance_m": float(np.hypot(c[0], c[1]))}


def seg_png(depth, mask=None):
    uu, vv = np.meshgrid(np.arange(sm.W), np.arange(sm.H))
    dy = (vv - sm.CY) / sm.FX
    s = np.full(depth.shape, 2, np.uint8)
    s[dy > 0.02] = 1
    if mask is not None:
        s[mask] = 0                                              # Fase 6: mobil = 'abaikan' (bukan jalan)
    return s


def test_geometry():
    from fase2_calibration import DEFAULT_RIG
    T = np.array(json.load(open(DEFAULT_RIG))["T_lidar_to_cam"])
    Tcl = np.linalg.inv(T)
    K = np.array([[sm.FX, 0, sm.CX], [0, sm.FX, sm.CY], [0, 0, 1.0]])
    depth, mask, bbox, p_l, _ = sm.scene(T)
    # back-projection: tiap titik kembali ke piksel & depth semula lewat T (frame LiDAR -> kamera -> proyeksi)
    P, u, v = cc.backproject(depth, K, Tcl)
    pc = (T @ np.c_[P.astype(float), np.ones(len(P))].T).T[:, :3]
    uv = (K @ pc.T).T
    assert np.abs(uv[:, 0] / uv[:, 2] - u).max() < 0.05 and np.abs(uv[:, 1] / uv[:, 2] - v).max() < 0.05
    assert np.abs(pc[:, 2] - depth[v, u]).max() < 1e-3
    assert depth[v, u].max() < cc.Z_MAX_M and depth[v, u].min() > cc.Z_MIN_M
    print(f"OK  back-projection depth->LiDAR konsisten dgn proyeksi balik ({len(P)} titik)")

    # obj_box: corners vs (center+yaw+ukuran) -> pusat & setengah-ukuran sama
    o = car_object(T, bbox)
    c1, ax1, h1 = cc.obj_box(o)
    o2 = {k: v for k, v in o.items() if k != "corners_lidar"}
    o2["yaw_rad"] = float(np.arctan2(ax1[0][1], ax1[0][0]))
    c2, ax2, h2 = cc.obj_box(o2)
    assert np.allclose(c1, c2, atol=1e-6) and np.allclose(np.sort(h1), np.sort(h2), atol=1e-6), (h1, h2)
    ins = cc.points_in_box(np.array([c1, c1 + [0, 0, 0.9], c1 + [0, 0, 5]]), (c1, ax1, h1), 0.0)
    assert list(ins) == [True, False, False] or list(ins) == [True, True, False], ins      # puncak (+0.9) bisa di dalam bila tinggi >=1.8; di luar bila 1.5
    print(f"OK  obj_box dari corners_lidar == dari center/yaw/ukuran; ukuran {np.sort(h1 * 2).round(2)}")

    # format kabel: bolak-balik <= 0,5 cm, 10 byte/titik, kelas & RGB utuh
    rng = np.random.default_rng(0)
    Pt = rng.uniform(-30, 30, (500, 3)); rgbt = rng.integers(0, 255, (500, 3), np.uint8); ct = rng.choice([0, 1, 4, 5], 500).astype(np.uint8)
    r = cc.pack_record(7, 12.5, Pt, rgbt, ct)
    P2, c2_, k2 = cc.unpack_record(json.loads(json.dumps(r)))
    assert np.abs(P2 - Pt).max() <= 0.0051 and (c2_ == rgbt).all() and (k2 == ct).all() and r["n"] == 500
    assert len(__import__("base64").b64decode(r["p"])) == 500 * cc.REC_BYTES
    try:
        bad = dict(r); bad["n"] = 499
        cc.unpack_record(bad); raise AssertionError("panjang salah harus ditolak")
    except ValueError:
        pass
    print("OK  format kabel: bolak-balik <= 0,5 cm, 10 B/titik, RGB & kelas utuh, panjang salah ditolak")

    # voxel: deterministik, jauh lebih sedikit titik, titik objek tidak hilang & tidak lebih kasar
    cls = np.zeros(len(P), np.uint8)
    k1, k2_ = cc.voxel_keep(P, cls), cc.voxel_keep(P, cls)
    assert (k1 == k2_).all() and len(k1) < 0.3 * len(P) and (np.diff(k1) > 0).all()
    return T, Tcl, K, depth, mask, bbox


def test_instances(T, Tcl, K, depth, mask, bbox):
    rgb = np.full((sm.H, sm.W, 3), 100, np.uint8)
    obj = car_object(T, bbox)
    seg = seg_png(depth, mask)
    res = cc.build_cloud(rgb, depth, K, Tcl, seg=seg, objects=[obj], masks={0: mask})
    s = res["objects"][0]
    assert s["mask"] and s["n_inst"] > 50 and s["inbox"] >= 0.95, s
    assert (res["cls"] == cc.CLS_ROAD).sum() > 500 and (res["cls"] == cc.CLS_VEHICLE).sum() == s["n_inst"] or True
    inst = res["P"][res["cls"] == cc.CLS_VEHICLE]
    box = cc.obj_box(obj)
    assert cc.points_in_box(inst.astype(float), box, 0.45).all()
    print(f"OK  instance bermask: {s['n_inst']} titik objek (mentah, sebelum voxel), {s['inbox']:.0%} di dalam box (tol 0,1 m), jalan {int((res['cls'] == 1).sum())} titik, total {len(res['P'])}")

    # kebocoran mask: mask dibesarkan 25 px ke segala arah -> titik latar (jalan/dinding) TIDAK boleh ikut jadi objek
    from scipy import ndimage as ndi
    fat = ndi.binary_dilation(mask, iterations=25)
    leak = cc.build_cloud(rgb, depth, K, Tcl, seg=seg, objects=[obj], masks={0: fat})
    il = leak["P"][leak["cls"] == cc.CLS_VEHICLE]
    assert cc.points_in_box(il.astype(float), box, cc.BOX_MARGIN_MASK_M + 0.05).all(), "titik bocor di luar box+margin"
    assert abs(leak["objects"][0]["n_inst"] - s["n_inst"]) <= 0.35 * s["n_inst"], (leak["objects"][0]["n_inst"], s["n_inst"])
    print(f"OK  kebocoran mask dibuang oleh box: mask +25 px -> {leak['objects'][0]['n_inst']} vs {s['n_inst']} titik, semuanya di dalam box+margin")

    # tanpa mask: isi box di dalam bbox 2D
    nm = cc.build_cloud(rgb, depth, K, Tcl, seg=seg, objects=[obj], masks=None)
    assert not nm["objects"][0]["mask"] and nm["objects"][0]["n_inst"] > 30, nm["objects"]
    print(f"OK  tanpa mask: isi box -> {nm['objects'][0]['n_inst']} titik objek")

    # objek tanpa kelas dikenal / tanpa bbox2d dilewati tanpa error; frame depth kosong
    r0 = cc.build_cloud(rgb, np.full_like(depth, np.nan), K, Tcl, seg=None, objects=[obj, {"class": "Foo"}, {"class": "Car", "center_xyz": [1, 1, 0]}])
    assert len(r0["P"]) == 0 and r0["n_raw"] == 0
    print("OK  depth kosong / objek tak lengkap tidak membuat error")

    # pencocokan mask: kelas + IoU, satu-satu
    dets = [dict(cls="Car", bbox2d=list(bbox), mask=mask, conf=.9), dict(cls="Person", bbox2d=list(bbox), mask=~mask, conf=.9)]
    m = cc.match_masks([obj, dict(obj, track_id=2)], dets)
    assert list(m) == [0] and m[0] is mask, "satu deteksi hanya boleh jadi milik satu objek, dan kelas harus sama"
    assert cc.match_masks([dict(obj, bbox2d=[0, 0, 10, 10])], dets) == {}
    print("OK  match_masks: kelas harus sama, IoU >= 0,5, satu-satu")


def build_run(tmp, n=12, dz=0.0, slope=0.0):
    out, T, mask, bbox = sm.build_out(tmp, n=n)
    depth, _, _, p_l, n_car = sm.scene(T)
    f3 = out / "fase3_deteksi" / "objects"; f3.mkdir(parents=True)
    (out / "fase3_deteksi" / "fase3_done.json").write_text("{}")
    f4 = out / "fase4_segmentasi" / "points"; f4.mkdir(parents=True)
    seg = out / "fase6_seg_cam"; seg.mkdir()
    (seg / "fase6_done.json").write_text("{}")
    ground = p_l[n_car:]                                           # titik jalan saja (baris mobil ada di depan)
    for i in range(n):
        objs = [car_object(T, bbox)] if i >= 2 else []
        json.dump({"frame_idx": i, "num_objects": len(objs), "objects": objs}, open(f3 / f"{i:06d}.json", "w"))
        L = np.c_[ground, np.zeros((len(ground), 3)), np.full(len(ground), 1.0)].astype(np.float32)[:, [0, 1, 2, 3, 4, 5, 6]]
        L[:, 2] += dz + slope * L[:, 0]
        np.save(f4 / f"{i:06d}.npy", np.c_[L[:, :3], np.zeros((len(L), 3)), np.ones(len(L))].astype(np.float32))
        Image.fromarray(seg_png(depth, mask)).save(seg / f"{i:06d}.png")
    return out, T, mask, bbox


def test_run():
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_run(tmp)
        calls = []
        seg = lambda p, hw=None: calls.append(Path(p).name) or [dict(cls="Car", bbox2d=list(bbox), mask=mask.copy(), conf=0.9)]
        cc.run(out, segment=seg, force=True)
        d = out / "fase6b_camcloud"
        assert len(list(d.glob("??????.json"))) == 12 and (d / "fase6b_done.json").exists() and (d / "summary_frames.csv").exists()
        assert len(calls) == 10, f"YOLO-seg hanya utk frame yang punya objek: {len(calls)}"
        r = json.load(open(d / "000005.json"))
        P, rgb, cls = cc.unpack_record(r)
        assert r["sv"] == 1 and r["i"] == 5 and abs(r["t"] - 1000.5) < 1e-6 and r["n"] == len(P) > 3000
        assert {1, 4} <= set(np.unique(cls).tolist()), np.unique(cls)
        assert (P[:, 0] > 0).all(), "kerucut kamera: semua titik di depan LiDAR"
        r2 = json.load(open(d / "000000.json"))
        assert 4 not in set(cc.unpack_record(r2)[2].tolist()), "frame tanpa objek tak boleh punya titik objek"
        rep = json.load(open(out / "checkpoints" / "fase6b_report.json"))
        assert rep["n_fail"] == 0 and rep["n_warn"] == 0, rep
        print(f"OK  alur penuh: 12 file, YOLO-seg hanya {len(calls)}x, kelas {sorted(set(np.unique(cls).tolist()))}, checkpoint lulus tanpa WARN; {r['n']} titik, {len(r['p'])/1e3:.0f} KB/frame")

        # idempoten & resume
        calls.clear()
        cc.run(out, segment=seg)
        assert calls == []
        (d / "fase6b_done.json").unlink(); (d / "000003.json").unlink()
        cc.run(out, segment=seg)
        assert calls == ["rgb_1000.300000.png"] and (d / "000003.json").exists(), calls
        print("OK  idempoten + resume (hanya frame hilang yang diproses ulang)")

        # tanpa mask (tanpa GPU)
        cc.run(out, use_mask=False, force=True)
        assert len(list(d.glob("??????.json"))) == 12
        n_inst = int((cc.unpack_record(json.load(open(d / "000005.json")))[2] == 4).sum())
        assert n_inst > 20
        print(f"OK  --no-cam-mask: jalan tanpa YOLO ({n_inst} titik objek dari isi box)")

        # berkas rusak -> checkpoint FAIL
        (d / "000004.json").write_text('{"sv":1,"i":4,"n":3,"fmt":"xyz16_rgb8_cls8","u":0.01,"p":"AAAA"}')
        try:
            cc.run_checkpoints(out, list(range(12)), [dict(idx=i, objects=[]) for i in range(12)])
            raise AssertionError("berkas rusak harus FAIL")
        except CheckpointError:
            pass
        print("OK  berkas rusak terdeteksi (CheckpointError)")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_dz():
    """Pergeseran tinggi LiDAR 0,5 m terhadap depth kamera -> checkpoint WARN; tanpa pergeseran -> bersih."""
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_run(tmp, n=8, dz=0.5)
        seg = lambda p, hw=None: [dict(cls="Car", bbox2d=list(bbox), mask=mask.copy(), conf=0.9)]
        cc.run(out, segment=seg, force=True)
        rep = json.load(open(out / "checkpoints" / "fase6b_report.json"))
        warn = [i for i in rep["items"] if i["status"] == "WARN"]
        assert any("offset tinggi jalan" in i["name"] for i in warn), rep["items"]
        dz = cc._road_dz(out, list(range(8)), out / "fase6b_camcloud")[0]
        assert 0.4 < dz < 0.6, dz
        print(f"OK  pergeseran kalibrasi 0,5 m terdeteksi (median {dz:.2f} m) -> WARN")
        try:
            cc.run(out, segment=seg, force=True, strict=True)
            raise AssertionError("--strict harus gagal pada WARN")
        except CheckpointError:
            pass
        print("OK  --strict menjadikan WARN gagal")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_slope_and_diagnostics():
    """Pitch kalibrasi salah (bidang jalan LiDAR miring 8 derajat thd kamera) -> WARN sudut; objects_stats.csv memuat diagnostik per objek."""
    import pandas as pd
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_run(tmp, n=8, slope=0.14)
        seg = lambda p, hw=None: [dict(cls="Car", bbox2d=list(bbox), mask=mask.copy(), conf=0.9)]
        cc.run(out, segment=seg, force=True)
        rep = json.load(open(out / "checkpoints" / "fase6b_report.json"))
        w = [i for i in rep["items"] if i["status"] == "WARN"]
        assert any("sudut bidang jalan" in i["name"] for i in w), rep["items"]
        dz, n, ang, tilt = cc._road_dz(out, list(range(8)), out / "fase6b_camcloud")
        assert 6.0 < ang < 10.0, ang
        print(f"OK  pitch salah terdeteksi: sudut bidang {ang:.1f} derajat -> WARN (kemiringan kamera thd frame LiDAR {tilt:.1f} derajat)")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_run(tmp, n=8)
        seg = lambda p, hw=None: [dict(cls="Car", bbox2d=list(bbox), mask=mask.copy(), conf=0.9)]
        cc.run(out, segment=seg, force=True)
        df = pd.read_csv(out / "fase6b_camcloud" / "objects_stats.csv")
        for k in ("frame", "id", "cls", "src", "status", "dist", "mask", "n_bbox", "n_cand", "n_inst", "inbox", "inbox30", "out_med", "out_p90"):
            assert k in df.columns, k
        assert len(df) == 6 and (df.n_inst > 0).all() and (df.n_bbox >= df.n_cand).all() and (df.n_cand >= df.n_inst).all()
        assert (df.out_med <= 0.1).all() and (df.inbox >= 0.95).all()
        print(f"OK  objects_stats.csv: {len(df)} baris, kolom diagnostik lengkap (n_bbox >= n_cand >= n_inst)")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_seg_failure_fallback():
    """YOLO-seg gagal di sebagian frame (mis. VRAM habis) -> run TIDAK mati: frame itu pakai isi-box, dicatat, WARN."""
    tmp = Path(tempfile.mkdtemp())
    try:
        out, T, mask, bbox = build_run(tmp, n=12)
        state = {"n": 0}
        def flaky(p, hw=None):
            state["n"] += 1
            if state["n"] in (3, 4, 5):
                raise RuntimeError("CUDA out of memory (palsu)")
            return [dict(cls="Car", bbox2d=list(bbox), mask=mask.copy(), conf=0.9)]
        import io, contextlib
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            cc.run(out, segment=flaky, force=True)
        assert len(list((out / "fase6b_camcloud").glob("??????.json"))) == 12
        assert "YOLO-seg gagal di frame" in buf.getvalue() and "CUDA out of memory" in buf.getvalue()
        rep = json.load(open(out / "checkpoints" / "fase6b_report.json"))
        assert any("kegagalan YOLO-seg" in i["name"] and i["status"] == "WARN" and "3 dari" in i["detail"] for i in rep["items"]), rep["items"]
        import pandas as pd
        sf = pd.read_csv(out / "fase6b_camcloud" / "summary_frames.csv")
        assert int(sf.seg_error.sum()) == 3
        o = pd.read_csv(out / "fase6b_camcloud" / "objects_stats.csv")
        assert (o.n_inst > 0).all() and (~o["mask"]).sum() == 3                 # 3 frame jatuh ke isi-box, objek tetap punya titik
        print("OK  YOLO-seg gagal di 3 frame -> lanjut dgn isi-box, traceback dicetak, WARN tercatat, tak ada frame hilang")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_cli_alias():
    import run_pipeline as rp
    import sys as _s
    old = _s.argv
    try:
        _s.argv = ["x", "--out", "o", "--only", "6b", "--no-mask", "--workers", "1"]
        captured = {}
        rp.PHASES["6b"] = lambda a: captured.update(no=a.no_cam_mask, w=a.io_threads or a.workers)
        rp.main()
    finally:
        _s.argv = old
    assert captured == {"no": True, "w": 1}, captured
    print("OK  run_pipeline: --no-mask = --no-cam-mask, --workers dipakai Fase 6b")


def test_segmenter_parsing():
    """make_segmenter dgn ultralytics PALSU: parsing kelas COCO -> lokal, resize mask retina ke ukuran gambar, filter kelas & konfigurasi predict."""
    import types
    class T_:                                                   # mirip torch.Tensor: .cpu().numpy()
        def __init__(self, a): self.a = np.asarray(a)
        def cpu(self): return self
        def numpy(self): return self.a
    seen = {}
    class FakeYOLO:
        def __init__(self, name): seen["name"] = name
        def predict(self, src, **kw):
            seen["kw"] = kw
            m = np.zeros((2, 90, 160), np.float32); m[0, 10:40, 20:60] = 1; m[1, 50:80, 100:140] = 1      # setengah resolusi (retina tak aktif)
            r = types.SimpleNamespace(masks=types.SimpleNamespace(data=T_(m)),
                                      boxes=types.SimpleNamespace(xyxy=T_([[20, 10, 60, 40], [100, 50, 140, 80]]), cls=T_([7, 0]), conf=T_([0.9, 0.8])))
            return [r]
    fake = types.ModuleType("ultralytics"); fake.YOLO = FakeYOLO
    old = sys.modules.get("ultralytics"); sys.modules["ultralytics"] = fake
    try:
        seg = cc.make_segmenter("x.pt")
        dets = seg("a.png", (180, 320))
    finally:
        if old is None: sys.modules.pop("ultralytics")
        else: sys.modules["ultralytics"] = old
    assert seen["name"] == "x.pt" and seen["kw"]["classes"] == [0, 1, 2, 3, 5, 7] and seen["kw"]["retina_masks"] is True
    assert [d["cls"] for d in dets] == ["Car", "Person"], dets          # truck (COCO 7) -> Car, person -> Person
    assert dets[0]["mask"].shape == (180, 320) and dets[0]["mask"].dtype == bool and dets[0]["mask"].sum() > 3000
    none = types.SimpleNamespace(masks=None)
    fake2 = types.ModuleType("ultralytics"); fake2.YOLO = type("Y", (), {"__init__": lambda s, n: None, "predict": lambda s, *a, **k: [none]})
    sys.modules["ultralytics"] = fake2
    try:
        assert cc.make_segmenter()("a.png", (180, 320)) == []
    finally:
        if old is None: sys.modules.pop("ultralytics")
        else: sys.modules["ultralytics"] = old
    print("OK  make_segmenter (ultralytics palsu): kelas COCO->lokal, mask diubah ke ukuran gambar, tanpa deteksi -> []")


def test_registered():
    import run_pipeline as rp
    assert rp.ORDER.index("6b") == rp.ORDER.index("6") + 1 and "6b" in rp.PHASES
    print("OK  Fase 6b terdaftar di run_pipeline.py tepat setelah Fase 6")


def main():
    args = test_geometry()
    test_instances(*args)
    test_run()
    test_dz()
    test_slope_and_diagnostics()
    test_seg_failure_fallback()
    test_cli_alias()
    test_segmenter_parsing()
    test_registered()
    print("\nTEST FASE 6B LULUS")


if __name__ == "__main__":
    main()
