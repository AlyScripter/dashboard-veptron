#!/usr/bin/env python3
"""Uji Fase 6 dengan prediktor stub (tanpa torch): alur, resume, checkpoint, LUT kelas.   python tests/test_fase6.py"""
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
import fase6_road_camera as f6                      # noqa: E402
from common import CheckpointError                  # noqa: E402

H, W = 90, 160


def build(tmp, n=12, no_rgb=(5,)):
    out = tmp / "out"
    (out / "rgb").mkdir(parents=True)
    (out / "fase4_segmentasi" / "points").mkdir(parents=True)
    (out / "fase4_segmentasi" / "fase4_done.json").write_text("{}")
    rows = []
    for i in range(n):
        np.save(out / "fase4_segmentasi" / "points" / f"{i:06d}.npy", np.zeros((1, 7), np.float32))
        p = out / "rgb" / f"rgb_{i}.png"
        if i not in no_rgb:
            Image.fromarray(np.full((H, W, 3), i * 10, np.uint8)).save(p)
        rows.append({"idx": i, "rgb_data": f"D:\\x\\rgb\\rgb_{i}.png"})
    pd.DataFrame(rows).to_csv(out / "sync_table.csv", index=False)
    return out


def stub(images):
    res = []
    for im in images:
        c = np.zeros((H, W), np.uint8)
        c[H // 2:] = 1                              # separuh bawah = jalan
        c[:H // 4] = 2
        res.append(c)
    return res


CITY = ["road", "sidewalk", "building", "wall", "fence", "pole", "traffic light", "traffic sign", "vegetation", "terrain",
        "sky", "person", "rider", "car", "truck", "bus", "train", "motorcycle", "bicycle"]


def test_prefetch():
    """Prefetch terbatas: urutan terjaga & chunk yang menunggu di RAM <= depth (dulu pool.map memuat SEMUA)."""
    from concurrent.futures import ThreadPoolExecutor
    state = {"loaded": 0, "consumed": 0, "max_ahead": 0}

    def loader(ch):
        state["loaded"] += 1
        return [x * 2 for x in ch]
    chunks = [[i, i + 1] for i in range(0, 80, 2)]
    with ThreadPoolExecutor(4) as io:
        got = []
        for ch, res in f6.iter_prefetch(io, chunks, loader, depth=3):
            state["consumed"] += 1
            state["max_ahead"] = max(state["max_ahead"], state["loaded"] - state["consumed"])
            assert res == [x * 2 for x in ch]
            got.append(ch)
    assert got == chunks, "urutan harus terjaga"
    assert state["max_ahead"] <= 3, state                      # bukan 40 (seluruh chunk)
    print(f"OK  prefetch terbatas (maks {state['max_ahead']} chunk di depan dari {len(chunks)})")


def test_tuner():
    """make_predictor + tune dengan SegFormer kecil bobot-acak di CPU: referensi fp32, validasi kesamaan, penolakan, kontrak keluaran."""
    import torch
    from transformers import SegformerConfig, SegformerForSemanticSegmentation
    torch.manual_seed(0)
    cfg = SegformerConfig(num_encoder_blocks=4, depths=[1, 1, 1, 1], hidden_sizes=[8, 16, 32, 64], num_attention_heads=[1, 2, 4, 8],
                          sr_ratios=[8, 4, 2, 1], decoder_hidden_size=32, num_labels=19, id2label=dict(enumerate(CITY)))
    model = SegformerForSemanticSegmentation(cfg)
    pred = f6.make_predictor(model=model, width=128, device="cpu")
    rng = np.random.default_rng(1)
    imgs = [rng.integers(0, 255, (60, 100, 3), dtype=np.uint8) for _ in range(3)]
    ref = pred(imgs)
    assert len(ref) == 3 and ref[0].shape == (60, 100) and ref[0].dtype == np.uint8 and set(np.unique(ref[0])) <= {0, 1, 2}
    # prep di thread pemuat lalu predict hasilnya sama dengan gambar mentah
    again = pred([pred.prep(im) for im in imgs])
    assert all((a == b).all() for a, b in zip(ref, again)), "prep + predict harus identik dengan predict mentah"
    # tune: mode non-fp32 ikut diuji; kriteria mustahil -> HARUS tetap fp32 murni
    rep = pred.tune(imgs, modes=["amp", "half"], min_agree=1.01)
    assert rep["mode"] == "fp32" and pred.mode == "fp32", rep
    assert [c["mode"] for c in rep["candidates"]] == ["fp32", "amp", "half"]
    assert all(not c["ok"] for c in rep["candidates"] if c["mode"] != "fp32"), "kriteria mustahil harus menolak semua"
    # kriteria longgar + syarat percepatan 0: yang layak boleh dipilih, tetapi keluarannya tetap kontrak 0/1/2 & dekat referensi
    rep2 = pred.tune(imgs, modes=["amp", "half"], min_agree=0.0, min_iou=0.0, min_gain=-10.0)
    out2 = pred(imgs)
    assert out2[0].shape == ref[0].shape and set(np.unique(out2[0])) <= {0, 1, 2}
    assert rep2["mode"] in ("fp32", "amp", "half") and pred.suggested_batch == 1       # CPU: batch 1
    import json
    json.dumps(rep2)                                                                   # laporan harus serializable (masuk fase6_done.json)
    t_pred, n_pred = pred.stats()
    assert n_pred > 0 and t_pred > 0
    print(f"OK  pengatur otomatis (CPU, model kecil): referensi {rep['candidates'][0]['sec_per_frame']:.3f} s/frame; "
          f"mode longgar -> {rep2['mode']}; mustahil -> fp32 murni")


def main():
    test_prefetch()
    test_tuner()
    lut = f6.build_lut({0: "road", 1: "sidewalk", 2: "car", 3: "Vegetation", 4: "sky"})
    assert list(lut) == [1, 2, 0, 2, 0], lut
    try:
        f6.build_lut({0: "car"})
        raise AssertionError("harus gagal tanpa kelas road")
    except ValueError:
        pass
    tmp = Path(tempfile.mkdtemp())
    try:
        out = build(tmp)
        f6.run(out, predict=stub, batch=4, force=True)
        d = out / "fase6_seg_cam"
        assert len(list(d.glob("??????.png"))) == 11 and not (d / "000005.png").exists()
        c = np.asarray(Image.open(d / "000003.png"))
        assert c.shape == (H, W) and set(np.unique(c)) == {0, 1, 2}
        assert json.load(open(d / "fase6_done.json"))["no_rgb"] == 1
        # resume: hapus 1 file + marker -> hanya itu yang diproses ulang
        (d / "fase6_done.json").unlink()
        (d / "000002.png").unlink()
        calls = []
        f6.run(out, predict=lambda ims: calls.append(len(ims)) or stub(ims), batch=4)
        assert calls == [1] and (d / "000002.png").exists(), calls
        # idempoten
        f6.run(out, predict=None)
        # degenerat: semua piksel 'jalan' (kasus NaN fp16) harus GAGAL
        (d / "fase6_done.json").unlink(missing_ok=True)
        try:
            f6.run(out, predict=lambda ims: [np.ones((H, W), np.uint8) for _ in ims], force=True)
            raise AssertionError("semua-jalan harus CheckpointError")
        except CheckpointError:
            pass
        # checkpoint gagal: prediktor yang selalu 0
        (d / "fase6_done.json").unlink(missing_ok=True)
        try:
            f6.run(out, predict=lambda ims: [np.zeros((H, W), np.uint8) for _ in ims], force=True)
            raise AssertionError("harus CheckpointError")
        except CheckpointError:
            pass
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\nTEST FASE 6 LULUS")


if __name__ == "__main__":
    main()
