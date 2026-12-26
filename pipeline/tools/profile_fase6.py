#!/usr/bin/env python3
"""Cari tahu KENAPA Fase 6 lambat. Mengukur per tahap pada 16 frame: baca PNG, resize, GPU fp32, GPU fp16, interpolate+argmax.
   python tools/profile_fase6.py --out .        (kirim seluruh keluarannya)"""
import argparse, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import pandas as pd
from common import resolve_by_name

ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--n", type=int, default=16)
a = ap.parse_args(); out = Path(a.out)
import torch
from PIL import Image
from transformers import SegformerForSemanticSegmentation
print("torch", torch.__version__, "| cuda", torch.cuda.is_available(), "| GPU:", torch.cuda.get_device_name(0) if torch.cuda.is_available() else "-")
if torch.cuda.is_available():
    p = torch.cuda.get_device_properties(0); print(f"VRAM {p.total_memory/2**30:.1f} GB | capability {p.major}.{p.minor}")
sync = pd.read_csv(out / "sync_table.csv")
paths = [resolve_by_name(out, p, "rgb") for p in sync["rgb_data"].dropna()[:a.n]]
t = time.time(); imgs = [np.asarray(Image.open(p).convert("RGB")) for p in paths]; print(f"baca {len(imgs)} gambar {imgs[0].shape}: {time.time()-t:.2f} s")
t = time.time(); W = 1024; H = imgs[0].shape[0]; Wo = imgs[0].shape[1]; h_r = int(round(W*H/Wo/32))*32
b = np.stack([np.asarray(Image.fromarray(i).resize((W, h_r), Image.BILINEAR)) for i in imgs]); print(f"resize ke {W}x{h_r}: {time.time()-t:.2f} s")
def sync_(): torch.cuda.synchronize() if torch.cuda.is_available() else None
dev = "cuda" if torch.cuda.is_available() else "cpu"
m = SegformerForSemanticSegmentation.from_pretrained("nvidia/segformer-b2-finetuned-cityscapes-1024-1024").to(dev).eval()
x = torch.from_numpy(b[:8]).to(dev).permute(0, 3, 1, 2).float().div(255)
for name, half in (("fp32", False), ("fp16", True)):
    mm = m.half() if half else m.float(); xx = x.half() if half else x.float()
    with torch.no_grad():
        mm(pixel_values=xx); sync_(); t = time.time()
        for _ in range(3): lg = mm(pixel_values=xx).logits
        sync_(); dt = (time.time()-t)/3
    print(f"model batch 8 {name}: {dt:.2f} s/batch | finite={bool(torch.isfinite(lg).all())}")
m.float()
with torch.no_grad():
    lg = m(pixel_values=x).logits.float(); sync_(); t = time.time()
    f = torch.nn.functional.interpolate(lg, size=(H, Wo), mode="bilinear", align_corners=False).argmax(1).cpu(); print(f"interpolate+argmax+cpu: {time.time()-t:.2f} s")
