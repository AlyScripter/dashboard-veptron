#!/usr/bin/env python3
"""Generator: menyusun fase3_detection.py dari sel-sel notebook fase3_deteksi_objek_baru_final_v29.ipynb.
Logika algoritma diambil VERBATIM dari notebook (tanpa ditulis ulang); yang dibuang hanya sel uji/diagnostik/plot/viewer
dan baris eksekusi tingkat-atas. Jalankan: python tools/build_fase3_module.py <notebook.ipynb> <fase3_detection.py>"""
import ast
import json
import os
import sys

nb_path, out_path = sys.argv[1], sys.argv[2]
cells = [''.join(c['source']) for c in json.load(open(nb_path, encoding='utf-8'))['cells']]
C = lambda i: cells[i]

# (sel, set nomor-baris tingkat-atas yang DIBUANG)  -- lihat daftar eksekusi tingkat-atas hasil analisis AST
PLAN = [
    (3,  "loader & kalibrasi (tanpa eksekusi)", {43, 44, 45, 46, 48, 49, 55}),
    (4,  "kelas & warna", set()),
    (5,  "YOLO-seg + ByteTrack", {7}),
    (7,  "Bagian 4: deteksi, bidang tanah, lift 3D, fusi LiDAR (Fase 4 revisi 23 + saklar Fase 3)", set()),
    (8,  "level_heights", set()),
    (16, "geometri kotak 3D (tanpa plot)", None),            # hanya fungsi tanpa matplotlib; disaring di bawah
    (17, "state tracker & proses 1 frame", {1}),
    (20, "8a-0 penyambungan track", {153}),
    (21, "8a-1 konfirmasi track", {177}),
    (22, "8a-2 helper yaw (voting legacy dimatikan)", {596}),
    (24, "8a-1b yaw dari permukaan mask+depth", {20, 326}),
    (26, "8a-2b kunci yaw per-track", {633}),
    (28, "8a-3 konsistensi ukuran & jarak", {154}),
    (29, "8b isi celah temporal", {186}),
    (31, "8c object_point_idx + cek dinding", {31, 34, 35, 37, 38, 84}),
    (34, "8d arah hadap", {19, 100}),
]
DRAW_FUNCS = {"draw_box_wireframe", "draw_detections_overlay", "show_bev_cropped"}


def segments(src, drop_lines):
    tree = ast.parse(src)
    lines = src.splitlines()
    out, prev_end = [], 0
    for n in tree.body:
        start = (n.decorator_list[0].lineno if getattr(n, "decorator_list", None) else n.lineno)
        seg = "\n".join(lines[prev_end:n.end_lineno])
        prev_end = n.end_lineno
        if n.lineno in drop_lines:
            continue
        if isinstance(n, ast.Import) and any(a.name == "json" for a in n.names):
            continue                                     # json -> shim
        out.append((n, seg))
    return out


body = []
for idx, title, drop in PLAN:
    src = C(idx)
    body.append(f"\n\n# {'=' * 100}\n# [SEL {idx} NOTEBOOK] {title}\n# {'=' * 100}\n")
    if idx == 16:
        for n, seg in segments(src, set()):
            if isinstance(n, ast.FunctionDef) and n.name not in DRAW_FUNCS and "plt." not in seg and "ax." not in seg:
                body.append(seg + "\n")
        continue
    for n, seg in segments(src, drop):
        if idx == 31 and isinstance(n, ast.FunctionDef) is False and n.lineno not in (4,):
            if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "OBJ_PT_MARGIN_M":
                body.append(seg + "\n")
            continue
        if idx == 3 and isinstance(n, ast.FunctionDef) and n.name == "resolve":
            continue                                     # diganti resolve() tahan backslash di header
        if idx == 5 and isinstance(n, ast.ImportFrom) and n.module == "ultralytics":
            body.append("try:\n    from ultralytics import YOLO\nexcept ImportError:      # diuji tanpa ultralytics (detektor di-stub)\n    YOLO = None\n")
            continue
        body.append(seg + "\n")

text = "".join(body)


def patch(old, new, count=1):
    global text
    assert text.count(old) == count, (old[:60], text.count(old))
    text = text.replace(old, new)


# 1) pratinjau overlay (matplotlib) dibuang dari process_frame_fase3
patch("""    if save_preview:
        draw_detections_overlay(rgb_path, objects, out_png=PREVIEW_DIR / f"overlay_{frame_idx:06d}.png",
                                show=False, title_extra=f"frame idx={frame_idx}")
""", "")
# 2) write_object_point_idx mengembalikan hitungan (untuk checkpoint)
patch("""titik berlabel 4/5 yang tidak lagi masuk kotak mana pun: {n_orphan}")
""", """titik berlabel 4/5 yang tidak lagi masuk kotak mana pun: {n_orphan}")
    return n_obj_pts, n_orphan
""")
# 3) check_boxes_for_walls mengembalikan angka (bukan print) -- badan fungsi selebihnya identik
i = text.index("def check_boxes_for_walls")
j = text.index("    reset_ground_state()\n    print(", i)
k = text.find("\n\n# " + "=" * 100, j)          # awal sel notebook berikutnya (akhir fungsi ini)
k = len(text) if k < 0 else k
text = text[:j] + "    reset_ground_state()\n    return dict(n_lab_wall=n_lab_wall, n_wall_in_box=n_wall_in_box, dist_med=dist_med)\n" + text[k:]
patch('                print(f\'  [SKIP-geometri-saja] {cls} id={track_key} conf={det["confidence"]:.2f} area={bbox_area:.0f}px \'\n                      f\'-- tanpa dukungan LiDAR/depth & bukti lemah, tidak dipaksakan jadi objek\')\n', '                if VERBOSE_SKIP:\n                    print(f\'  [SKIP-geometri-saja] {cls} id={track_key} conf={det["confidence"]:.2f} area={bbox_area:.0f}px \'\n                          f\'-- tanpa dukungan LiDAR/depth & bukti lemah, tidak dipaksakan jadi objek\')\n')   # 3b) cetakan SKIP per deteksi dibisukan (tetap tercatat di "rejected" JSON)
# 4) YOLO lazy
patch("YOLO_MODEL = YOLO(YOLO_MODEL_NAME)\n    if \"reset_ground_state\"", "if YOLO is None:\n        raise SystemExit(\"pip install ultralytics lapx\")\n    YOLO_MODEL = YOLO(YOLO_MODEL_NAME)\n    if \"reset_ground_state\"") if False else None

header = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "fase3_header.py.txt"), encoding="utf-8").read()
footer = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "fase3_footer.py.txt"), encoding="utf-8").read()
open(out_path, "w", encoding="utf-8").write(header + text + footer)
print("ok", len((header + text + footer).splitlines()), "baris")
