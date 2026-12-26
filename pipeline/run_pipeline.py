#!/usr/bin/env python3
r"""
run_pipeline.py
===============
Menjalankan fase pipeline BEV berurutan & otomatis. Tiap fase: cek hasil lama (lewati bila sudah ada,
kecuali --force), jalankan, lalu checkpoint otomatis. Checkpoint FAIL -> pipeline berhenti.

Fase yang sudah ada di paket ini:  1 -> 2 -> 1b -> 3 -> 4 -> 5 -> 6 -> 6b -> 7 -> 8 -> 9
(Fase 2 menyusun calib_config.json otomatis dari camera_info.json + rig_extrinsics.json.)
(10 = streaming: jalankan terpisah dgn --only 10, tidak ada di urutan otomatis; 11 = Flutter. Lihat ALUR_PIPELINE_TERPADU.md)

CONTOH:
    python run_pipeline.py --bag /home/kali/rosbag_analysis/Rosbag_Rute_02.bag --out /home/kali/rosbag_analysis/output_rute02
    python run_pipeline.py --out D:\KULIAH SMT 7\MAGANG\output_rute02 --from 1b      # bag tak perlu bila Fase 1 sudah jadi
    python run_pipeline.py --bag ... --out ... --only 1 --force
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import traceback
from pathlib import Path

import fase1_extract_sync
import fase1b_waypoints
import fase2_calibration

ORDER = ["1", "2", "1b", "3", "4", "5", "6", "6b", "7", "8", "9"]   # urutan eksekusi (1b butuh gps.csv dari Fase 1; 3 butuh 1 & 2; 4 butuh 3; 5 butuh 1b, 3, 4; 6 butuh 1 & 4; 6b butuh 1, 2, 3 (+6 utk kelas jalan); 7 butuh 1, 2, 4, 6; 8 butuh 3, 7; 9 butuh 5, 8)
EVENT_PREFIX = "@@PIPELINE_EVENT@@ "


def _emit_event(enabled: bool, event_type: str, **payload):
    if not enabled:
        return
    data = {"type": event_type, "ts": round(time.time(), 3), **payload}
    print(EVENT_PREFIX + json.dumps(data, ensure_ascii=False), flush=True)


def _read_checkpoint_summary(out_dir: str, phase: str) -> dict:
    report_path = Path(out_dir) / "checkpoints" / f"fase{phase}_report.json"
    if not report_path.exists():
        return {"exists": False, "n_ok": 0, "n_warn": 0, "n_fail": 0, "failed_items": []}
    try:
        raw = json.loads(report_path.read_text(encoding="utf-8"))
        items = raw.get("items", [])
        n_ok = sum(1 for it in items if it.get("status") == "OK")
        failed_items = [
            f"{it.get('name', '')}: {it.get('detail', '')}".strip(": ")
            for it in items
            if it.get("status") == "FAIL"
        ]
        return {
            "exists": True,
            "n_ok": n_ok,
            "n_warn": int(raw.get("n_warn", 0)),
            "n_fail": int(raw.get("n_fail", 0)),
            "failed_items": failed_items,
            "mtime": report_path.stat().st_mtime,
        }
    except Exception:
        return {"exists": False, "n_ok": 0, "n_warn": 0, "n_fail": 0, "failed_items": []}


def phase_1(a):
    if not a.bag and not _exists(a, "gps_csv"):
        raise SystemExit("Fase 1 butuh --bag (hasil lama tidak ditemukan).")
    if a.bag:
        fase1_extract_sync.run(a.bag, a.out, force=a.force, save_unmatched=a.save_unmatched, strict=a.strict)


def phase_2(a):
    fase2_calibration.run(a.out, rig_path=a.rig_calib, force=a.force, strict=a.strict)


def phase_1b(a):
    fase1b_waypoints.run(a.out, force=a.force, plots=a.debug_plots, strict=a.strict)


def phase_3(a):
    import fase3_detection                      # import malas: torch/ultralytics berat, hanya dimuat bila Fase 3 jalan
    if getattr(a, "fast3", False):
        import fase3_fast                       # percepatan fusi 3D (hasil setara; buktikan dgn tools/verify_fase3_fast.py)
        fase3_fast.install(fase3_detection)
        print("[Fase 3] mode --fast3 aktif (lift_bbox_to_3d versi cepat)")
    fase3_detection.run(a.out, force=a.force, strict=a.strict, reuse_batch=a.reuse_batch, max_frames=a.max_frames)


def phase_4(a):
    import fase4_segmentation
    fase4_segmentation.run(a.out, force=a.force, strict=a.strict, workers=a.workers, max_frames=a.max_frames)


def phase_5(a):
    import fase5_payload
    fase5_payload.run(a.out, force=a.force, strict=a.strict, workers=a.workers, max_frames=a.max_frames)


def phase_6(a):
    import fase6_road_camera                    # import malas: torch/transformers hanya dimuat bila Fase 6 jalan
    fase6_road_camera.run(a.out, force=a.force, strict=a.strict, workers=a.io_threads, max_frames=a.max_frames, fp32=a.fp32)


def phase_6b(a):
    import fase6b_camcloud                      # point cloud kamera RGB-D bersegmentasi (lapisan visual dashboard); YOLO-seg dimuat malas
    fase6b_camcloud.run(a.out, force=a.force, strict=a.strict, workers=a.io_threads or a.workers, max_frames=a.max_frames,
                        use_mask=not a.no_cam_mask)


def phase_7(a):
    import fase7_road_mask
    fase7_road_mask.run(a.out, force=a.force, strict=a.strict, workers=a.workers, max_frames=a.max_frames)


def phase_8(a):
    import fase8_road_polygon
    fase8_road_polygon.run(a.out, force=a.force, strict=a.strict, workers=a.workers, max_frames=a.max_frames,
                           temporal=not a.no_temporal, refine=not a.no_refine, baseline=not a.no_baseline)


def phase_9(a):
    import fase9_road_scene
    fase9_road_scene.run(a.out, force=a.force, strict=a.strict, max_frames=a.max_frames)


def phase_10(a):
    import fase10_stream                        # streaming real-time ke rosbridge; TIDAK ada di ORDER, jalankan dgn --only 10
    fase10_stream.run(a.out, strict=a.strict, host=a.host, port=a.port, speed=a.speed, loop=a.loop,
                      publish_points=not a.no_points, check_only=a.check_only, max_frames=a.max_frames,
                      camcloud=not a.no_camcloud, camcloud_every=a.camcloud_every)


PHASES = {"1": phase_1, "2": phase_2, "1b": phase_1b, "3": phase_3, "4": phase_4, "5": phase_5, "6": phase_6, "6b": phase_6b, "7": phase_7, "8": phase_8, "9": phase_9, "10": phase_10}


def _exists(a, attr):
    from common import Paths
    return getattr(Paths(a.out), attr).exists()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag")
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", help="jalankan satu fase saja, mis. 1b")
    ap.add_argument("--from", dest="from_phase", help="mulai dari fase ini")
    ap.add_argument("--force", action="store_true", help="ulang walau hasil sudah ada")
    ap.add_argument("--strict", action="store_true", help="peringatan checkpoint dianggap gagal")
    ap.add_argument("--rig-calib", help="Fase 2: file ekstrinsik LiDAR->kamera (default rig_extrinsics.json)")
    ap.add_argument("--debug-plots", action="store_true", help="simpan PNG checkpoint (default mati = lebih cepat)")
    ap.add_argument("--save-unmatched", action="store_true", help="Fase 1: simpan semua rgb/depth (perilaku lama)")
    ap.add_argument("--reuse-batch", action="store_true", help="Fase 3: pakai snapshot batch YOLO (lewati YOLO, ulang pass offline saja)")
    ap.add_argument("--fast3", action="store_true", help="Fase 3: fusi 3D versi cepat (setara; jalankan tools/verify_fase3_fast.py dulu)")
    ap.add_argument("--max-frames", type=int, default=None, help="Fase 3/4: batasi jumlah frame (uji cepat)")
    ap.add_argument("--workers", type=int, default=None, help="Fase 4/5/7/8: jumlah proses paralel (default min(6, CPU-1))")
    ap.add_argument("--fp32", action="store_true", help="Fase 6: paksa fp32 (jaga-jaga bila fp16 bermasalah)")
    ap.add_argument("--no-temporal", action="store_true", help="Fase 8: matikan prior temporal (ablasi)")
    ap.add_argument("--no-refine", action="store_true", help="Fase 8: matikan penghalusan tepi R1c (ablasi)")
    ap.add_argument("--no-baseline", action="store_true", help="Fase 8: lewati pembanding pipeline lama (lebih cepat)")
    ap.add_argument("--host", default="localhost", help="Fase 10: host rosbridge")
    ap.add_argument("--port", type=int, default=9090, help="Fase 10: port rosbridge")
    ap.add_argument("--speed", type=float, default=1.0, help="Fase 10: kecepatan playback")
    ap.add_argument("--loop", action="store_true", help="Fase 10: ulang terus")
    ap.add_argument("--no-points", action="store_true", help="Fase 10: jangan kirim /bev/frame")
    ap.add_argument("--no-camcloud", action="store_true", help="Fase 10: jangan kirim /bev/camcloud")
    ap.add_argument("--camcloud-every", type=int, default=1, help="Fase 10: kirim /bev/camcloud tiap N frame (2 = 5 Hz)")
    ap.add_argument("--check-only", action="store_true", help="Fase 10: hanya checkpoint pra-stream")
    ap.add_argument("--no-cam-mask", "--no-mask", dest="no_cam_mask", action="store_true", help="Fase 6b: tanpa YOLO-seg (titik objek = isi box 3D; tanpa GPU)")
    ap.add_argument("--io-threads", type=int, default=None, help="Fase 6/6b: thread baca/tulis gambar (default 4)")
    ap.add_argument("--json-events", action="store_true", help="Cetak event JSON terstruktur (@@PIPELINE_EVENT@@) untuk integrasi dashboard")
    ap.add_argument("--isolate-phases", action="store_true", help="Jalankan tiap fase di subprocess terpisah agar RAM/VRAM CUDA kembali ke OS antar fase (hemat RAM Jetson)")
    a = ap.parse_args()

    todo = ORDER
    if a.only:
        todo = [a.only]
    elif a.from_phase:
        todo = ORDER[ORDER.index(a.from_phase):]
    bad = [p for p in todo if p not in PHASES]
    if bad:
        raise SystemExit(f"Fase tidak dikenal: {bad}. Tersedia: {ORDER}")

    def _run_phase_isolated(phase_id: str) -> None:
        cmd = [sys.executable, "-u", str(Path(__file__).resolve()), "--out", a.out, "--only", phase_id]
        if a.bag:
            cmd.extend(["--bag", a.bag])
        if a.force:
            cmd.append("--force")
        if a.strict:
            cmd.append("--strict")
        if a.rig_calib:
            cmd.extend(["--rig-calib", a.rig_calib])
        if a.debug_plots:
            cmd.append("--debug-plots")
        if a.save_unmatched:
            cmd.append("--save-unmatched")
        if a.reuse_batch:
            cmd.append("--reuse-batch")
        if a.fast3:
            cmd.append("--fast3")
        if a.max_frames is not None:
            cmd.extend(["--max-frames", str(a.max_frames)])
        if a.workers is not None:
            cmd.extend(["--workers", str(a.workers)])
        if a.fp32:
            cmd.append("--fp32")
        if a.no_temporal:
            cmd.append("--no-temporal")
        if a.no_refine:
            cmd.append("--no-refine")
        if a.no_baseline:
            cmd.append("--no-baseline")
        if a.no_cam_mask:
            cmd.append("--no-cam-mask")
        if a.io_threads is not None:
            cmd.extend(["--io-threads", str(a.io_threads)])
        res = subprocess.run(cmd)
        if res.returncode != 0:
            raise RuntimeError(f"Subprocess Fase {phase_id} gagal (exit code {res.returncode})")

    t_all = time.time()
    _emit_event(a.json_events, "pipeline_start", phases=ORDER, todo=todo, bag=a.bag or "", out=a.out)

    for idx, p in enumerate(todo):
        print(f"\n{'=' * 70}\n FASE {p}\n{'=' * 70}", flush=True)
        before_ck = _read_checkpoint_summary(a.out, p)
        before_mtime = before_ck.get("mtime")
        _emit_event(a.json_events, "phase_start", phase=p, index=idx, total=len(todo))
        t0 = time.time()
        try:
            if a.isolate_phases and not a.only:
                _run_phase_isolated(p)
            else:
                PHASES[p](a)
        except BaseException as exc:
            dt = time.time() - t0
            ck = _read_checkpoint_summary(a.out, p)
            err_msg = str(exc) or type(exc).__name__
            print(f"[Fase {p}] GAGAL dalam {dt:.1f} s: {err_msg}", file=sys.stderr, flush=True)
            if not isinstance(exc, (SystemExit, KeyboardInterrupt)):
                traceback.print_exc(file=sys.stderr)
            _emit_event(
                a.json_events,
                "phase_error",
                phase=p,
                duration_s=round(dt, 2),
                error_type=type(exc).__name__,
                message=err_msg,
                failed_items=ck.get("failed_items", []),
            )
            _emit_event(
                a.json_events,
                "pipeline_done",
                status="failed",
                failed_phase=p,
                total_duration_s=round(time.time() - t_all, 2),
                out=a.out,
            )
            return 1

        dt = time.time() - t0
        after_ck = _read_checkpoint_summary(a.out, p)
        after_mtime = after_ck.get("mtime")
        was_skipped = (
            not a.force
            and before_ck.get("exists")
            and before_mtime == after_mtime
            and dt < 1.5
        )
        print(f"[Fase {p}] selesai dalam {dt:.1f} s", flush=True)
        _emit_event(
            a.json_events,
            "phase_done",
            phase=p,
            duration_s=round(dt, 2),
            status="skipped" if was_skipped else "done",
            n_ok=after_ck.get("n_ok", 0),
            n_warn=after_ck.get("n_warn", 0),
            n_fail=after_ck.get("n_fail", 0),
        )

    total_dt = time.time() - t_all
    print(f"\nSEMUA FASE SELESAI ({total_dt:.1f} s)", flush=True)
    _emit_event(
        a.json_events,
        "pipeline_done",
        status="success",
        failed_phase=None,
        total_duration_s=round(total_dt, 2),
        out=a.out,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
