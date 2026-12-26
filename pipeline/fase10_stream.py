#!/usr/bin/env python3
r"""
fase10_stream.py
================
Fase 10 - Streaming playback ke Flutter lewat rosbridge (roslibpy). Menggantikan `fase6_stream_to_flutter.py` (logika SAMA, path & kontrak disatukan).
INI PLAYBACK, BUKAN live-process rosbag. Tidak masuk urutan otomatis `run_pipeline.py` (berjalan real-time, butuh rosbridge): jalankan
`python run_pipeline.py --out . --only 10`  atau  `python fase10_stream.py --out .`

TOPIC -- SATU PEMILIK PER JENIS DATA (mencegah objek/waypoint terender dobel di Flutter):
  /bev/class_color_map  sekali di awal   (dari fase5_payload/meta.json = palet final Fase 4)
  /bev/object_style     sekali di awal (BARU): {"Car":{"label":"Mobil","hex":"#7b2cbf","cls":4},"Motorcycle":{..."#1e88e5"},"Bicycle":{...},"Person":{...}}
                        = warna & label box per kelas objek (Car/Person = warna palet LiDAR; Motorcycle/Bicycle warna tambahan). Kunci = nilai obj.cls di /bev/frame.
  /bev/frame            payload Fase 5 mentah (idx/t/pts/obj/wp)           -- satu-satunya sumber objek, titik, waypoint
  /bev/scene            record Fase 9 road-only v4 (sv,i,t,pose,road,e,o=[],wp=[])   -- hanya geometri jalan
  /bev/camcloud         (BARU, opsional) point cloud kamera RGB-D bersegmentasi Fase 6b: {"sv":1,"i","t","n","fmt","u","p"}; p = base64 biner,
                        n titik x 10 byte little-endian: x,y,z int16 (satuan u = 0,01 m) | r,g,b uint8 | kelas uint8 (0 lain, 1 jalan, 4 Vehicle,
                        5 Person). Koordinat = FRAME LiDAR yang SAMA dgn /bev/frame (x depan, y kiri, z atas; TIDAK diratakan) -> semua layer & box
                        konsisten. TIDAK membawa objek/box (objek tetap hanya dari /bev/frame). Idx tanpa file -> klien menahan cloud terakhir.
  /vehicle/speed|imu_yaw|distance|nearest|gps   telemetri (dari sync_table_with_waypoints.csv; "nearest" dari wp payload)
Kunci sinkron = idx (BUKAN t). Timeline = fase5_payload. Tiap idx payload punya record scene (road=null bila tak ada jalan baru -> klien menahan jalan terakhir).

PRA-STREAM (checkpoint, tanpa rosbridge; --check-only hanya ini): payload ada; satu scene per idx; kontrak v4 SEMUA scene; kolom telemetri ada;
  t payload naik. PASCA-STREAM: durasi nyata vs asli (<= +5%), drift 1 frame maks, ukuran rata-rata, scene terkirim/hilang.
"""
from __future__ import annotations

import csv
import io
import json
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path, PurePosixPath
from urllib.parse import urlparse

# SELF-CONTAINED: hanya library standar + roslibpy. Tidak butuh common.py / fase9_road_scene.py / numpy (cukup 1 file di WSL).

# Folder output default (path WSL) -> cukup `python3 fase10_stream.py`. Ganti di sini bila lokasi berubah, atau pakai --out <folder>.
DEFAULT_OUT = "/mnt/d/KULIAH SMT 7/MAGANG/output_rute03"
ROSBRIDGE_HOST, ROSBRIDGE_PORT = "localhost", 9090
VIDEO_PORT = 8080
BEV_TOPIC, SCENE_TOPIC, COLOR_MAP_TOPIC = "/bev/frame", "/bev/scene", "/bev/class_color_map"
MSG_TYPE = "std_msgs/String"          # isi = teks JSON di field "data" -> Flutter: jsonDecode(msg["data"])
CAMCLOUD_TOPIC = "/bev/camcloud"
OBJECT_STYLE_TOPIC = "/bev/object_style"
# gaya box per kelas objek (/bev/frame obj.cls). Car & Person MEMAKAI warna palet kelas LiDAR (Vehicle id 4, Person id 5) agar konsisten dgn titiknya;
# Motorcycle & Bicycle bukan kelas palet sendiri (di LiDAR ikut Vehicle) -> warna tambahan supaya bisa dibedakan.
OBJECT_STYLES = {"Car": ("Mobil", 4, None), "Motorcycle": ("Motor", 4, "#1e88e5"), "Bicycle": ("Sepeda", 4, "#00acc1"), "Person": ("Orang", 5, None)}
TELEMETRY_TOPICS = {"spd": "/vehicle/speed", "yaw": "/vehicle/imu_yaw", "dist": "/vehicle/distance",
                    "near": "/vehicle/nearest", "gps": "/vehicle/gps"}
MAX_FRAME_GAP_S = 2.0
FRAME_RE = re.compile(r"^\d{6}$")
NEED_COLS = ("idx", "global_x", "global_y", "yaw_enu", "velocity_data")
FALLBACK_COLORS = {0: ("Unknown", "#e6007e"), 1: ("Road", "#1f4e9c"), 2: ("Vegetation", "#2e8b2e"),
                   3: ("Building", "#b5651d"), 4: ("Vehicle", "#7b2cbf"), 5: ("Person", "#e00000")}


# ---------------------------------------------------------------------------------------------------------------------
# Utilitas mandiri (salinan ringkas dari common.Checker & fase9_road_scene.check_record agar file ini berdiri sendiri)
# ---------------------------------------------------------------------------------------------------------------------
class CheckpointError(RuntimeError):
    pass


class Paths:
    def __init__(self, out):
        self.out = Path(out)
        self.checkpoints = self.out / "checkpoints"
        self.wp_csv = self.out / "sync_table_with_waypoints.csv"


class Checker:
    def __init__(self, phase, report_path=None, strict=False):
        self.phase, self.report_path, self.strict, self.items = phase, report_path, strict, []

    def ok(self, name, cond, detail="", fatal=True):
        self.items.append({"name": name, "status": "OK" if cond else ("FAIL" if fatal else "WARN"), "detail": str(detail)})
        return bool(cond)

    def info(self, name, detail=""):
        self.items.append({"name": name, "status": "INFO", "detail": str(detail)})

    def finish(self):
        print(f"\n=== CHECKPOINT {self.phase} ===")
        for it in self.items:
            print(f"[{it['status']:<4}] {it['name']}" + (f": {it['detail']}" if it["detail"] else ""))
        fails = [i for i in self.items if i["status"] == "FAIL"]
        warns = [i for i in self.items if i["status"] == "WARN"]
        if self.report_path:
            try:
                Path(self.report_path).parent.mkdir(parents=True, exist_ok=True)
                json.dump({"phase": self.phase, "items": self.items, "n_fail": len(fails), "n_warn": len(warns)},
                          open(self.report_path, "w", encoding="utf-8"), indent=2, ensure_ascii=False)
            except OSError:
                pass
        if fails or (self.strict and warns):
            raise CheckpointError(f"{self.phase}: " + "; ".join(i["name"] for i in fails + (warns if self.strict else [])))
        print(f"-> {self.phase}: LULUS ({len(warns)} peringatan)")


STREAM_KEYS = ("sv", "i", "t", "pose", "road", "e", "o", "wp")
ROAD_KEYS = {"p", "h", "hp", "q", "ir"}
CAMCLOUD_KEYS = ("sv", "i", "t", "n", "fmt", "u", "p")
CAMCLOUD_FMT, CAMCLOUD_REC_BYTES, CAMCLOUD_CLASSES = "xyz16_rgb8_cls8", 10, (0, 1, 4, 5)
MAX_CAMCLOUD_KB = 250.0
T_TOL_S = 1e-3


def check_record(d, i, name):
    """Pelanggaran kontrak road-only v4 untuk satu scene (kosong = OK)."""
    if tuple(d.keys()) != STREAM_KEYS:
        return [f"{name}: kunci {list(d.keys())}"]
    if d["sv"] != 4 or d["o"] != [] or d["wp"] != []:
        return [f"{name}: o/wp tidak kosong atau sv salah"]
    if d["i"] != i or not isinstance(d["t"], (int, float)) or d["t"] != d["t"] or abs(d["t"]) == float("inf"):
        return [f"{name}: i/t tidak valid"]
    r = d["road"]
    if r:
        if not set(r.keys()) <= ROAD_KEYS:
            return [f"{name}: kunci road tak dikenal {list(r.keys())}"]
        if "q" in r and [len(x) for x in r["q"]] != [len(x) for x in r["p"]]:
            return [f"{name}: panjang road.q != titik polygon"]
    return []


def check_camcloud(text, i, t_expected, name):
    """Pelanggaran kontrak /bev/camcloud v1 untuk satu berkas (kosong = OK). Memeriksa kunci persis, sv/fmt, idx, panjang biner = n*10 byte,
    kelas dalam {0,1,4,5}. Mengembalikan (pelanggaran_skema, peringatan_t)."""
    import base64
    try:
        d = json.loads(text)
        if tuple(d.keys()) != CAMCLOUD_KEYS:
            return [f"{name}: kunci {list(d.keys())}"], []
        if d["sv"] != 1 or d["fmt"] != CAMCLOUD_FMT or d["i"] != i or not isinstance(d["n"], int) or d["n"] < 0 or d["u"] != 0.01:
            return [f"{name}: sv/fmt/i/n/u tidak valid"], []
        raw = base64.b64decode(d["p"], validate=True)
        if len(raw) != d["n"] * CAMCLOUD_REC_BYTES:
            return [f"{name}: panjang biner {len(raw)} != n*{CAMCLOUD_REC_BYTES}"], []
        if d["n"] and not set(raw[9::CAMCLOUD_REC_BYTES]) <= set(CAMCLOUD_CLASSES):
            return [f"{name}: kelas di luar {CAMCLOUD_CLASSES}"], []
    except (ValueError, TypeError, KeyError) as e:
        return [f"{name}: {type(e).__name__} {e}"], []
    t = d["t"]
    warn = []
    if t_expected is not None and (not isinstance(t, (int, float)) or abs(t - t_expected) > T_TOL_S):
        warn.append(f"{name}: t {t} != payload {t_expected}")
    return [], warn


# ---------------------------------------------------------------------------------------------------------------------
def build_index(payload_dir):
    """[(t, idx, path)] terurut waktu dari payload Fase 5."""
    files = [p for p in sorted(Path(payload_dir).glob("*.json")) if FRAME_RE.fullmatch(p.stem)]
    if not files:
        raise RuntimeError(f"Tidak ada payload di {payload_dir} -- jalankan Fase 5 dulu")
    out = []
    for p in files:
        with open(p) as f:
            d = json.load(f)
        out.append((d["t"], d["idx"], p))
    out.sort(key=lambda e: e[0])
    return out


def build_rgb_lookup(out_dir, sync_csv):
    """Dari sync_table_with_waypoints.csv: peta idx -> Path file RGB di <out>/rgb/."""
    rgb_dir = Path(out_dir) / "rgb"
    if not rgb_dir.exists() or not Path(sync_csv).exists():
        return {}
    out = {}
    with open(sync_csv, newline="") as f:
        for r in csv.DictReader(f):
            raw = (r.get("rgb_data") or "").strip()
            if not raw:
                continue
            name = PurePosixPath(raw.replace("\\", "/")).name
            p = rgb_dir / name
            if p.exists():
                out[int(r["idx"])] = p
    return out


def _make_jpeg_encoder(quality=80):
    """Encoder file gambar (PNG/JPG) -> bytes JPEG (cv2 lebih cepat, fallback PIL)."""
    try:
        import cv2
        params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]

        def _enc_cv2(path: Path):
            if path.suffix.lower() in (".jpg", ".jpeg"):
                return path.read_bytes()
            img = cv2.imread(str(path))
            if img is None:
                return None
            ok, buf = cv2.imencode(".jpg", img, params)
            return buf.tobytes() if ok else None

        return _enc_cv2
    except ImportError:
        pass
    try:
        from PIL import Image

        def _enc_pil(path: Path):
            if path.suffix.lower() in (".jpg", ".jpeg"):
                return path.read_bytes()
            with Image.open(path) as im:
                buf = io.BytesIO()
                im.convert("RGB").save(buf, format="JPEG", quality=int(quality))
                return buf.getvalue()

        return _enc_pil
    except ImportError:
        return None


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class RgbMjpegServer:
    """HTTP MJPEG + Snapshot server ringan (kompatibel web_video_server / ZedCameraStreamWidget)."""

    def __init__(self, port=VIDEO_PORT, host="0.0.0.0"):
        self.port = int(port)
        self.host = host
        self._cond = threading.Condition()
        self._frame: bytes | None = None
        self._seq = 0
        self._stop = False
        self._httpd = None
        self._thread = None

    def start(self):
        srv = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format, *args):
                return

            def do_GET(self):
                path = urlparse(self.path).path.rstrip("/")
                if path == "/snapshot":
                    with srv._cond:
                        frame = srv._frame
                    if not frame:
                        self.send_response(503)
                        self.send_header("Content-Length", "0")
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(frame)))
                    self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                    self.end_headers()
                    self.wfile.write(frame)
                    return

                if path in ("/stream", "/video_feed", ""):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while not srv._stop:
                            with srv._cond:
                                if srv._seq == last_seq:
                                    srv._cond.wait(timeout=1.0)
                                frame = srv._frame
                                seq = srv._seq
                            if not frame:
                                continue
                            last_seq = seq
                            header = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                            )
                            self.wfile.write(header)
                            self.wfile.write(frame)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                        pass
                    return

                self.send_response(404)
                self.send_header("Content-Length", "0")
                self.end_headers()

        self._httpd = _ReusableThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

    def publish_frame(self, jpeg_bytes: bytes | None):
        if not jpeg_bytes:
            return
        with self._cond:
            self._frame = jpeg_bytes
            self._seq += 1
            self._cond.notify_all()

    def stop(self):
        self._stop = True
        with self._cond:
            self._cond.notify_all()
        if self._httpd is not None:
            try:
                self._httpd.shutdown()
                self._httpd.server_close()
            except OSError:
                pass
            self._httpd = None


def build_telemetry_lookup(sync_csv):
    """Dari sync_table_with_waypoints.csv: speed, yaw, jarak tempuh kumulatif, GPS per idx (nilai terakhir yang valid bila kosong)."""
    with open(sync_csv, newline="") as f:
        rows = list(csv.DictReader(f))
    spd, yaw, dist, gps = {}, {}, {}, {}
    pgx = pgy = None
    run_d = last_spd = last_lat = last_lon = 0.0
    for r in rows:
        i = int(r["idx"])
        gx, gy = float(r["global_x"]), float(r["global_y"])
        if pgx is not None:
            run_d += ((gx - pgx) ** 2 + (gy - pgy) ** 2) ** 0.5
        pgx, pgy = gx, gy
        dist[i] = run_d
        if r.get("velocity_data"):
            last_spd = float(r["velocity_data"])
        spd[i] = last_spd
        yaw[i] = float(r["yaw_enu"])
        for key, cols in (("lat", ("lat_interp", "lat_data")), ("lon", ("lon_interp", "lon_data"))):
            v = next((r[c] for c in cols if r.get(c)), None)
            if v:
                try:
                    if key == "lat":
                        last_lat = float(v)
                    else:
                        last_lon = float(v)
                except ValueError:
                    pass
        gps[i] = {"lat": last_lat, "lon": last_lon}
    return spd, yaw, dist, gps


def extract_wp_fast(text):
    """"wp" = kunci terakhir payload -> ambil tanpa parse penuh."""
    pos = text.rfind('"wp":')
    if pos == -1:
        return []
    tail = text[pos + 5:].rstrip()
    if not tail.endswith("}"):
        return json.loads(text).get("wp", [])
    try:
        return json.loads(tail[:-1])
    except json.JSONDecodeError:
        return json.loads(text).get("wp", [])


def class_color_map(payload_dir):
    meta = Path(payload_dir) / "meta.json"
    if meta.exists():
        cl = json.load(open(meta, encoding="utf-8")).get("classes")
        if cl:
            return {k: {"name": v["name"], "hex": v["color"]} for k, v in cl.items()}
    return {str(k): {"name": n, "hex": h} for k, (n, h) in FALLBACK_COLORS.items()}


def object_style(payload_dir):
    """{"Car": {"label","hex","cls"}, ...}: warna & label box per kelas objek. Warna Car/Person diambil dari palet kelas (meta.json) -> sama dgn titik LiDAR."""
    pal = class_color_map(payload_dir)
    out = {}
    for name, (label, cid, fixed) in OBJECT_STYLES.items():
        hexc = fixed or pal.get(str(cid), {}).get("hex") or FALLBACK_COLORS[cid][1]
        out[name] = {"label": label, "hex": hexc, "cls": cid}
    return out


def payload_object_classes(entries):
    """Himpunan kelas objek yang muncul di payload (regex pada teks: kunci "cls" bertipe string hanya ada di obj, bukan di pts)."""
    seen = set()
    rx = re.compile(r'"cls":"([^"]+)"')
    for _, _, p in entries:
        seen.update(rx.findall(p.read_text()))
    return seen


# ---------------------------------------------------------------------------------------------------------------------
def preflight(out, entries, strict=False, camcloud=True):
    """Return dict(camcloud=bool): apakah lapisan /bev/camcloud akan dikirim."""
    paths = Paths(out)
    chk = Checker("Fase 10 (pra-stream)", report_path=paths.checkpoints / "fase10_preflight.json", strict=strict)
    scene_dir = Path(out) / "fase9_road_scene"
    idxs = [e[1] for e in entries]
    chk.ok("payload ada & t naik", all(entries[k][0] < entries[k + 1][0] for k in range(len(entries) - 1)), f"{len(entries)} frame")
    have = {int(p.stem) for p in scene_dir.glob("??????.json")} if scene_dir.exists() else set()
    miss = sorted(set(idxs) - have)
    chk.ok("satu scene per idx payload", not miss, f"{len(have)} scene; hilang {len(miss)} {miss[:5]}")
    bad = []
    for i in idxs:
        if i in have:
            bad += check_record(json.loads((scene_dir / f"{i:06d}.json").read_text(encoding="utf-8")), i, f"{i:06d}.json")
    chk.ok("kontrak road-only v4 pada SEMUA scene (tak ada objek/waypoint -> tak ada render dobel)", not bad, f"{len(bad)} pelanggaran {bad[:3]}")
    sync = paths.wp_csv
    cols = next(csv.reader(open(sync, newline=""))) if sync.exists() else []
    chk.ok("kolom telemetri di sync_table_with_waypoints.csv", all(c in cols for c in NEED_COLS), f"kurang: {[c for c in NEED_COLS if c not in cols]}")
    old = Path(out) / "fase5_scene"
    if old.exists():
        chk.ok("tidak ada folder lama fase5_scene (penyebab objek dobel)", False, f"hapus {old}", fatal=False)
    styles = object_style(Path(out) / "fase5_payload")
    unk = sorted(payload_object_classes(entries) - set(styles))
    chk.ok("semua kelas objek di payload punya gaya box (/bev/object_style)", not unk, f"tanpa gaya: {unk}" if unk else f"{sorted(styles)}", fatal=False)
    cam_on = False
    cdir = Path(out) / "fase6b_camcloud"
    if camcloud:
        if not (cdir / "fase6b_done.json").exists():
            chk.info("lapisan /bev/camcloud", f"TIDAK dikirim: {cdir.name}/fase6b_done.json belum ada (jalankan Fase 6b)")
        else:
            cam_on = True
            chfiles = {int(p.stem) for p in cdir.glob("??????.json")}
            miss = sorted(set(idxs) - chfiles)
            chk.ok("cakupan /bev/camcloud >= 90% idx payload (sisanya: klien menahan cloud terakhir)", len(miss) <= 0.1 * len(idxs),
                   f"{len(idxs) - len(miss)}/{len(idxs)}; hilang {miss[:5]}", fatal=False)
            t_of = {e[1]: e[0] for e in entries}
            bad, tw, kbs = [], [], []
            for i in idxs:
                p = cdir / f"{i:06d}.json"
                if i in chfiles:
                    txt = p.read_text(encoding="utf-8")
                    b, w = check_camcloud(txt, i, t_of[i], p.name)
                    bad += b; tw += w; kbs.append(len(txt) / 1024)
            chk.ok("kontrak /bev/camcloud v1 pada SEMUA berkas (kunci, fmt, panjang biner, kelas; tanpa objek)", not bad, f"{len(bad)} pelanggaran {bad[:3]}")
            chk.ok("t /bev/camcloud == t payload (kunci sinkron tetap idx)", not tw, f"{len(tw)} beda {tw[:2]}", fatal=False)
            if kbs:
                chk.ok(f"ukuran rata-rata /bev/camcloud <= {MAX_CAMCLOUD_KB:.0f} KB", sum(kbs) / len(kbs) <= MAX_CAMCLOUD_KB,
                       f"{sum(kbs) / len(kbs):.0f} KB (maks {max(kbs):.0f})", fatal=False)
    chk.finish()
    return {"camcloud": cam_on}


def stream(entries, scene_dir, topics, telemetry, speed=1.0, loop=False, publish_points=True, make_msg=None, realtime=True, log=print,
           camcloud_dir=None, camcloud_every=1, rgb_map=None, mjpeg_server=None, jpeg_encoder=None):
    """topics = {"bev","scene","tel":{key:topic}, "camcloud" (opsional)}; make_msg(dict) -> pesan (roslibpy.Message). Return statistik putaran terakhir.
    camcloud_dir != None & topics["camcloud"] ada -> kirim berkas fase6b_camcloud/<idx>.json tiap `camcloud_every` frame (1 = tiap frame).
    rgb_map & mjpeg_server -> stream frame kamera RGB sinkron per idx via HTTP MJPEG."""
    spd, yaw, dist, gps = telemetry
    scene_dir = Path(scene_dir)
    n = len(entries)
    cam_on = camcloud_dir is not None and topics.get("camcloud") is not None
    camcloud_every = max(int(camcloud_every), 1)
    rgb_on = bool(rgb_map) and mjpeg_server is not None and jpeg_encoder is not None
    cam_txt = f", {CAMCLOUD_TOPIC} (tiap {camcloud_every} frame)" if cam_on else ""
    rgb_txt = f", RGB MJPEG (:{mjpeg_server.port}/stream)" if rgb_on else ""
    log(f"Mulai streaming {n} frame -- {BEV_TOPIC} ({'aktif' if publish_points else 'NONAKTIF'}), {SCENE_TOPIC}{cam_txt}{rgb_txt}, telemetri {len(topics['tel'])} topic "
        f"(speed={speed}x, loop={loop})")
    while True:
        prev_t, w0, vt = None, time.perf_counter(), 0.0
        bev_b = scene_b = sent = missing = cam_b = cam_sent = cam_missing = 0
        drift = 0.0
        for k, (t, idx, path) in enumerate(entries):
            delay = 0.0 if prev_t is None else min(max(0.0, (t - prev_t) / speed), MAX_FRAME_GAP_S)
            prev_t = t
            text = path.read_text()
            vt += delay                                  # waktu virtual kumulatif -> deadline ABSOLUT (tidak menumpuk overshoot sleep)
            if publish_points:
                topics["bev"].publish(make_msg({"data": text}))
                bev_b += len(text)
            sp = scene_dir / f"{idx:06d}.json"
            if sp.exists():
                st = sp.read_text(encoding="utf-8")
                topics["scene"].publish(make_msg({"data": st}))
                scene_b += len(st)
                sent += 1
            else:
                missing += 1
            if cam_on and k % camcloud_every == 0:
                cp = Path(camcloud_dir) / f"{idx:06d}.json"
                if cp.exists():
                    ct = cp.read_text(encoding="utf-8")
                    topics["camcloud"].publish(make_msg({"data": ct}))
                    cam_b += len(ct)
                    cam_sent += 1
                else:
                    cam_missing += 1
            if rgb_on:
                rp = rgb_map.get(idx)
                if rp is not None:
                    try:
                        mjpeg_server.publish_frame(jpeg_encoder(rp))
                    except OSError:
                        pass
            wp = extract_wp_fast(text)
            near = round(min((x ** 2 + y ** 2) ** 0.5 for x, y in wp), 3) if wp else None
            vals = {"spd": spd.get(idx), "yaw": yaw.get(idx), "dist": dist.get(idx), "near": near, "gps": gps.get(idx)}
            for key, tp in topics["tel"].items():
                v = vals.get(key)
                if key == "gps" and isinstance(v, dict):
                    msg = {"idx": idx, "t": t, "lat": v.get("lat"), "lon": v.get("lon"), "value": v}
                else:
                    msg = {"idx": idx, "t": t, "value": v}
                tp.publish(make_msg({"data": json.dumps(msg, separators=(",", ":"))}))
            rem = (w0 + vt) - time.perf_counter()
            if rem > 0:
                if realtime:
                    time.sleep(rem)
            else:
                drift = max(drift, -rem)
                if -rem > 1.0 and realtime:             # tertinggal > 1 s (mis. jaringan macet): re-anchor, jangan kebut mengejar
                    w0 += -rem
            if k % 100 == 0 or k == n - 1:
                el = time.perf_counter() - w0
                log(f"  [{k + 1}/{n}] idx={idx} t={t:.3f} bev={len(text) / 1024:.1f}KB spd={vals['spd']} near={near} fps~{(k + 1) / max(el, 1e-9):.1f}")
        wall = time.perf_counter() - w0
        target = (entries[-1][0] - entries[0][0]) / speed
        stats = {"frames": n, "bev_kb": bev_b / n / 1024 if n else 0, "scene_kb": scene_b / max(sent, 1) / 1024, "scene_sent": sent,
                 "scene_missing": missing, "target_s": target, "wall_s": wall, "drift_ms": drift * 1000,
                 "cam_on": cam_on, "cam_kb": cam_b / max(cam_sent, 1) / 1024, "cam_sent": cam_sent, "cam_missing": cam_missing,
                 "mb_per_s": (bev_b + scene_b + cam_b) / max(wall, 1e-9) / 1e6}
        if not loop:
            return stats


def report(out, st, realtime=True, log=print):
    chk = Checker("Fase 10 (pasca-stream)", report_path=Paths(out).checkpoints / "fase10_report.json")
    chk.ok("semua scene terkirim", st["scene_missing"] == 0, f"{st['scene_sent']} terkirim / {st['scene_missing']} hilang")
    if realtime:
        chk.ok("streaming real-time (selisih <= 5% durasi asli)", st["wall_s"] <= st["target_s"] * 1.05,
               f"asli {st['target_s']:.1f} s | nyata {st['wall_s']:.1f} s | drift maks {st['drift_ms']:.0f} ms", fatal=False)
    chk.info("ukuran rata-rata", f"bev {st['bev_kb']:.1f} KB | scene {st['scene_kb']:.1f} KB" + (f" | camcloud {st['cam_kb']:.1f} KB" if st.get("cam_on") else ""))
    if st.get("cam_on"):
        chk.info("/bev/camcloud terkirim", f"{st['cam_sent']} terkirim, {st['cam_missing']} idx tanpa berkas (klien menahan cloud terakhir)")
    chk.info("throughput rata-rata total", f"{st.get('mb_per_s', 0):.2f} MB/s")
    chk.finish()


def run(out, force=False, strict=False, host=ROSBRIDGE_HOST, port=ROSBRIDGE_PORT, speed=1.0, loop=False, publish_points=True,
        check_only=False, max_frames=None, camcloud=True, camcloud_every=1, rgb_stream=True, video_port=VIDEO_PORT, jpeg_quality=80):
    out = Path(out)
    for need in (out / "fase5_payload" / "fase5_done.json", out / "fase9_road_scene" / "fase9_done.json", Paths(out).wp_csv):
        if not need.exists():
            raise SystemExit(f"Tidak ketemu: {need} (jalankan fase sebelumnya dulu)")
    entries = build_index(out / "fase5_payload")
    if max_frames:
        entries = entries[:max_frames]
    dur = entries[-1][0] - entries[0][0]
    print(f"[Fase 10] {len(entries)} frame, durasi asli ~{dur:.1f} s, rata-rata {sum(e[2].stat().st_size for e in entries) / len(entries) / 1024:.1f} KB/frame")
    pre = preflight(out, entries, strict=strict, camcloud=camcloud)
    if check_only:
        return
    telemetry = build_telemetry_lookup(Paths(out).wp_csv)
    rgb_map = build_rgb_lookup(out, Paths(out).wp_csv) if (rgb_stream and video_port > 0) else {}
    jpeg_encoder = _make_jpeg_encoder(jpeg_quality) if rgb_map else None
    mjpeg_server = None
    if rgb_map and jpeg_encoder is not None:
        try:
            mjpeg_server = RgbMjpegServer(port=video_port)
            mjpeg_server.start()
            # Publikasikan frame pertama segera agar klien yang sudah connect langsung mendapat gambar
            first_rgb = next((rgb_map[e[1]] for e in entries if e[1] in rgb_map), None)
            if first_rgb is not None:
                mjpeg_server.publish_frame(jpeg_encoder(first_rgb))
            print(f"RGB MJPEG server aktif di http://127.0.0.1:{video_port}/stream ({len(rgb_map)} frame RGB)")
        except OSError as e:
            print(f"PERINGATAN: Gagal membuka RGB MJPEG server di port {video_port} ({e}) -> lanjut tanpa stream RGB")
            mjpeg_server = None
    import roslibpy                                    # import malas: hanya Fase 10 yang butuh
    client = roslibpy.Ros(host=host, port=port)
    client.run()
    print(f"Terhubung ke rosbridge di ws://{host}:{port}")
    mk = roslibpy.Message
    cm_topic = roslibpy.Topic(client, COLOR_MAP_TOPIC, MSG_TYPE)
    cm_topic.advertise()
    cm = json.dumps(class_color_map(out / "fase5_payload"), separators=(",", ":"))
    cm_topic.publish(mk({"data": cm}))
    print(f"class_color_map terkirim ke '{COLOR_MAP_TOPIC}' ({len(cm)} bytes)")
    os_topic = roslibpy.Topic(client, OBJECT_STYLE_TOPIC, MSG_TYPE)
    os_topic.advertise()
    os_msg = json.dumps(object_style(out / "fase5_payload"), separators=(",", ":"))
    os_topic.publish(mk({"data": os_msg}))
    print(f"object_style terkirim ke '{OBJECT_STYLE_TOPIC}' ({os_msg})")
    tops = {"bev": roslibpy.Topic(client, BEV_TOPIC, MSG_TYPE), "scene": roslibpy.Topic(client, SCENE_TOPIC, MSG_TYPE),
            "tel": {k: roslibpy.Topic(client, v, MSG_TYPE) for k, v in TELEMETRY_TOPICS.items()}}
    if pre["camcloud"]:
        tops["camcloud"] = roslibpy.Topic(client, CAMCLOUD_TOPIC, MSG_TYPE)
    advertised = [cm_topic, os_topic, tops["bev"], tops["scene"], *([tops["camcloud"]] if pre["camcloud"] else []), *tops["tel"].values()]
    for tp in advertised[1:]:
        tp.advertise()
    try:
        st = stream(entries, out / "fase9_road_scene", tops, telemetry, speed, loop, publish_points, make_msg=mk,
                    camcloud_dir=(out / "fase6b_camcloud") if pre["camcloud"] else None, camcloud_every=camcloud_every,
                    rgb_map=rgb_map, mjpeg_server=mjpeg_server, jpeg_encoder=jpeg_encoder)
        report(out, st)
    except KeyboardInterrupt:
        print("\nDihentikan manual (Ctrl+C).")
    finally:
        if mjpeg_server is not None:
            mjpeg_server.stop()
        for tp in advertised:
            tp.unadvertise()
        client.terminate()
        print("Koneksi ke rosbridge ditutup.")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=DEFAULT_OUT, help=f"folder output pipeline (default: {DEFAULT_OUT})")
    ap.add_argument("--host", default=ROSBRIDGE_HOST)
    ap.add_argument("--port", type=int, default=ROSBRIDGE_PORT)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--no-points", action="store_true", help="jangan kirim /bev/frame (hemat bandwidth; wp tetap dibaca utk telemetri)")
    ap.add_argument("--check-only", action="store_true", help="hanya checkpoint pra-stream (tanpa rosbridge)")
    ap.add_argument("--strict", action="store_true")
    ap.add_argument("--max-frames", type=int)
    ap.add_argument("--no-camcloud", action="store_true", help="jangan kirim /bev/camcloud (default: dikirim bila Fase 6b sudah jalan)")
    ap.add_argument("--camcloud-every", type=int, default=1, help="kirim /bev/camcloud tiap N frame (2 = 5 Hz; hemat bandwidth)")
    ap.add_argument("--no-rgb", action="store_true", help="matikan HTTP MJPEG server untuk kamera RGB")
    ap.add_argument("--video-port", type=int, default=VIDEO_PORT, help=f"port HTTP MJPEG kamera RGB (default: {VIDEO_PORT})")
    ap.add_argument("--jpeg-quality", type=int, default=80, help="kualitas JPEG MJPEG kamera RGB (default: 80)")
    a = ap.parse_args()
    run(a.out, strict=a.strict, host=a.host, port=a.port, speed=a.speed, loop=a.loop, publish_points=not a.no_points,
        check_only=a.check_only, max_frames=a.max_frames, camcloud=not a.no_camcloud, camcloud_every=a.camcloud_every,
        rgb_stream=not a.no_rgb, video_port=a.video_port, jpeg_quality=a.jpeg_quality)
    sys.exit(0)
