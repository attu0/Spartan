"""Mutually-exclusive Face (MediaPipe / TFLite) & ONNX YOLO detection + MJPEG server.

Designed for the 4 GB Arduino UNO Q:
- Strictly one detector model loaded at a time (switching unloads the other + gc.collect).
- Works both with OpenCV (cv2) AND headless with Pillow + NumPy when cv2/mediapipe
  are not installed in the App Lab container.
"""

from __future__ import annotations

import ast
import base64
import gc
import io
import json
import os
import re
import socket
import struct
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw

try:
    import cv2
except Exception:
    cv2 = None

_YOLO_SRC = Path("/home/atharv/UbuntuData/yolo/src")
if _YOLO_SRC.is_dir() and str(_YOLO_SRC) not in sys.path:
    sys.path.insert(0, str(_YOLO_SRC))

MODEL_DIR = Path(__file__).resolve().parent / "models"
YOLO_FALLBACK_DIR = Path("/home/atharv/UbuntuData/yolo")

COCO_TARGETS = {
    "all": None,
    "person": [0],
    "potted plant": [58],
    "bottle": [39],
}


def _find_model(filename: str) -> Path:
    for candidate in (
        MODEL_DIR / filename,
        YOLO_FALLBACK_DIR / filename,
        YOLO_FALLBACK_DIR / "models" / filename,
    ):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"Model '{filename}' not found in {MODEL_DIR} or {YOLO_FALLBACK_DIR}")


def _nms_xywh(boxes_xywh: np.ndarray, scores: np.ndarray, iou_thresh: float) -> list[int]:
    """Pure-NumPy greedy NMS on [x, y, w, h] boxes."""
    if len(scores) == 0:
        return []
    x1 = boxes_xywh[:, 0]
    y1 = boxes_xywh[:, 1]
    x2 = x1 + boxes_xywh[:, 2]
    y2 = y1 + boxes_xywh[:, 3]
    areas = np.maximum(0.0, boxes_xywh[:, 2]) * np.maximum(0.0, boxes_xywh[:, 3])
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[order[1:]] - inter
        iou = np.where(union > 0.0, inter / union, 0.0)
        order = order[1:][iou <= iou_thresh]
    return keep


def _resize_rgb(rgb: np.ndarray, target_w: int, target_h: int) -> np.ndarray:
    if cv2 is not None:
        return cv2.resize(rgb, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
    return np.asarray(Image.fromarray(rgb).resize((target_w, target_h), Image.BILINEAR))


def _encode_jpeg(rgb: np.ndarray, quality: int = 80) -> bytes | None:
    if cv2 is not None:
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return buf.tobytes() if ok else None
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


# ---------------- ONNX YOLO Detector (Pure NumPy + ONNX Runtime) ----------------
class _LocalOnnxYolo:
    def __init__(self, model_path: Path, conf: float = 0.45, iou: float = 0.45, threads: int = 2) -> None:
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = max(1, threads)
        opts.inter_op_num_threads = 1
        opts.enable_cpu_mem_arena = False
        opts.enable_mem_pattern = True
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self._sess = ort.InferenceSession(str(model_path), sess_options=opts, providers=["CPUExecutionProvider"])
        inp = self._sess.get_inputs()[0]
        self._inp_name = inp.name
        shape = inp.shape
        if len(shape) >= 4 and isinstance(shape[2], int) and isinstance(shape[3], int) and shape[2] > 0 and shape[3] > 0:
            self._ih, self._iw = shape[2], shape[3]
        else:
            self._ih, self._iw = 320, 320
        self._conf = conf
        self._iou = iou
        self._classes: list[int] | None = None
        self._names = self._read_names()

    def _read_names(self) -> dict[int, str]:
        try:
            raw = (self._sess.get_modelmeta().custom_metadata_map or {}).get("names")
            if raw:
                parsed = ast.literal_eval(raw)
                if isinstance(parsed, dict):
                    return {int(k): str(v) for k, v in parsed.items()}
                if isinstance(parsed, list):
                    return {i: str(v) for i, v in enumerate(parsed)}
        except Exception:
            pass
        return {}

    def set_classes(self, classes: list[int] | None) -> None:
        self._classes = classes

    def detect(self, frame_rgb: np.ndarray) -> list[dict[str, Any]]:
        fh, fw = frame_rgb.shape[:2]
        scale = min(self._iw / fw, self._ih / fh)
        nw, nh = max(1, int(round(fw * scale))), max(1, int(round(fh * scale)))
        resized = _resize_rgb(frame_rgb, nw, nh)
        canvas = np.full((self._ih, self._iw, 3), 114, dtype=np.uint8)
        px, py = (self._iw - nw) // 2, (self._ih - nh) // 2
        canvas[py:py + nh, px:px + nw] = resized
        blob = np.expand_dims(np.transpose(canvas, (2, 0, 1)).astype(np.float32) / 255.0, 0)

        out = self._sess.run(None, {self._inp_name: blob})[0]
        arr = np.squeeze(out, axis=0) if out.ndim == 3 else out
        if arr.size == 0:
            return []

        if arr.ndim == 2 and arr.shape[1] == 6 and arr.shape[0] <= 300:
            dets = []
            for row in arr:
                score, cid = float(row[4]), int(row[5])
                if score < self._conf:
                    continue
                if self._classes is not None and cid not in self._classes:
                    continue
                x1 = max(0, min(fw, int(round((float(row[0]) - px) / scale))))
                y1 = max(0, min(fh, int(round((float(row[1]) - py) / scale))))
                x2 = max(x1, min(fw, int(round((float(row[2]) - px) / scale))))
                y2 = max(y1, min(fh, int(round((float(row[3]) - py) / scale))))
                dets.append({"label": self._names.get(cid, f"class_{cid}"), "class_id": cid, "conf": score, "bbox": (x1, y1, x2, y2)})
            return dets

        if arr.shape[0] < arr.shape[1] or arr.shape[1] < 5:
            arr = arr.T
        boxes, scores_all = arr[:, :4], arr[:, 4:]
        if scores_all.size == 0:
            return []
        cids = np.argmax(scores_all, axis=1)
        confs = scores_all[np.arange(len(cids)), cids]
        mask = confs >= self._conf
        if self._classes is not None:
            mask &= np.isin(cids, self._classes)
        if not np.any(mask):
            return []

        boxes, confs, cids = boxes[mask], confs[mask], cids[mask]
        x1 = (boxes[:, 0] - boxes[:, 2] * 0.5 - px) / scale
        y1 = (boxes[:, 1] - boxes[:, 3] * 0.5 - py) / scale
        w = boxes[:, 2] / scale
        h = boxes[:, 3] / scale
        keep = _nms_xywh(np.stack([x1, y1, w, h], axis=1), confs, self._iou)
        dets = []
        for idx in keep:
            cid = int(cids[idx])
            bx1 = max(0, min(fw, int(round(float(x1[idx])))))
            by1 = max(0, min(fh, int(round(float(y1[idx])))))
            bx2 = max(bx1, min(fw, int(round(float(x1[idx] + w[idx])))))
            by2 = max(by1, min(fh, int(round(float(y1[idx] + h[idx])))))
            dets.append({"label": self._names.get(cid, f"class_{cid}"), "class_id": cid, "conf": float(confs[idx]), "bbox": (bx1, by1, bx2, by2)})
        dets.sort(key=lambda d: (d["bbox"][2] - d["bbox"][0]) * (d["bbox"][3] - d["bbox"][1]) * d["conf"], reverse=True)
        return dets

    def close(self) -> None:
        self._sess = None


# ---------------- Face Detector (MediaPipe if available, else ai_edge_litert BlazeFace) ----------------
class _LocalMediaPipeFace:
    def __init__(self, model_path: Path, conf: float = 0.50) -> None:
        import mediapipe as mp

        self._mp = mp
        base_opts = mp.tasks.BaseOptions(model_asset_path=str(model_path))
        opts = mp.tasks.vision.FaceDetectorOptions(
            base_options=base_opts,
            running_mode=mp.tasks.vision.RunningMode.IMAGE,
            min_detection_confidence=conf,
        )
        self._det = mp.tasks.vision.FaceDetector.create_from_options(opts)
        self._conf = conf

    def detect(self, frame_rgb: np.ndarray) -> list[dict[str, Any]]:
        fh, fw = frame_rgb.shape[:2]
        rgb = np.ascontiguousarray(frame_rgb, dtype=np.uint8)
        mp_img = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        res = self._det.detect(mp_img)
        dets = []
        for d in getattr(res, "detections", []):
            cat = d.categories[0] if getattr(d, "categories", None) else None
            score = float(getattr(cat, "score", 1.0)) if cat is not None else 1.0
            if score < self._conf:
                continue
            b = d.bounding_box
            x1 = max(0, min(fw, int(round(b.origin_x))))
            y1 = max(0, min(fh, int(round(b.origin_y))))
            x2 = max(x1, min(fw, int(round(b.origin_x + b.width))))
            y2 = max(y1, min(fh, int(round(b.origin_y + b.height))))
            dets.append({"label": "face", "class_id": 0, "conf": score, "bbox": (x1, y1, x2, y2)})
        dets.sort(key=lambda d: (d["bbox"][2] - d["bbox"][0]) * (d["bbox"][3] - d["bbox"][1]) * d["conf"], reverse=True)
        return dets

    def close(self) -> None:
        if self._det is not None:
            try:
                self._det.close()
            except Exception:
                pass
            self._det = None


class _LocalTFLiteBlazeFace:
    """Runs blaze_face_short_range.tflite directly with ai_edge_litert (no mediapipe needed)."""

    def __init__(self, model_path: Path, conf: float = 0.55, iou: float = 0.30, threads: int = 2) -> None:
        try:
            from ai_edge_litert.interpreter import Interpreter
        except ImportError:
            from tflite_runtime.interpreter import Interpreter

        self._it = Interpreter(model_path=str(model_path), num_threads=max(1, threads))
        self._it.allocate_tensors()
        self._inp = self._it.get_input_details()[0]
        self._outs = self._it.get_output_details()
        self._conf = conf
        self._iou = iou
        self._anchors = self._build_anchors()

    @staticmethod
    def _build_anchors() -> np.ndarray:
        anchors = []
        for grid, num in ((16, 2), (8, 6)):
            for y in range(grid):
                for x in range(grid):
                    cx, cy = (x + 0.5) / grid, (y + 0.5) / grid
                    for _ in range(num):
                        anchors.append((cx, cy))
        return np.asarray(anchors, dtype=np.float32)

    def detect(self, frame_rgb: np.ndarray) -> list[dict[str, Any]]:
        fh, fw = frame_rgb.shape[:2]
        scale = min(128.0 / fw, 128.0 / fh)
        nw, nh = max(1, int(round(fw * scale))), max(1, int(round(fh * scale)))
        resized = _resize_rgb(frame_rgb, nw, nh)
        canvas = np.zeros((128, 128, 3), dtype=np.uint8)
        px, py = (128 - nw) // 2, (128 - nh) // 2
        canvas[py:py + nh, px:px + nw] = resized

        x = (canvas.astype(np.float32) / 127.5) - 1.0
        self._it.set_tensor(self._inp["index"], np.expand_dims(x, 0))
        self._it.invoke()

        reg = None
        cls = None
        for od in self._outs:
            t = self._it.get_tensor(od["index"])[0]
            if t.shape[-1] == 16:
                reg = t
            elif t.shape[-1] == 1:
                cls = t[:, 0]
        if reg is None or cls is None:
            return []

        logits = np.clip(cls, -50.0, 50.0)
        scores = 1.0 / (1.0 + np.exp(-logits))
        mask = scores >= self._conf
        if not np.any(mask):
            return []

        r = reg[mask]
        a = self._anchors[mask]
        s = scores[mask]
        cx = r[:, 0] / 128.0 + a[:, 0]
        cy = r[:, 1] / 128.0 + a[:, 1]
        bw = r[:, 2] / 128.0
        bh = r[:, 3] / 128.0

        x1 = ((cx - bw * 0.5) * 128.0 - px) / scale
        y1 = ((cy - bh * 0.5) * 128.0 - py) / scale
        w = (bw * 128.0) / scale
        h = (bh * 128.0) / scale

        keep = _nms_xywh(np.stack([x1, y1, w, h], axis=1), s, self._iou)
        dets = []
        for idx in keep:
            bx1 = max(0, min(fw, int(round(float(x1[idx])))))
            by1 = max(0, min(fh, int(round(float(y1[idx])))))
            bx2 = max(bx1, min(fw, int(round(float(x1[idx] + w[idx])))))
            by2 = max(by1, min(fh, int(round(float(y1[idx] + h[idx])))))
            dets.append({"label": "face", "class_id": 0, "conf": float(s[idx]), "bbox": (bx1, by1, bx2, by2)})
        dets.sort(key=lambda d: (d["bbox"][2] - d["bbox"][0]) * (d["bbox"][3] - d["bbox"][1]) * d["conf"], reverse=True)
        return dets

    def close(self) -> None:
        self._it = None


# ---------------- Frame Readers (MJPEG stream or OpenCV USB camera) ----------------
def _default_gateway_ip() -> str | None:
    """Return the Linux default-route gateway IPv4 (reaches the host from bridged Docker)."""
    try:
        with open("/proc/net/route", "r", encoding="utf-8") as f:
            for line in f.readlines()[1:]:
                fields = line.strip().split()
                if len(fields) >= 3 and fields[1] == "00000000":
                    gw_int = int(fields[2], 16)
                    if gw_int != 0:
                        return socket.inet_ntoa(struct.pack("<I", gw_int))
    except Exception:
        pass
    return None


def _sanitize_host(host: str | None) -> str | None:
    if not host or not isinstance(host, str):
        return None
    h = host.strip()
    if re.fullmatch(r"[A-Za-z0-9.-]{1,128}", h) and not h.startswith("."):
        return h
    return None


class _MjpegReader:
    def __init__(self, url: str, timeout: float = 1.5) -> None:
        self._resp = urllib.request.urlopen(url, timeout=timeout)
        self._buf = bytearray()

    def read_rgb(self) -> np.ndarray | None:
        while True:
            chunk = self._resp.read(16384)
            if not chunk:
                return None
            self._buf.extend(chunk)
            latest_jpg = None
            while True:
                start = self._buf.find(b"\xff\xd8")
                end = self._buf.find(b"\xff\xd9", start + 2) if start != -1 else -1
                if start == -1 or end == -1:
                    break
                latest_jpg = bytes(self._buf[start:end + 2])
                del self._buf[:end + 2]
            if len(self._buf) > 262144:
                self._buf.clear()
            if latest_jpg is not None:
                if cv2 is not None:
                    arr = np.frombuffer(latest_jpg, dtype=np.uint8)
                    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if bgr is not None:
                        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                return np.asarray(Image.open(io.BytesIO(latest_jpg)).convert("RGB"))

    def close(self) -> None:
        try:
            self._resp.close()
        except Exception:
            pass


class _CvCameraReader:
    def __init__(self, index: int) -> None:
        backend = getattr(cv2, "CAP_V4L2", None)
        if backend is not None:
            self._cap = cv2.VideoCapture(index, backend)
        else:
            self._cap = cv2.VideoCapture(index)
        if self._cap.isOpened():
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self._cap.isOpened():
            self._cap.release()
            raise RuntimeError(f"Cannot open camera {index} (device busy or missing)")

    def read_rgb(self) -> np.ndarray | None:
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    def close(self) -> None:
        self._cap.release()


# ---------------- Mutually-exclusive Vision Controller + MJPEG Server ----------------
class VisionController:
    def __init__(self, feed_port: int = 8081, detect_port: int = 8082, camera_index: int = 0, log_fn=None) -> None:
        self.feed_port = feed_port
        self.detect_port = detect_port
        self.camera_index = camera_index
        self.log = log_fn or (lambda m: print(m, flush=True))

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._mode = "off"          # "off" | "face" | "yolo"
        self._target_name = "all"   # "all" | "potted plant" | "bottle"
        self._classes: list[int] | None = None
        self._feed_host: str | None = None
        self._last_open_err: str | None = None
        self._detector: Any = None
        self._loaded_mode: str = "off"
        self._srv: ThreadingHTTPServer | None = None

        self._frame_lock = threading.Lock()
        self._latest_jpg: bytes | None = None
        self._latest_raw_rgb: np.ndarray | None = None
        self._latest_raw_bbox: tuple[int, int, int, int] | None = None
        self._target: dict[str, Any] = {
            "mode": "off",
            "target": "all",
            "found": False,
            "err_x": 0.0,
            "err_y": 0.0,
            "h_frac": 0.0,
            "area": 0.0,
            "conf": 0.0,
            "fw": 0,
            "fh": 0,
            "ts": 0.0,
        }
        self._active_stream_base: str | None = None
        self._depth_cache: dict[str, Any] = {"min_m": None, "center_m": None, "ts": 0.0}
        self._stats: dict[str, Any] = {
            "mode": "off",
            "target": "all",
            "count": 0,
            "labels": [],
            "ms": 0.0,
            "error": None,
            "ts": 0.0,
        }
        self._started = False

    def set_feed_host(self, host: str | None) -> None:
        clean = _sanitize_host(host)
        if clean and clean not in ("127.0.0.1", "localhost"):
            with self._lock:
                self._feed_host = clean

    def get_latest_snapshot(self) -> tuple[dict[str, Any], bytes | None]:
        with self._frame_lock:
            return dict(self._stats), self._latest_jpg

    def get_tracking_target(self) -> dict[str, Any]:
        with self._frame_lock:
            return dict(self._target)

    def capture_target_b64(self, pad_frac: float = 0.10) -> tuple[str | None, tuple[int, int, int, int] | None, float]:
        """Return (base64_jpeg, bbox, ts) of the latest un-annotated frame (cropped to target bbox if valid)."""
        with self._frame_lock:
            rgb = None if self._latest_raw_rgb is None else self._latest_raw_rgb.copy()
            bbox = self._latest_raw_bbox
            ts = float(self._target.get("ts", 0.0))
        if rgb is None:
            return None, None, 0.0
        fh, fw = rgb.shape[:2]
        roi = rgb
        if bbox is not None:
            x1, y1, x2, y2 = bbox
            pw = int(round((x2 - x1) * pad_frac))
            ph = int(round((y2 - y1) * pad_frac))
            cx1, cy1 = max(0, x1 - pw), max(0, y1 - ph)
            cx2, cy2 = min(fw, x2 + pw), min(fh, y2 + ph)
            if (cx2 - cx1) >= 24 and (cy2 - cy1) >= 24:
                roi = rgb[cy1:cy2, cx1:cx2]
        jpg = _encode_jpeg(roi, quality=88)
        if not jpg:
            return None, bbox, ts
        return base64.b64encode(jpg).decode("ascii"), bbox, ts

    def get_depth_stats(self) -> dict[str, Any]:
        """Fetch latest depth_stats.json from the active stream host (cached 0.25s)."""
        now = time.time()
        with self._frame_lock:
            if now - float(self._depth_cache.get("ts", 0.0)) < 0.25:
                return dict(self._depth_cache)
            base = self._active_stream_base
        if not base:
            return {"min_m": None, "center_m": None, "ts": 0.0}
        try:
            with urllib.request.urlopen(f"{base}/depth_stats.json", timeout=0.25) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            snap = {
                "min_m": data.get("min_m"),
                "center_m": data.get("center_m"),
                "ts": float(data.get("ts") or now),
            }
            with self._frame_lock:
                self._depth_cache = snap
            return snap
        except Exception:
            return {"min_m": None, "center_m": None, "ts": 0.0}

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        srv = self._srv
        if srv is not None:
            try:
                srv.shutdown()
                srv.server_close()
            except Exception:
                pass
            self._srv = None

    def start_server(self) -> None:
        if self._started:
            return
        ctrl = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path == "/detect_stats.json":
                    with ctrl._frame_lock:
                        body = json.dumps(ctrl._stats).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/detect.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    try:
                        while not ctrl._stop.is_set():
                            with ctrl._frame_lock:
                                jpg = ctrl._latest_jpg
                            if jpg:
                                self.wfile.write(
                                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                    + str(len(jpg)).encode()
                                    + b"\r\n\r\n"
                                    + jpg
                                    + b"\r\n"
                                )
                            time.sleep(0.08)
                    except (BrokenPipeError, ConnectionResetError):
                        return
                    return

                self.send_response(404)
                self.end_headers()

        try:
            srv = ThreadingHTTPServer(("0.0.0.0", self.detect_port), Handler)
        except OSError as e:
            self.log(f"Vision HTTP server skipped (port {self.detect_port} busy): {e}")
            return

        self._srv = srv
        self._started = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        threading.Thread(target=self._worker_loop, daemon=True).start()
        self.log(f"Vision detector stream ready on :{self.detect_port} (/detect.mjpg)")

    def set_mode(self, mode: str, target: str = "all") -> dict[str, Any]:
        mode = (mode or "off").lower()
        if mode not in ("off", "face", "yolo"):
            mode = "off"
        target_key = (target or "all").lower()
        classes = COCO_TARGETS.get(target_key, None)

        with self._lock:
            self._mode = mode
            self._target_name = target_key if target_key in COCO_TARGETS else "all"
            self._classes = classes
            if self._detector is not None and self._loaded_mode == "yolo" and mode == "yolo":
                self._detector.set_classes(classes)
        self._wake.set()
        return {"mode": self._mode, "target": self._target_name}

    def _unload_detector(self) -> None:
        if self._detector is not None:
            try:
                self._detector.close()
            except Exception:
                pass
            self._detector = None
            self._loaded_mode = "off"
            gc.collect()

    def _load_detector(self, mode: str, classes: list[int] | None):
        self._unload_detector()
        threads = int(os.environ.get("VISION_THREADS", "2"))
        if mode == "face":
            model_path = _find_model("blaze_face_short_range.tflite")
            try:
                import mediapipe  # noqa: F401
                try:
                    det: Any = _LocalMediaPipeFace(model_path=model_path, conf=0.50)
                    backend = "MediaPipe"
                except Exception as mp_err:
                    self.log(f"Vision: MediaPipe Face init failed ({mp_err}), using LiteRT BlazeFace")
                    det = _LocalTFLiteBlazeFace(model_path=model_path, conf=0.55, threads=threads)
                    backend = "LiteRT BlazeFace"
            except ImportError:
                det = _LocalTFLiteBlazeFace(model_path=model_path, conf=0.55, threads=threads)
                backend = "LiteRT BlazeFace"
            self._detector = det
            self._loaded_mode = "face"
            self.log(f"Vision: {backend} Face loaded (YOLO unloaded)")
            return det
        if mode == "yolo":
            model_path = _find_model("yolo11n.onnx")
            det = _LocalOnnxYolo(model_path=model_path, conf=0.45, iou=0.45, threads=threads)
            det.set_classes(classes)
            self._detector = det
            self._loaded_mode = "yolo"
            self.log("Vision: YOLO11n ONNX loaded (Face unloaded)")
            return det
        return None

    def _candidate_stream_urls(self) -> list[str]:
        urls: list[str] = []
        env_url = os.environ.get("SPARTAN_STREAM_URL")
        if env_url:
            urls.append(env_url)
        with self._lock:
            feed_host = self._feed_host
        hosts: list[str] = ["127.0.0.1"]
        gw = _default_gateway_ip()
        if gw:
            hosts.append(gw)
        hosts.append("host.docker.internal")
        if feed_host:
            hosts.append(feed_host)
        hosts.extend(["172.17.0.1", "172.18.0.1"])
        for h in hosts:
            u = f"http://{h}:{self.feed_port}/stream.mjpg"
            if u not in urls:
                urls.append(u)
        return urls

    def _open_frame_source(self):
        stream_errs: list[str] = []
        for url in self._candidate_stream_urls():
            try:
                reader = _MjpegReader(url)
                base = url.rsplit("/", 1)[0]
                with self._frame_lock:
                    self._active_stream_base = base
                return reader, url, None
            except Exception as e:
                stream_errs.append(f"{url}: {e}")
        cam_err = None
        if cv2 is not None:
            try:
                return _CvCameraReader(self.camera_index), f"camera:{self.camera_index}", None
            except Exception as e:
                cam_err = str(e)
        summary = cam_err or (stream_errs[0] if stream_errs else "No camera/stream available")
        if stream_errs and cam_err:
            summary = f"MJPEG :{self.feed_port} unreachable & {cam_err}"
        return None, "none", summary

    def _draw_overlay(self, frame_rgb: np.ndarray, dets: list[dict[str, Any]], mode: str, target: str, ms: float) -> np.ndarray:
        fh, fw = frame_rgb.shape[:2]
        cx, cy = fw // 2, fh // 2
        if cv2 is not None:
            bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            cv2.line(bgr, (cx - 12, cy), (cx + 12, cy), (200, 200, 200), 1)
            cv2.line(bgr, (cx, cy - 12), (cx, cy + 12), (200, 200, 200), 1)
            for i, d in enumerate(dets):
                x1, y1, x2, y2 = d["bbox"]
                color = (0, 255, 0) if i == 0 else (0, 180, 255)
                cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
                if i == 0 and (mode == "face" or (mode == "yolo" and target == "person")):
                    tx, ty = (x1 + x2) // 2, (y1 + y2) // 2
                    cv2.line(bgr, (cx, cy), (tx, ty), (0, 255, 0), 1, cv2.LINE_AA)
                    cv2.circle(bgr, (tx, ty), 4, (0, 255, 0), -1)
                txt = f"{d['label']} {d['conf'] * 100:.0f}%"
                cv2.putText(bgr, txt, (x1, max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
            return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

        im = Image.fromarray(frame_rgb)
        draw = ImageDraw.Draw(im)
        draw.line([(cx - 12, cy), (cx + 12, cy)], fill=(200, 200, 200), width=1)
        draw.line([(cx, cy - 12), (cx, cy + 12)], fill=(200, 200, 200), width=1)
        for i, d in enumerate(dets):
            x1, y1, x2, y2 = d["bbox"]
            color = (16, 185, 129) if i == 0 else (56, 189, 248)
            draw.rectangle([x1, y1, x2, y2], outline=color, width=2)
            if i == 0 and (mode == "face" or (mode == "yolo" and target == "person")):
                tx, ty = (x1 + x2) // 2, (y1 + y2) // 2
                draw.line([(cx, cy), (tx, ty)], fill=color, width=1)
            draw.text((x1 + 2, max(2, y1 - 12)), f"{d['label']} {d['conf'] * 100:.0f}%", fill=color)
        return np.asarray(im)

    def _worker_loop(self) -> None:
        reader = None
        while not self._stop.is_set():
            with self._lock:
                mode = self._mode
                target = self._target_name
                classes = self._classes

            if mode == "off":
                if reader is not None:
                    reader.close()
                    reader = None
                self._last_open_err = None
                self._unload_detector()
                with self._frame_lock:
                    self._latest_jpg = None
                    self._latest_raw_rgb = None
                    self._latest_raw_bbox = None
                    self._target = {"mode": "off", "target": target, "found": False, "err_x": 0.0, "err_y": 0.0, "h_frac": 0.0, "area": 0.0, "conf": 0.0, "fw": 0, "fh": 0, "ts": time.time()}
                    self._stats = {"mode": "off", "target": target, "count": 0, "labels": [], "ms": 0.0, "error": None, "ts": time.time()}
                self._wake.wait(timeout=0.5)
                self._wake.clear()
                continue

            if self._loaded_mode != mode:
                try:
                    self._load_detector(mode, classes)
                except Exception as e:
                    err = str(e)
                    self.log(f"Vision load error ({mode}): {err}")
                    with self._frame_lock:
                        self._stats = {"mode": mode, "target": target, "count": 0, "labels": [], "ms": 0.0, "error": err, "ts": time.time()}
                    with self._lock:
                        self._mode = "off"
                    continue

            if reader is None:
                reader, src_name, open_err = self._open_frame_source()
                if reader is None:
                    err_msg = open_err or "No camera/stream available"
                    if err_msg != self._last_open_err:
                        self._last_open_err = err_msg
                        self.log(f"Vision source unavailable: {err_msg}")
                    with self._frame_lock:
                        self._stats = {"mode": mode, "target": target, "count": 0, "labels": [], "ms": 0.0, "error": err_msg, "ts": time.time()}
                    self._wake.wait(timeout=2.0)
                    self._wake.clear()
                    continue
                self._last_open_err = None
                self.log(f"Vision reading frames from {src_name}")

            try:
                frame_rgb = reader.read_rgb()
            except Exception:
                frame_rgb = None
            if frame_rgb is None:
                reader.close()
                reader = None
                self._wake.wait(timeout=0.2)
                self._wake.clear()
                continue

            t0 = time.perf_counter()
            try:
                with self._lock:
                    det = self._detector
                dets = det.detect(frame_rgb) if det is not None else []
                err = None
            except Exception as e:
                dets = []
                err = str(e)
            ms = (time.perf_counter() - t0) * 1000.0

            fh, fw = frame_rgb.shape[:2]
            now_ts = time.time()
            if dets:
                bx1, by1, bx2, by2 = dets[0]["bbox"]
                cx_t, cy_t = (bx1 + bx2) * 0.5, (by1 + by2) * 0.5
                tgt_info = {
                    "mode": mode,
                    "target": target,
                    "found": True,
                    "err_x": round((cx_t - fw * 0.5) / max(1.0, fw * 0.5), 4),
                    "err_y": round((cy_t - fh * 0.5) / max(1.0, fh * 0.5), 4),
                    "h_frac": round((by2 - by1) / max(1.0, float(fh)), 4),
                    "area": round(((bx2 - bx1) * (by2 - by1)) / max(1.0, float(fw * fh)), 4),
                    "conf": round(float(dets[0]["conf"]), 3),
                    "fw": fw,
                    "fh": fh,
                    "ts": now_ts,
                }
            else:
                tgt_info = {
                    "mode": mode, "target": target, "found": False, "err_x": 0.0, "err_y": 0.0,
                    "h_frac": 0.0, "area": 0.0, "conf": 0.0, "fw": fw, "fh": fh, "ts": now_ts,
                }

            annotated = self._draw_overlay(frame_rgb, dets, mode, target, ms)
            jpg = _encode_jpeg(annotated, quality=80)
            with self._frame_lock:
                self._target = tgt_info
                self._latest_raw_rgb = frame_rgb
                self._latest_raw_bbox = dets[0]["bbox"] if dets else None
                if jpg:
                    self._latest_jpg = jpg
                self._stats = {
                    "mode": mode,
                    "target": target,
                    "count": len(dets),
                    "labels": [d["label"] for d in dets[:6]],
                    "ms": round(ms, 1),
                    "error": err,
                    "ts": now_ts,
                }
            time.sleep(0.06)

        if reader is not None:
            reader.close()
        self._unload_detector()
