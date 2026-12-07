"""Mutually-exclusive MediaPipe Face & ONNX YOLO detection + MJPEG server for Spartan.

Only one model is ever loaded and running at a time: switching between 'face',
'yolo', and 'off' immediately closes and garbage-collects the inactive model
and releases the camera source when idle to keep CPU/RAM low on the 4 GB UNO Q.
"""

from __future__ import annotations

import ast
import gc
import json
import os
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

try:
    import cv2
    import numpy as np
except Exception:
    cv2 = None
    np = None

# Optional: allow reusing cam_detect from sibling /home/atharv/UbuntuData/yolo/src if present
_YOLO_SRC = Path("/home/atharv/UbuntuData/yolo/src")
if _YOLO_SRC.is_dir() and str(_YOLO_SRC) not in sys.path:
    sys.path.insert(0, str(_YOLO_SRC))

MODEL_DIR = Path(__file__).resolve().parent / "models"
YOLO_FALLBACK_DIR = Path("/home/atharv/UbuntuData/yolo")

COCO_TARGETS = {
    "all": None,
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


# ---------------- Lightweight built-in detectors (when cam_detect is absent) ----------------
class _LocalOnnxYolo:
    def __init__(self, model_path: Path, conf: float = 0.45, iou: float = 0.45, threads: int = 2) -> None:
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = max(1, threads)
        opts.inter_op_num_threads = 1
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

    def detect(self, frame_bgr: Any) -> list[dict[str, Any]]:
        fh, fw = frame_bgr.shape[:2]
        scale = min(self._iw / fw, self._ih / fh)
        nw, nh = max(1, int(round(fw * scale))), max(1, int(round(fh * scale)))
        resized = cv2.resize(frame_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((self._ih, self._iw, 3), 114, dtype=np.uint8)
        px, py = (self._iw - nw) // 2, (self._ih - nh) // 2
        canvas[py:py + nh, px:px + nw] = resized
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = np.expand_dims(np.transpose(rgb, (2, 0, 1)).astype(np.float32) / 255.0, 0)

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
        idxs = cv2.dnn.NMSBoxes(np.stack([x1, y1, w, h], axis=1).tolist(), confs.tolist(), self._conf, self._iou)
        if len(idxs) == 0:
            return []
        dets = []
        for idx in np.asarray(idxs).flatten():
            cid = int(cids[idx])
            bx1 = max(0, min(fw, int(round(float(x1[idx])))))
            by1 = max(0, min(fh, int(round(float(y1[idx])))))
            bx2 = max(bx1, min(fw, int(round(float(x1[idx] + w[idx])))))
            by2 = max(by1, min(fh, int(round(float(y1[idx] + h[idx])))))
            dets.append({"label": self._names.get(cid, f"class_{cid}"), "class_id": cid, "conf": float(confs[idx]), "bbox": (bx1, by1, bx2, by2)})
        return dets

    def close(self) -> None:
        self._sess = None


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

    def set_classes(self, classes: list[int] | None) -> None:
        pass

    def detect(self, frame_bgr: Any) -> list[dict[str, Any]]:
        fh, fw = frame_bgr.shape[:2]
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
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
        return dets

    def close(self) -> None:
        if self._det is not None:
            try:
                self._det.close()
            except Exception:
                pass
            self._det = None


# ---------------- Mutually-exclusive Vision Controller + MJPEG Server ----------------
class VisionController:
    def __init__(self, feed_port: int = 8081, detect_port: int = 8082, camera_index: int = 0, log_fn=None) -> None:
        self.feed_port = feed_port
        self.detect_port = detect_port
        self.camera_index = camera_index
        self.log = log_fn or (lambda m: print(m, flush=True))

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._mode = "off"          # "off" | "face" | "yolo"
        self._target_name = "all"   # "all" | "potted plant" | "bottle"
        self._classes: list[int] | None = None
        self._detector: Any = None
        self._loaded_mode: str = "off"

        self._frame_lock = threading.Lock()
        self._latest_jpg: bytes | None = None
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

    def start_server(self) -> None:
        if self._started or cv2 is None or np is None:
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
                        while True:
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
            det = _LocalMediaPipeFace(model_path=model_path, conf=0.50)
            self._detector = det
            self._loaded_mode = "face"
            self.log("Vision: MediaPipe FaceDetector loaded (YOLO unloaded)")
            return det
        if mode == "yolo":
            model_path = _find_model("yolo11n.onnx")
            det = _LocalOnnxYolo(model_path=model_path, conf=0.45, iou=0.45, threads=threads)
            det.set_classes(classes)
            self._detector = det
            self._loaded_mode = "yolo"
            self.log("Vision: YOLO11n ONNX loaded (MediaPipe unloaded)")
            return det
        return None

    def _open_frame_source(self):
        # Prefer existing MJPEG feed from spartan_stereo (:8081) so we don't lock /dev/video*
        stream_url = os.environ.get("SPARTAN_STREAM_URL", f"http://127.0.0.1:{self.feed_port}/stream.mjpg")
        try:
            with urllib.request.urlopen(stream_url, timeout=0.6) as resp:
                if resp.status == 200:
                    cap = cv2.VideoCapture(stream_url)
                    if cap.isOpened():
                        return cap, stream_url
                    cap.release()
        except Exception:
            pass

        cap = cv2.VideoCapture(self.camera_index)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if cap.isOpened():
            return cap, f"camera:{self.camera_index}"
        cap.release()
        return None, "none"

    def _draw_overlay(self, frame, dets: list[dict[str, Any]], mode: str, target: str, ms: float):
        canvas = frame.copy()
        fh, fw = canvas.shape[:2]
        cx, cy = fw // 2, fh // 2
        cv2.line(canvas, (cx - 12, cy), (cx + 12, cy), (200, 200, 200), 1)
        cv2.line(canvas, (cx, cy - 12), (cx, cy + 12), (200, 200, 200), 1)

        for i, d in enumerate(dets):
            x1, y1, x2, y2 = d["bbox"]
            color = (0, 255, 0) if i == 0 else (255, 180, 0)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
            txt = f"{d['label']} {d['conf'] * 100:.0f}%"
            cv2.putText(canvas, txt, (x1, max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

        hdr = f"{'MP FACE' if mode == 'face' else f'YOLO ({target})'} | {len(dets)} det | {ms:.0f}ms"
        cv2.rectangle(canvas, (0, 0), (fw, 26), (18, 22, 28), -1)
        cv2.putText(canvas, hdr, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 240, 245), 1, cv2.LINE_AA)
        return canvas

    def _worker_loop(self) -> None:
        cap = None
        src_name = ""
        while True:
            with self._lock:
                mode = self._mode
                target = self._target_name
                classes = self._classes

            if mode == "off":
                if cap is not None:
                    cap.release()
                    cap = None
                self._unload_detector()
                with self._frame_lock:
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

            if cap is None:
                cap, src_name = self._open_frame_source()
                if cap is None:
                    with self._frame_lock:
                        self._stats = {"mode": mode, "target": target, "count": 0, "labels": [], "ms": 0.0, "error": "No camera/stream available", "ts": time.time()}
                    time.sleep(0.5)
                    continue
                self.log(f"Vision reading frames from {src_name}")

            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(0.1)
                continue

            t0 = time.perf_counter()
            try:
                with self._lock:
                    det = self._detector
                dets = det.detect(frame) if det is not None else []
                err = None
            except Exception as e:
                dets = []
                err = str(e)
            ms = (time.perf_counter() - t0) * 1000.0

            annotated = self._draw_overlay(frame, dets, mode, target, ms)
            ok_jpg, buf = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok_jpg:
                with self._frame_lock:
                    self._latest_jpg = buf.tobytes()
                    self._stats = {
                        "mode": mode,
                        "target": target,
                        "count": len(dets),
                        "labels": [d["label"] for d in dets[:6]],
                        "ms": round(ms, 1),
                        "error": err,
                        "ts": time.time(),
                    }
            # Cap inference rate (~15 FPS max) to keep UNO Q CPU headroom free
            time.sleep(0.06)
