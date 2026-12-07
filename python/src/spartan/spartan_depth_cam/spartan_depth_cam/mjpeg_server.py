#!/usr/bin/env python3
"""MJPEG + depth stats HTTP server for the Spartan web dashboard."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _decode_bgr(msg: Image):
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ("bgr8", "rgb8"):
        img = arr.reshape((msg.height, msg.width, 3))
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img
    if msg.encoding == "mono8":
        return cv2.cvtColor(arr.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
    return None


class MjpegServerNode(Node):
    def __init__(self):
        super().__init__("mjpeg_server")
        self.port = int(self.declare_parameter("port", 8081).value)
        self.quality = int(self.declare_parameter("jpeg_quality", 80).value)

        self._lock = threading.Lock()
        self._rgb_jpg = None
        self._depth_jpg = None
        self._stats_json = b'{"center_m":null,"min_m":null,"mean_m":null,"ts":0}'

        self.create_subscription(Image, "stereo/left/image_rect", self._on_rgb, 2)
        self.create_subscription(Image, "stereo/depth_color", self._on_depth, 2)
        self.create_subscription(String, "stereo/depth_stats", self._on_stats, 5)

        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path == "/depth_stats.json":
                    with node._lock:
                        body = node._stats_json
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path in ("/stream.mjpg", "/depth.mjpg"):
                    is_depth = path == "/depth.mjpg"
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    try:
                        while rclpy.ok():
                            with node._lock:
                                jpg = node._depth_jpg if is_depth else node._rgb_jpg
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

        self._srv = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self._thread = threading.Thread(target=self._srv.serve_forever, daemon=True)
        self._thread.start()
        self.get_logger().info(f"MJPEG server listening on :{self.port} (/stream.mjpg, /depth.mjpg, /depth_stats.json)")

    def _encode(self, msg: Image):
        img = _decode_bgr(msg)
        if img is None:
            return None
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return buf.tobytes() if ok else None

    def _on_rgb(self, msg: Image):
        jpg = self._encode(msg)
        if jpg:
            with self._lock:
                self._rgb_jpg = jpg

    def _on_depth(self, msg: Image):
        jpg = self._encode(msg)
        if jpg:
            with self._lock:
                self._depth_jpg = jpg

    def _on_stats(self, msg: String):
        try:
            json.loads(msg.data)
            with self._lock:
                self._stats_json = msg.data.encode()
        except Exception:
            pass

    def destroy_node(self):
        self._srv.shutdown()
        self._srv.server_close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MjpegServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
