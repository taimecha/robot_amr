#!/usr/bin/env python3
"""Ultra-lightweight on-demand RGB HTTP/TCP MJPEG relay on Raspberry Pi 5.

Zero ROS 2 DDS network traffic (keeps FastDDS 100% free for Nav2, AMCL, YOLO,
and safety services). Zero CPU and zero Wi-Fi bandwidth when no HTTP client
is connected. Runs at reduced OS priority (nice +5) and single-threaded OpenCV.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def decode_bgr(msg: Image):
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    enc = (msg.encoding or "").lower()
    if enc == "bgr8":
        return arr.reshape((msg.height, msg.step // 3, 3))[:, : msg.width]
    if enc == "rgb8":
        rgb = arr.reshape((msg.height, msg.step // 3, 3))[:, : msg.width]
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if enc in ("bgra8", "rgba8"):
        ch = arr.reshape((msg.height, msg.step // 4, 4))[:, : msg.width]
        return cv2.cvtColor(ch, cv2.COLOR_BGRA2BGR if enc == "bgra8" else cv2.COLOR_RGBA2BGR)
    return None


class SharedMjpeg:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.clients = 0

    def add_client(self):
        with self.cond:
            self.clients += 1

    def remove_client(self):
        with self.cond:
            self.clients = max(0, self.clients - 1)

    def has_clients(self) -> bool:
        return self.clients > 0

    def push(self, data: bytes):
        with self.cond:
            self.jpeg = data
            self.seq += 1
            self.cond.notify_all()


def start_mjpeg_server(shared: SharedMjpeg, host: str, port: int):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/health":
                body = b"ok\n"
                self.send_response(200)
                self.send_header("Content-Type", "text/plain")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/rgb.jpg":
                with shared.cond:
                    data = shared.jpeg
                if data is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path != "/rgb.mjpg":
                self.send_error(404)
                return
            shared.add_client()
            try:
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                last_seq = -1
                while True:
                    with shared.cond:
                        shared.cond.wait_for(lambda: shared.seq != last_seq, timeout=1.0)
                        if shared.jpeg is None or shared.seq == last_seq:
                            continue
                        data = shared.jpeg
                        last_seq = shared.seq
                    self.wfile.write(
                        b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(data)).encode("ascii")
                        + b"\r\n\r\n"
                        + data
                        + b"\r\n"
                    )
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
            finally:
                shared.remove_client()

    class ReusableServer(ThreadingHTTPServer):
        allow_reuse_address = True

    server = ReusableServer((host, port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


class OnDemandRgbRelay(Node):
    def __init__(self, input_topic: str, shared: SharedMjpeg, max_fps: float, quality: int):
        super().__init__("r3_rgb_stream_relay")
        self.shared = shared
        self.min_period = 1.0 / max(1.0, float(max_fps))
        self.quality = max(30, min(95, int(quality)))
        self.last_pub_wall = 0.0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Image, input_topic, self.on_image, qos)

    def on_image(self, msg: Image):
        if not self.shared.has_clients():
            return
        now = time.monotonic()
        if now - self.last_pub_wall < self.min_period:
            return
        bgr = decode_bgr(msg)
        if bgr is None:
            return
        ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        self.last_pub_wall = now
        self.shared.push(jpeg.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/camera/color/image_raw")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8087)
    parser.add_argument("--max-fps", type=float, default=12.0)
    parser.add_argument("--jpeg-quality", type=int, default=65)
    args = parser.parse_args()

    try:
        os.nice(5)
    except OSError:
        pass
    cv2.setNumThreads(1)

    shared = SharedMjpeg()
    server = start_mjpeg_server(shared, args.host, args.port)
    rclpy.init()
    node = OnDemandRgbRelay(args.input_topic, shared, args.max_fps, args.jpeg_quality)
    stop_flag = False

    def _stop(*_):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        while rclpy.ok() and not stop_flag:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
