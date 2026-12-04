#!/usr/bin/env python3
"""Standalone live YOLO loaded-pallet tester with MJPEG web stream & ROS preview.

Zero robot/wheel/lift commands. Uses the exact same model and
evaluate_loaded_pallet_scene(..., require_cargo=True) logic as the live trial.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "camera/detect_astra"))
sys.path.insert(0, str(ROOT / "camera/detect_astra/scripts"))

from astra_rgbd_stream import SHAPE, decode_image
from pallet_detection_selection import evaluate_loaded_pallet_scene
from pallet_preview import draw_detections


HTML_PAGE = """<!doctype html>
<html lang="vi">
<head>
  <meta charset="utf-8" />
  <title>YOLO Loaded-Pallet Live Test</title>
  <style>
    body { margin: 0; padding: 16px; background: #111827; color: #f3f4f6; font-family: system-ui, sans-serif; }
    .wrap { max-width: 900px; margin: 0 auto; }
    .badge { padding: 12px 16px; border-radius: 10px; font-weight: 700; font-size: 18px; margin-bottom: 12px; }
    .ok { background: #14532d; border: 2px solid #22c55e; color: #dcfce7; }
    .rej { background: #7f1d1d; border: 2px solid #ef4444; color: #fee2e2; }
    .wait { background: #1f2937; border: 2px solid #6b7280; color: #e5e7eb; }
    img { width: 100%; border-radius: 10px; border: 2px solid #374151; background: #000; display: block; }
    pre { background: #1f2937; padding: 12px; border-radius: 8px; overflow-x: auto; font-size: 13px; }
  </style>
</head>
<body>
  <div class="wrap">
    <div id="badge" class="badge wait">Đang chờ khung hình từ camera Astra...</div>
    <img src="/stream.mjpg" alt="YOLO Live Stream" />
    <pre id="details">{}</pre>
  </div>
  <script>
    async function poll() {
      try {
        const r = await fetch("/status", {cache: "no-store"});
        const d = await r.json();
        const b = document.getElementById("badge");
        if (!d.frames) {
          b.className = "badge wait";
          b.textContent = "Đang chờ khung hình từ camera Astra...";
        } else if (d.accepted) {
          b.className = "badge ok";
          b.textContent = `CHẤP NHẬN: PALLET XANH CÓ HÀNG (xanh=${d.green_loaded_pallet_count}/${d.pallet_count}, Box=${d.box_count}) — ${d.inference_ms} ms`;
        } else {
          b.className = "badge rej";
          b.textContent = `${d.rejection_reason} [${d.rejection_code}] — ${d.inference_ms} ms`;
        }
        document.getElementById("details").textContent = JSON.stringify(d, null, 2);
      } catch (e) {}
      setTimeout(poll, 400);
    }
    poll();
  </script>
</body>
</html>
""".encode("utf-8")


class SharedFrame:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.status = {"frames": 0, "accepted": False, "rejection_code": "WAITING",
                       "rejection_reason": "Đang chờ khung hình từ camera Astra..."}

    def update(self, jpeg_bytes, status_dict):
        with self.cond:
            self.jpeg = jpeg_bytes
            self.seq += 1
            self.status = status_dict
            self.cond.notify_all()


def start_http_server(shared, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(HTML_PAGE)))
                self.end_headers()
                self.wfile.write(HTML_PAGE)
            elif self.path == "/status":
                body = json.dumps(shared.status, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                last_seq = -1
                try:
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
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


def annotate_frame(image, boxes, classes, confidences, names, scene, inference_ms):
    visible = sorted(set(scene["pallet_indices"]) | set(scene["box_indices"]))
    view = draw_detections(image, boxes[visible], classes[visible], confidences[visible], names) if visible else image.copy()
    h, w = view.shape[:2]
    if scene["accepted"]:
        pi = scene["eligible_indices"][0]
        pb = [int(round(v)) for v in boxes[pi]]
        cv2.rectangle(view, (pb[0], pb[1]), (pb[2], pb[3]), (40, 220, 80), 4, cv2.LINE_AA)
        for bi in scene["pallet_cargo_map"].get(pi, ()):
            bb = [int(round(v)) for v in boxes[bi]]
            cv2.rectangle(view, (bb[0], bb[1]), (bb[2], bb[3]), (40, 220, 80), 3, cv2.LINE_AA)
        banner_color = (30, 130, 45)
        banner_text = (f"ACCEPT: GREEN LOADED PALLET (green={scene['green_loaded_pallet_count']}/{scene['pallet_count']}, "
                       f"Box={scene['box_count']}) | {inference_ms:.0f} ms")
    else:
        banner_color = (30, 35, 175)
        banner_text = (f"REJECT [{scene['rejection_code']}] (pallet={scene['pallet_count']}, "
                       f"Box={scene['box_count']}) | {inference_ms:.0f} ms")
    cv2.rectangle(view, (0, 0), (w, 34), banner_color, cv2.FILLED)
    cv2.putText(view, banner_text, (10, 23), cv2.FONT_HERSHEY_SIMPLEX,
                0.56, (255, 255, 255), 2, cv2.LINE_AA)
    return view


class YoloLiveTester(Node):
    def __init__(self, args, shared):
        super().__init__("yolo_loaded_pallet_tester")
        self.args = args
        self.shared = shared
        self.lock = threading.Lock()
        self.latest_msg = None
        self.preview_pub = self.create_publisher(
            CompressedImage, "/pallet/detection/preview/compressed",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(
            Image, "/camera/color/image_raw", self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_image(self, msg):
        with self.lock:
            self.latest_msg = msg

    def pop_image(self):
        with self.lock:
            msg = self.latest_msg
            self.latest_msg = None
            return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path,
                        default=ROOT / "camera/detect_astra/data/runtime_models/best_v3_ncnn_model")
    parser.add_argument("--conf", type=float, default=0.60)
    parser.add_argument("--nms-iou", type=float, default=0.30)
    parser.add_argument("--cpu-threads", type=int, default=2)
    parser.add_argument("--max-fps", type=float, default=2.5)
    parser.add_argument("--port", type=int, default=8085)
    args = parser.parse_args()

    import torch
    from ultralytics import YOLO
    torch.set_num_threads(args.cpu_threads)
    print(f"Đang nạp model YOLO: {args.model} ...", flush=True)
    model = YOLO(str(args.model), task="segment")
    model.predict(np.zeros((*SHAPE, 3), np.uint8), imgsz=SHAPE, retina_masks=True,
                  device="cpu", verbose=False)
    print("Model YOLO đã sẵn sàng (chế độ chỉ kiểm thử nhận diện, KHÔNG điều khiển xe).", flush=True)

    shared = SharedFrame()
    server = start_http_server(shared, args.port)
    print(f"Mở trình duyệt trên laptop Ubuntu tại: http://10.140.72.50:{args.port}/", flush=True)
    print("Hoặc xem topic ROS 2: /pallet/detection/preview/compressed (Ctrl+C để dừng).", flush=True)

    rclpy.init()
    node = YoloLiveTester(args, shared)
    stop_event = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop_event.set())

    def spin_loop():
        try:
            while rclpy.ok() and not stop_event.is_set():
                rclpy.spin_once(node, timeout_sec=0.05)
        except ExternalShutdownException:
            pass

    spinner = threading.Thread(target=spin_loop, daemon=True)
    spinner.start()

    frames = 0
    last_log = 0.0
    min_period = 1.0 / args.max_fps if args.max_fps > 0 else 0.0
    try:
        while not stop_event.is_set():
            msg = node.pop_image()
            if msg is None:
                time.sleep(0.03)
                continue
            t0 = time.monotonic()
            image = decode_image(msg)
            result = model.predict(
                image, conf=args.conf, iou=args.nms_iou, imgsz=SHAPE,
                retina_masks=True, device="cpu", verbose=False)[0]
            inf_ms = (time.monotonic() - t0) * 1000.0
            boxes = result.boxes.xyxy.cpu().numpy()
            classes = result.boxes.cls.cpu().numpy()
            confidences = result.boxes.conf.cpu().numpy()
            masks_np = result.masks.data.cpu().numpy() if result.masks is not None else None
            scene = evaluate_loaded_pallet_scene(
                boxes, classes, confidences, result.names,
                require_cargo=True, require_green=True,
                image_bgr=image, masks=masks_np)
            frames += 1
            annotated = annotate_frame(image, boxes, classes, confidences, result.names, scene, inf_ms)
            ok, jpeg = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                jpg_bytes = jpeg.tobytes()
                status_payload = dict(
                    frames=frames,
                    accepted=scene["accepted"],
                    rejection_code=scene["rejection_code"],
                    rejection_reason=scene["rejection_reason"],
                    pallet_count=scene["pallet_count"],
                    box_count=scene["box_count"],
                    loaded_pallet_count=scene["loaded_pallet_count"],
                    green_pallet_count=scene["green_pallet_count"],
                    green_loaded_pallet_count=scene["green_loaded_pallet_count"],
                    inference_ms=round(inf_ms, 1),
                    detections=[
                        dict(class_name=d["class_name"], confidence=round(d["confidence"], 3),
                             bbox_xyxy=[round(v, 1) for v in d["bbox_xyxy"]],
                             has_cargo=d.get("has_cargo", False) if d["role"] == "pallet" else None,
                             color=d.get("color") if d["role"] == "pallet" else None,
                             green_ratio=d.get("green_ratio") if d["role"] == "pallet" else None)
                        for d in scene["all_detections"] if d["qualified"]
                    ],
                )
                shared.update(jpg_bytes, status_payload)
                if node.preview_pub.get_subscription_count():
                    node.preview_pub.publish(CompressedImage(
                        header=msg.header, format="jpeg", data=jpg_bytes))
            now = time.monotonic()
            if now - last_log >= 1.0:
                last_log = now
                det_txt = ", ".join(
                    f"{d['class_name']}({d['confidence']*100:.0f}%)"
                    for d in scene["all_detections"]
                ) or "không có vật thể"
                verdict = "CHẤP NHẬN (PALLET CÓ HÀNG)" if scene["accepted"] else f"TỪ CHỐI [{scene['rejection_code']}]"
                print(f"[#{frames}] {verdict} | {det_txt} | {inf_ms:.0f} ms", flush=True)
            rem = min_period - (time.monotonic() - t0)
            if rem > 0:
                stop_event.wait(rem)
    finally:
        stop_event.set()
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
