#!/usr/bin/env python3
"""Laptop ROS 2 Monitor UI for live RGB, YOLO green loaded-pallet verdict, and RViz2.

Runs on the laptop (zero extra load on Raspberry Pi 5):
  - Live RGB via direct HTTP/TCP MJPEG from Pi 5 (zero ROS 2 FastDDS traffic)
  - YOLO annotated preview + verdict via /pallet/detection/preview/compressed & /pallet/recognition/status
  - Live RViz2 3D viewport auto-captured directly from the inner RViz2 X11 render window
Supports recording 3 separate video files simultaneously (RGB, YOLO, RViz) or individually.
"""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import re
import signal
import subprocess
import threading
import time
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


HTML_PAGE = r"""<!doctype html>
<html lang="vi">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>AMR Monitor — RGB, YOLO &amp; RViz2</title>
  <style>
    :root {
      --bg: #0f172a;
      --panel: #1e293b;
      --border: #334155;
      --text: #f1f5f9;
      --muted: #94a3b8;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0; padding: 14px 18px 28px;
      background: var(--bg); color: var(--text);
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    }
    .wrap { max-width: 1420px; margin: 0 auto; }

    /* Top control toolbar */
    .toolbar {
      display: flex; flex-wrap: wrap; align-items: center; gap: 8px;
      background: var(--panel); border: 1px solid var(--border);
      border-radius: 10px; padding: 10px 14px; margin-bottom: 12px;
    }
    .title {
      font-weight: 700; font-size: 15px; margin-right: auto;
      display: flex; align-items: center; gap: 8px;
    }
    .dot {
      width: 10px; height: 10px; border-radius: 50%;
      background: #64748b; display: inline-block;
    }
    .dot.live { background: #22c55e; box-shadow: 0 0 8px #22c55e; }
    .btn {
      border: 1px solid #475569; background: #0f172a; color: #f8fafc;
      padding: 7px 13px; border-radius: 8px; cursor: pointer;
      font-size: 13px; font-weight: 600; display: inline-flex;
      align-items: center; gap: 6px; transition: background 0.15s, border-color 0.15s;
    }
    .btn:hover:not(:disabled) { background: #334155; border-color: #94a3b8; }
    .btn:disabled { opacity: 0.45; cursor: not-allowed; }
    .btn.rec-all { border-color: #ef4444; background: #7f1d1d; color: #fee2e2; }
    .btn.rec-all:hover:not(:disabled) { background: #991b1b; }
    .btn.rec-mini {
      border-color: #64748b; background: #0f172a; color: #f1f5f9;
      padding: 4px 10px; font-size: 12px;
    }
    .btn.rec-mini:hover:not(:disabled) { background: #334155; border-color: #cbd5e1; }
    .btn.rec-rviz { border-color: #a855f7; background: #581c87; color: #f3e8ff; padding: 4px 10px; font-size: 12px; }
    .btn.rec-rviz:hover:not(:disabled) { background: #6b21a8; }
    .btn.rec-stop { border-color: #f59e0b; background: #78350f; color: #fef3c7; }
    .btn.rec-stop:hover:not(:disabled) { background: #92400e; }
    .btn.snap { border-color: #38bdf8; background: #0c4a6e; color: #e0f2fe; }
    .btn.snap:hover:not(:disabled) { background: #075985; }
    .rec-pill {
      display: none; align-items: center; gap: 6px;
      background: #dc2626; color: #fff; font-weight: 700; font-size: 13px;
      padding: 6px 11px; border-radius: 999px;
      animation: pulse 1.2s infinite;
    }
    .rec-pill.active { display: inline-flex; }
    @keyframes pulse { 0%, 100% { opacity: 1; } 50% { opacity: 0.55; } }

    /* Vietnamese verdict banner */
    .badge {
      padding: 12px 16px; border-radius: 10px; font-weight: 700;
      font-size: 17px; margin-bottom: 12px;
      display: flex; align-items: center; justify-content: space-between; gap: 12px;
    }
    .badge.ok { background: #14532d; border: 2px solid #22c55e; color: #dcfce7; }
    .badge.rej { background: #7f1d1d; border: 2px solid #ef4444; color: #fee2e2; }
    .badge.wait { background: #1f2937; border: 2px solid #64748b; color: #e2e8f0; }
    .lock-pill {
      font-size: 12px; font-weight: 700; padding: 4px 10px;
      border-radius: 999px; white-space: nowrap;
      background: rgba(255,255,255,0.16); color: #fff;
    }

    /* 2-column top grid + full-width RViz below */
    .grid {
      display: grid; grid-template-columns: 1fr 1fr; gap: 14px;
    }
    @media (max-width: 960px) { .grid { grid-template-columns: 1fr; } }
    .card {
      background: var(--panel); border: 1px solid var(--border);
      border-radius: 12px; overflow: hidden; display: flex; flex-direction: column;
    }
    .card.full-width {
      grid-column: 1 / -1;
    }
    .card-head {
      padding: 9px 14px; border-bottom: 1px solid var(--border);
      display: flex; align-items: center; justify-content: space-between; gap: 10px;
      font-size: 14px; font-weight: 700;
    }
    .head-right {
      display: flex; align-items: center; gap: 10px;
    }
    .card-meta { font-size: 12px; font-weight: 500; color: var(--muted); }
    .frame-box {
      position: relative; background: #020617; aspect-ratio: 4 / 3;
      display: flex; align-items: center; justify-content: center;
    }
    .frame-box.rviz-box {
      aspect-ratio: 1368 / 1087;
      max-height: 85vh;
    }
    .frame-box img {
      width: 100%; height: 100%; object-fit: contain; display: block;
    }
    .placeholder {
      position: absolute; inset: 0; display: flex; flex-direction: column;
      align-items: center; justify-content: center; gap: 6px;
      color: #94a3b8; font-size: 14px; text-align: center; padding: 16px;
      pointer-events: none;
    }
    .placeholder.hidden { display: none; }

    .toast {
      position: fixed; right: 18px; bottom: 18px; background: #0ea5e9; color: #082f49;
      font-weight: 700; font-size: 13px; padding: 10px 14px; border-radius: 10px;
      box-shadow: 0 10px 24px rgba(0,0,0,0.4); opacity: 0; transform: translateY(10px);
      transition: all 0.2s; pointer-events: none; z-index: 50;
    }
    .toast.show { opacity: 1; transform: translateY(0); }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="toolbar">
      <div class="title">
        <span id="connDot" class="dot"></span>
        <span>AMR Monitor — RGB, YOLO &amp; RViz2</span>
      </div>
      <span id="recPill" class="rec-pill">● REC <span id="recTimer">00:00</span></span>
      <button id="btnRecAll" class="btn rec-all" onclick="startRecording(['rgb','yolo','rviz'])">⏺ Quay 3 video riêng</button>
      <button class="btn snap" onclick="saveYoloSnapshot()">📷 Chụp YOLO</button>
      <button id="btnStopRec" class="btn rec-stop" onclick="stopRecording()" disabled>⏹ Dừng quay</button>
    </div>

    <div id="badge" class="badge wait">
      <span id="badgeText">Đang chờ dữ liệu từ Pi 5 (mở run_r3_live_trial.sh để bắt đầu)...</span>
      <span id="lockPill" class="lock-pill">CHỜ KẾT NỐI</span>
    </div>

    <div class="grid">
      <div class="card">
        <div class="card-head">
          <span>Camera RGB trực tiếp (Live)</span>
          <div class="head-right">
            <span id="rgbMeta" class="card-meta">Chưa có khung hình</span>
            <button id="btnRecRgb" class="btn rec-mini" onclick="startRecording(['rgb'])">⏺ Quay RGB</button>
          </div>
        </div>
        <div class="frame-box">
          <img id="imgRgb" src="/rgb.mjpg" alt="RGB Live" />
          <div id="phRgb" class="placeholder">
            <div>Đang chờ luồng RGB trực tiếp từ Pi 5 (http://10.140.72.50:8087)...</div>
          </div>
        </div>
      </div>

      <div class="card">
        <div class="card-head">
          <span>Nhận diện YOLO &amp; Chốt kết quả (Pallet xanh + Box)</span>
          <div class="head-right">
            <span id="yoloMeta" class="card-meta">Chờ xe tới A để nhận diện</span>
            <button id="btnRecYolo" class="btn rec-mini" onclick="startRecording(['yolo'])">⏺ Quay YOLO</button>
          </div>
        </div>
        <div class="frame-box">
          <img id="imgYolo" src="/yolo.mjpg" alt="YOLO Recognition" />
          <div id="phYolo" class="placeholder">
            <div>Khung nhận diện YOLO sẽ tự hiện khi xe vào pha nhận diện tại A<br/>và giữ nguyên ảnh kết quả đã chốt khi xe đi lấy / giao hàng.</div>
          </div>
        </div>
      </div>

      <div class="card full-width">
        <div class="card-head">
          <span>RViz2 trực tiếp (Vùng bản đồ A ↔ D)</span>
          <div class="head-right">
            <span id="rvizMeta" class="card-meta">Đang tìm cửa sổ RViz2 trên laptop...</span>
            <button id="btnRecRviz" class="btn rec-rviz" onclick="startRecording(['rviz'])">⏺ Quay RViz</button>
          </div>
        </div>
        <div class="frame-box rviz-box">
          <img id="imgRviz" src="/rviz.mjpg" alt="RViz2 Live" />
          <div id="phRviz" class="placeholder">
            <div>Đang chờ mở cửa sổ RViz2 trên laptop (tự động bắt đúng vùng bản đồ RViz2, không thu nhỏ).</div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <canvas id="canvasRgb" style="display:none;"></canvas>
  <canvas id="canvasYolo" style="display:none;"></canvas>
  <canvas id="canvasRviz" style="display:none;"></canvas>
  <div id="toast" class="toast"></div>

  <script>
    let lastStatus = {
      verdict: "WAITING",
      banner_text: "Đang chờ dữ liệu từ Pi 5...",
      pill_text: "CHỜ KẾT NỐI",
      rgb_seq: 0,
      yolo_seq: 0,
      rviz_seq: 0
    };

    const imgRgb = document.getElementById("imgRgb");
    const imgYolo = document.getElementById("imgYolo");
    const imgRviz = document.getElementById("imgRviz");
    const phRgb = document.getElementById("phRgb");
    const phYolo = document.getElementById("phYolo");
    const phRviz = document.getElementById("phRviz");

    function showToast(msg) {
      const t = document.getElementById("toast");
      t.textContent = msg;
      t.classList.add("show");
      setTimeout(() => t.classList.remove("show"), 3600);
    }

    function timestampTag() {
      const d = new Date();
      const p = n => String(n).padStart(2, "0");
      return `${d.getFullYear()}${p(d.getMonth()+1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
    }

    async function pollStatus() {
      try {
        const r = await fetch("/status", {cache: "no-store"});
        const d = await r.json();
        lastStatus = d;

        const dot = document.getElementById("connDot");
        const rgbOnline = d.rgb_seq > 0 && d.rgb_age_s !== null && d.rgb_age_s < 3.0;
        const rvizOnline = d.rviz_seq > 0 && d.rviz_age_s !== null && d.rviz_age_s < 3.0;
        dot.className = (rgbOnline || rvizOnline) ? "dot live" : "dot";

        if (d.rgb_seq > 0) {
          phRgb.classList.add("hidden");
          document.getElementById("rgbMeta").textContent =
            rgbOnline ? `LIVE • ${d.rgb_fps.toFixed(1)} FPS`
                      : `Tạm dừng (${d.rgb_age_s.toFixed(1)}s trước)`;
        }
        if (d.yolo_seq > 0) {
          phYolo.classList.add("hidden");
          document.getElementById("yoloMeta").textContent = d.yolo_meta || "Đang nhận diện";
        }
        if (d.rviz_seq > 0) {
          phRviz.classList.add("hidden");
          document.getElementById("rvizMeta").textContent =
            rvizOnline ? `LIVE • ${d.rviz_fps.toFixed(1)} FPS`
                       : "Cửa sổ RViz2 tạm ẩn hoặc đã đóng";
        }

        const badge = document.getElementById("badge");
        if (d.verdict === "ACCEPT_LIVE" || d.verdict === "ACCEPT_LOCKED") {
          badge.className = "badge ok";
        } else if (d.verdict === "REJECT_LIVE" || d.verdict === "REJECT_LOCKED") {
          badge.className = "badge rej";
        } else {
          badge.className = "badge wait";
        }
        document.getElementById("badgeText").textContent = d.banner_text;
        document.getElementById("lockPill").textContent = d.pill_text;
      } catch (e) {}
      setTimeout(pollStatus, 300);
    }
    pollStatus();

    /* ---------- 3 Independent Client-Side Canvas Recorders ---------- */
    let activeRecorders = [];
    let recDrawTimer = null;
    let recClockTimer = null;
    let recStartedAt = 0;

    function drawBanner(ctx, x, y, w, h, status) {
      let bg = "#1f2937", border = "#64748b", fg = "#e2e8f0";
      if (status.verdict === "ACCEPT_LIVE" || status.verdict === "ACCEPT_LOCKED") {
        bg = "#14532d"; border = "#22c55e"; fg = "#dcfce7";
      } else if (status.verdict === "REJECT_LIVE" || status.verdict === "REJECT_LOCKED") {
        bg = "#7f1d1d"; border = "#ef4444"; fg = "#fee2e2";
      }
      ctx.fillStyle = bg;
      ctx.fillRect(x, y, w, h);
      ctx.strokeStyle = border;
      ctx.lineWidth = 2;
      ctx.strokeRect(x + 1, y + 1, w - 2, h - 2);

      ctx.fillStyle = fg;
      ctx.font = "bold 15px system-ui, sans-serif";
      ctx.textBaseline = "middle";
      const maxW = w - 20;
      let txt = status.banner_text || "";
      while (ctx.measureText(txt).width > maxW && txt.length > 8) {
        txt = txt.slice(0, -2) + "…";
      }
      ctx.fillText(txt, x + 10, y + h / 2);
    }

    function drawContain(ctx, imgEl, x, y, w, h) {
      const iw = imgEl.naturalWidth, ih = imgEl.naturalHeight;
      if (!iw || !ih) return;
      const scale = Math.min(w / iw, h / ih);
      const dw = iw * scale, dh = ih * scale;
      ctx.drawImage(imgEl, x + (w - dw) / 2, y + (h - dh) / 2, dw, dh);
    }

    function renderSingle(kind) {
      if (kind === "rgb") {
        const c = document.getElementById("canvasRgb");
        if (c.width !== 640 || c.height !== 480) { c.width = 640; c.height = 480; }
        const ctx = c.getContext("2d");
        ctx.fillStyle = "#020617";
        ctx.fillRect(0, 0, 640, 480);
        if (lastStatus.rgb_seq > 0 && imgRgb.complete && imgRgb.naturalWidth > 0) {
          try { drawContain(ctx, imgRgb, 0, 0, 640, 480); } catch (e) {}
        } else {
          ctx.fillStyle = "#94a3b8"; ctx.font = "16px system-ui, sans-serif";
          ctx.textAlign = "center"; ctx.fillText("Đang chờ luồng RGB...", 320, 240); ctx.textAlign = "left";
        }
        return c;
      }
      if (kind === "yolo") {
        const c = document.getElementById("canvasYolo");
        if (c.width !== 640 || c.height !== 528) { c.width = 640; c.height = 528; }
        const ctx = c.getContext("2d");
        ctx.fillStyle = "#0f172a";
        ctx.fillRect(0, 0, 640, 528);
        drawBanner(ctx, 0, 0, 640, 44, lastStatus);
        ctx.fillStyle = "#020617";
        ctx.fillRect(0, 48, 640, 480);
        if (lastStatus.yolo_seq > 0 && imgYolo.complete && imgYolo.naturalWidth > 0) {
          try { drawContain(ctx, imgYolo, 0, 48, 640, 480); } catch (e) {}
        } else {
          ctx.fillStyle = "#94a3b8"; ctx.font = "16px system-ui, sans-serif";
          ctx.textAlign = "center"; ctx.fillText("Chờ nhận diện YOLO tại A...", 320, 288); ctx.textAlign = "left";
        }
        return c;
      }
      // rviz: match exact natural viewport aspect ratio (pure zoomed map, no black bars)
      const c = document.getElementById("canvasRviz");
      let rw = 1280, rh = 1016;
      if (imgRviz.complete && imgRviz.naturalWidth > 100 && imgRviz.naturalHeight > 100) {
        const scale = Math.min(1.0, 1280 / imgRviz.naturalWidth);
        rw = Math.max(2, Math.round(imgRviz.naturalWidth * scale / 2) * 2);
        rh = Math.max(2, Math.round(imgRviz.naturalHeight * scale / 2) * 2);
      }
      if (c.width !== rw || c.height !== rh) { c.width = rw; c.height = rh; }
      const ctx = c.getContext("2d");
      ctx.fillStyle = "#020617";
      ctx.fillRect(0, 0, rw, rh);
      if (lastStatus.rviz_seq > 0 && imgRviz.complete && imgRviz.naturalWidth > 0) {
        try { ctx.drawImage(imgRviz, 0, 0, rw, rh); } catch (e) {}
      } else {
        ctx.fillStyle = "#94a3b8"; ctx.font = "18px system-ui, sans-serif";
        ctx.textAlign = "center"; ctx.fillText("Đang chờ cửa sổ RViz2...", rw / 2, rh / 2); ctx.textAlign = "left";
      }
      return c;
    }

    function setRecButtons(recording) {
      document.getElementById("btnRecAll").disabled = recording;
      document.getElementById("btnRecRgb").disabled = recording;
      document.getElementById("btnRecYolo").disabled = recording;
      document.getElementById("btnRecRviz").disabled = recording;
      document.getElementById("btnStopRec").disabled = !recording;
      document.getElementById("recPill").classList.toggle("active", recording);
    }

    function startRecording(kinds) {
      if (activeRecorders.length > 0) return;
      if (typeof MediaRecorder === "undefined") {
        showToast("Trình duyệt không hỗ trợ MediaRecorder.");
        return;
      }
      const candidates = ["video/webm;codecs=vp9", "video/webm;codecs=vp8", "video/webm"];
      const mimeType = candidates.find(m => MediaRecorder.isTypeSupported(m)) || "";
      const tag = timestampTag();

      activeRecorders = kinds.map((kind, idx) => {
        const canvas = renderSingle(kind);
        const stream = canvas.captureStream(15);
        const bps = kind === "rviz" ? 3000000 : 2000000;
        const rec = mimeType ? new MediaRecorder(stream, {mimeType, videoBitsPerSecond: bps})
                             : new MediaRecorder(stream);
        const chunks = [];
        rec.ondataavailable = (ev) => { if (ev.data && ev.data.size > 0) chunks.push(ev.data); };
        rec.onstop = () => {
          const blob = new Blob(chunks, {type: mimeType || "video/webm"});
          const fname = `amr_${kind}_${tag}.webm`;
          // Stagger downloads so Chrome accepts all 3 files cleanly
          setTimeout(() => {
            const url = URL.createObjectURL(blob);
            const a = document.createElement("a");
            a.href = url;
            a.download = fname;
            document.body.appendChild(a);
            a.click();
            a.remove();
            setTimeout(() => URL.revokeObjectURL(url), 5000);
          }, idx * 350);
        };
        rec.start(500);
        return {kind, rec};
      });

      recDrawTimer = setInterval(() => {
        for (const item of activeRecorders) renderSingle(item.kind);
      }, 66);

      recStartedAt = Date.now();
      document.getElementById("recTimer").textContent = "00:00";
      recClockTimer = setInterval(() => {
        const sec = Math.floor((Date.now() - recStartedAt) / 1000);
        const mm = String(Math.floor(sec / 60)).padStart(2, "0");
        const ss = String(sec % 60).padStart(2, "0");
        document.getElementById("recTimer").textContent = `${mm}:${ss}`;
      }, 250);

      setRecButtons(true);
      showToast(kinds.length === 3
        ? "Đang quay đồng thời 3 video riêng (RGB, YOLO, RViz)..."
        : `Đang quay video ${kinds[0].toUpperCase()}...`);
    }

    function stopRecording() {
      if (activeRecorders.length === 0) return;
      clearInterval(recDrawTimer);
      clearInterval(recClockTimer);
      recDrawTimer = null;
      recClockTimer = null;
      const count = activeRecorders.length;
      const toStop = activeRecorders;
      activeRecorders = [];
      for (const item of toStop) {
        if (item.rec.state !== "inactive") item.rec.stop();
      }
      setRecButtons(false);
      showToast(count === 3
        ? "Đã lưu 3 file video riêng (amr_rgb, amr_yolo, amr_rviz) vào Downloads!"
        : "Đã lưu file video vào Downloads!");
    }

    function saveYoloSnapshot() {
      const canvas = renderSingle("yolo");
      const url = canvas.toDataURL("image/png");
      const a = document.createElement("a");
      const fname = `amr_yolo_${timestampTag()}.png`;
      a.href = url;
      a.download = fname;
      document.body.appendChild(a);
      a.click();
      a.remove();
      showToast(`Đã lưu ảnh: ${fname}`);
    }
  </script>
</body>
</html>
""".encode("utf-8")


class FrameChannel:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.last_wall = None
        self.stamps = deque(maxlen=20)

    def push(self, jpeg_bytes: bytes):
        now = time.monotonic()
        with self.cond:
            self.jpeg = jpeg_bytes
            self.seq += 1
            self.last_wall = now
            self.stamps.append(now)
            self.cond.notify_all()

    def fps(self) -> float:
        with self.cond:
            if len(self.stamps) < 2:
                return 0.0
            span = self.stamps[-1] - self.stamps[0]
            return (len(self.stamps) - 1) / span if span > 0 else 0.0

    def age_s(self):
        with self.cond:
            if self.last_wall is None:
                return None
            return max(0.0, time.monotonic() - self.last_wall)


class MonitorState:
    def __init__(self):
        self.rgb = FrameChannel()
        self.yolo = FrameChannel()
        self.rviz = FrameChannel()
        self.lock = threading.Lock()
        self.verdict = "WAITING"
        self.banner_text = "Đang chờ dữ liệu từ Pi 5 (mở run_r3_live_trial.sh để bắt đầu)..."
        self.pill_text = "CHỜ KẾT NỐI"
        self.yolo_meta = "Chờ xe tới A để nhận diện"
        self.last_session = None

    def on_recognition_status(self, raw_json: str):
        try:
            data = json.loads(raw_json)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        scene = data.get("scene_evaluation")
        phase = str(data.get("phase") or "")
        enabled = data.get("enabled")
        session = data.get("session")
        detections = int(data.get("detections") or 0)
        inf_ms = data.get("inference_ms")
        inf_str = f"{float(inf_ms):.1f} ms" if isinstance(inf_ms, (int, float)) else "-"

        with self.lock:
            if session is not None and session != self.last_session and enabled is True:
                self.last_session = session

            if not isinstance(scene, dict) or not scene.get("evaluated_frames"):
                if self.verdict in ("ACCEPT_LOCKED", "REJECT_LOCKED"):
                    return
                if enabled is True:
                    self.verdict = "WAITING"
                    self.banner_text = f"Đang nhận diện pallet tại A (phiên #{session or 1})..."
                    self.pill_text = "ĐANG NHẬN DIỆN"
                    self.yolo_meta = f"LIVE • Phiên #{session or 1}"
                elif phase == "PAUSED":
                    self.verdict = "WAITING"
                    self.banner_text = "Model YOLO đã nạp sẵn; đang chờ xe tới A để nhận diện..."
                    self.pill_text = "SẴN SÀNG TẠI A"
                return

            accepted = bool(scene.get("accepted"))
            pallets = int(scene.get("pallet_count") or 0)
            boxes = int(scene.get("box_count") or 0)
            green_loaded = int(scene.get("green_loaded_pallet_count") or 0)
            loaded = int(scene.get("loaded_pallet_count") or 0)
            req_green = bool(scene.get("require_green", True))
            req_cargo = bool(scene.get("require_cargo", True))
            rej_code = str(scene.get("rejection_code") or "REJECT")
            rej_reason = str(scene.get("rejection_reason") or "Từ chối nhận diện")
            consec_rej = int(scene.get("consecutive_rejected_frames") or 0)

            if accepted:
                is_locked = (enabled is False) or (phase in ("VERIFYING_RGBD", "READY", "STOPPING_YOLO")) or (detections >= 3)
                self.verdict = "ACCEPT_LOCKED" if is_locked else "ACCEPT_LIVE"
                if req_green:
                    self.banner_text = (
                        f"CHẤP NHẬN: PALLET XANH CÓ HÀNG (xanh={green_loaded}/{pallets}, Box={boxes}) — {inf_str}"
                    )
                elif req_cargo:
                    self.banner_text = (
                        f"CHẤP NHẬN: PALLET CÓ HÀNG (có hàng={loaded}/{pallets}, Box={boxes}) — {inf_str}"
                    )
                else:
                    self.banner_text = f"CHẤP NHẬN: PALLET (pallet={pallets}) — {inf_str}"
                if is_locked:
                    self.pill_text = "ĐÃ CHỐT — LẤY & GIAO"
                    self.yolo_meta = f"ĐÃ CHỐT • Phiên #{session or 1}"
                else:
                    self.pill_text = f"ĐANG XÁC NHẬN ({detections}/3)"
                    self.yolo_meta = f"LIVE • {inf_str} • Phiên #{session or 1}"
            else:
                is_locked = (enabled is False) or (consec_rej >= 5)
                self.verdict = "REJECT_LOCKED" if is_locked else "REJECT_LIVE"
                self.banner_text = f"{rej_reason} [{rej_code}] — {inf_str}"
                if is_locked:
                    self.pill_text = "TỪ CHỐI — XE ĐỨNG YÊN"
                    self.yolo_meta = f"TỪ CHỐI • {rej_code}"
                else:
                    self.pill_text = f"ĐANG KIỂM TRA ({consec_rej}/5)"
                    self.yolo_meta = f"LIVE • {inf_str} • {rej_code}"

    def snapshot_status(self):
        with self.lock:
            return dict(
                verdict=self.verdict,
                banner_text=self.banner_text,
                pill_text=self.pill_text,
                yolo_meta=self.yolo_meta,
                rgb_seq=self.rgb.seq,
                rgb_fps=self.rgb.fps(),
                rgb_age_s=self.rgb.age_s(),
                yolo_seq=self.yolo.seq,
                yolo_age_s=self.yolo.age_s(),
                rviz_seq=self.rviz.seq,
                rviz_fps=self.rviz.fps(),
                rviz_age_s=self.rviz.age_s(),
            )


WIN_RE = re.compile(r'^\s*(0x[0-9a-fA-F]+)\s+"([^"]+)":\s+\(([^)]*)\)\s+(\d+)x(\d+)\+')
EXCLUDED_TITLES = ("amr monitor", "chrome", "chromium", "firefox", "visual studio code", "terminal")


def find_rviz_window_id():
    """Prefer the inner RViz2 3D render viewport child window (pure map, no docks/menus)."""
    try:
        out = subprocess.check_output(
            ["xwininfo", "-root", "-tree"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=1.5,
        )
    except Exception:
        return None
    best_viewport = None
    best_viewport_area = 0
    best_main = None
    best_main_area = 0
    for line in out.splitlines():
        m = WIN_RE.match(line)
        if not m:
            continue
        wid, title, cls, w_str, h_str = m.groups()
        low = title.lower()
        cls_low = cls.lower()
        if "mutter-x11-frames" in cls_low:
            continue
        if "rviz" not in low or any(ex in low for ex in EXCLUDED_TITLES):
            continue
        w, h = int(w_str), int(h_str)
        if w < 250 or h < 180:
            continue
        area = w * h
        # The inner Qt/Ogre 3D map viewport is titled strictly "rviz2" with class ("rviz2" "rviz2").
        if low.strip() == "rviz2" and "rviz2" in cls_low:
            if area > best_viewport_area:
                best_viewport_area = area
                best_viewport = wid
        elif area > best_main_area:
            best_main_area = area
            best_main = wid
    return best_viewport or best_main


def start_rviz_capture_thread(state: MonitorState, stop_event: threading.Event, fps: int = 10):
    """Continuously capture the open RViz2 X11 viewport into state.rviz as MJPEG."""
    display = os.environ.get("DISPLAY", ":0")

    def loop():
        while not stop_event.is_set():
            wid = find_rviz_window_id()
            if not wid:
                stop_event.wait(1.0)
                continue
            cmd = [
                "ffmpeg", "-hide_banner", "-loglevel", "error",
                "-f", "x11grab", "-draw_mouse", "0",
                "-window_id", wid,
                "-framerate", str(max(2, int(fps))),
                "-i", display,
                "-vf", "scale='min(1280,iw)':-2",
                "-f", "image2pipe", "-vcodec", "mjpeg", "-q:v", "5", "-",
            ]
            proc = None
            try:
                proc = subprocess.Popen(
                    cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0
                )
                buf = bytearray()
                while not stop_event.is_set():
                    chunk = proc.stdout.read(65536)
                    if not chunk:
                        break
                    buf.extend(chunk)
                    while True:
                        soi = buf.find(b"\xff\xd8")
                        if soi < 0:
                            buf.clear()
                            break
                        if soi > 0:
                            del buf[:soi]
                        eoi = buf.find(b"\xff\xd9", 2)
                        if eoi < 0:
                            if len(buf) > 4_000_000:
                                buf.clear()
                            break
                        frame = bytes(buf[: eoi + 2])
                        del buf[: eoi + 2]
                        state.rviz.push(frame)
            except Exception:
                pass
            finally:
                if proc is not None and proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=1.5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
            stop_event.wait(0.8)

    thread = threading.Thread(target=loop, daemon=True)
    thread.start()
    return thread


def stream_mjpeg(handler: BaseHTTPRequestHandler, channel: FrameChannel):
    handler.send_response(200)
    handler.send_header("Age", "0")
    handler.send_header("Cache-Control", "no-cache, private")
    handler.send_header("Pragma", "no-cache")
    handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
    handler.end_headers()
    last_seq = -1
    try:
        while True:
            with channel.cond:
                channel.cond.wait_for(lambda: channel.seq != last_seq, timeout=1.0)
                if channel.jpeg is None or channel.seq == last_seq:
                    continue
                data = channel.jpeg
                last_seq = channel.seq
            handler.wfile.write(
                b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: "
                + str(len(data)).encode("ascii")
                + b"\r\n\r\n"
                + data
                + b"\r\n"
            )
            handler.wfile.flush()
    except (BrokenPipeError, ConnectionResetError, OSError):
        return


def start_http_server(state: MonitorState, host: str, port: int):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(HTML_PAGE)))
                self.end_headers()
                self.wfile.write(HTML_PAGE)
            elif path == "/status":
                body = json.dumps(state.snapshot_status(), ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/rgb.mjpg":
                stream_mjpeg(self, state.rgb)
            elif path == "/yolo.mjpg":
                stream_mjpeg(self, state.yolo)
            elif path == "/rviz.mjpg":
                stream_mjpeg(self, state.rviz)
            elif path in ("/rgb.jpg", "/yolo.jpg", "/rviz.jpg"):
                ch = {"/rgb.jpg": state.rgb, "/yolo.jpg": state.yolo, "/rviz.jpg": state.rviz}[path]
                with ch.cond:
                    data = ch.jpeg
                if data is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404)

    class ReusableServer(ThreadingHTTPServer):
        allow_reuse_address = True

    server = ReusableServer((host, port), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


def start_rgb_http_pull_thread(state: MonitorState, rgb_url: str, stop_event: threading.Event):
    """Pull MJPEG frames over TCP from Pi 5 so live video never touches ROS 2 FastDDS."""
    def loop():
        while not stop_event.is_set():
            try:
                req = urllib.request.Request(rgb_url, headers={"Cache-Control": "no-cache"})
                with urllib.request.urlopen(req, timeout=4.0) as resp:
                    buf = bytearray()
                    while not stop_event.is_set():
                        chunk = resp.read1(16384)
                        if not chunk:
                            break
                        buf.extend(chunk)
                        while True:
                            soi = buf.find(b"\xff\xd8")
                            if soi < 0:
                                buf.clear()
                                break
                            if soi > 0:
                                del buf[:soi]
                            eoi = buf.find(b"\xff\xd9", 2)
                            if eoi < 0:
                                if len(buf) > 2_000_000:
                                    buf.clear()
                                break
                            frame = bytes(buf[: eoi + 2])
                            del buf[: eoi + 2]
                            state.rgb.push(frame)
            except Exception:
                pass
            stop_event.wait(0.8)

    thread = threading.Thread(target=loop, daemon=True)
    thread.start()
    return thread


class MonitorNode(Node):
    def __init__(self, state: MonitorState, yolo_topic: str, status_topic: str):
        super().__init__("r3_laptop_monitor_ui")
        self.state = state
        img_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(CompressedImage, yolo_topic, self.on_yolo, img_qos)
        self.create_subscription(String, status_topic, self.on_status, status_qos)

    def on_yolo(self, msg: CompressedImage):
        if msg.data:
            self.state.yolo.push(bytes(msg.data))

    def on_status(self, msg: String):
        if msg.data:
            self.state.on_recognition_status(msg.data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8086)
    parser.add_argument("--rgb-url", default=os.environ.get("R3_RGB_URL", "http://10.140.72.50:8087/rgb.mjpg"))
    parser.add_argument("--yolo-topic", default="/pallet/detection/preview/compressed")
    parser.add_argument("--status-topic", default="/pallet/recognition/status")
    parser.add_argument("--rviz-fps", type=int, default=10)
    args = parser.parse_args()

    state = MonitorState()
    stop_event = threading.Event()
    start_rgb_http_pull_thread(state, args.rgb_url, stop_event)
    start_rviz_capture_thread(state, stop_event, fps=args.rviz_fps)
    server = start_http_server(state, args.host, args.port)
    print(f"AMR Monitor UI đang chạy tại: http://{args.host}:{args.port}/", flush=True)
    print(
        f"RGB TCP: {args.rgb_url} | ROS 2: {args.yolo_topic} & {args.status_topic} | RViz2: tự bắt vùng bản đồ",
        flush=True,
    )
    print("Nhấn Ctrl+C để dừng.", flush=True)

    rclpy.init()
    node = MonitorNode(state, args.yolo_topic, args.status_topic)

    def _stop(*_):
        stop_event.set()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_event.set()
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
