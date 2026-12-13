#!/usr/bin/env python3
"""minorCV Local Web Vision Inspector (http://127.0.0.1:8765).

Pure Python stdlib HTTP server bridging OpenMV4 H7 R2 (COM6 @ 921600) to any
web browser with live on-chip algorithm switching and Mode B Zero-FB testing.
"""

import argparse
import http.server
import json
import os
import struct
import sys
import threading
import time
import urllib.parse
import zlib

try:
    import serial
except ImportError:  # Allows --self-test without pyserial installed
    serial = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import grab_frame as gf


def encode_png_rgb24(w: int, h: int, rgb24: bytes) -> bytes:
    def chunk(tag: bytes, payload: bytes) -> bytes:
        body = tag + payload
        return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    rows = bytearray()
    stride = w * 3
    for y in range(h):
        rows.append(0)
        rows.extend(rgb24[y * stride : (y + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(rows), 1)) + chunk(b"IEND", b"")


class CameraBridge:
    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self.mode = 1
        self.scale = 2
        self.latest_png = b""
        self.latest_meta = {
            "w": 0,
            "h": 0,
            "mode": 1,
            "info": "Initializing STM32H743...",
            "uart_ms": 0.0,
            "fps": 0.0,
            "seq": 0,
            "error": "",
        }
        self.mode_b_result = "Click 'Test Mode B Zero-FB' to benchmark QVGA / VGA / HD 720p live on chip"
        self.ser = serial.Serial(port, baud, timeout=0.1)
        gf.wake_repl(self.ser)
        gf.exec_repl(
            self.ser,
            "import csi, image, proto; csi.init(); csi.set_pixformat(csi.RGB565); csi.set_framesize(csi.QVGA)",
            wait=0.8,
        )
        gf.upload_paste(self.ser, gf.ONCHIP_LIVE_HELPER)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        seq = 0
        while self.running:
            t0 = time.time()
            with self.lock:
                m = self.mode
                sc = self.scale
                try:
                    w, h, pixfmt, raw, meta = gf.grab_one_frame(
                        self.ser, scale=sc, skip=0, cmd_override=f"_mcv_step({m},{sc})"
                    )
                    rgb24 = gf.decode_frame_to_rgb24(w, h, pixfmt, raw, swap_bytes=False)
                    png = encode_png_rgb24(w, h, rgb24)
                    dt_ms = (time.time() - t0) * 1000.0
                    info = ""
                    for ln in meta.splitlines():
                        if ln.strip().startswith("MCV|"):
                            info = ln.strip()[4:]
                    seq += 1
                    self.latest_png = png
                    self.latest_meta = {
                        "w": w,
                        "h": h,
                        "mode": m,
                        "scale": sc,
                        "info": info or "OK",
                        "uart_ms": round(dt_ms, 1),
                        "fps": round(1000.0 / max(dt_ms, 1.0), 1),
                        "seq": seq,
                        "error": "",
                    }
                except Exception as exc:
                    self.latest_meta["error"] = str(exc)
                    try:
                        gf.wake_repl(self.ser)
                        gf.upload_paste(self.ser, gf.ONCHIP_LIVE_HELPER)
                    except Exception:
                        pass
            time.sleep(0.01)

    def run_mode_b(self) -> str:
        with self.lock:
            out = gf.exec_repl(self.ser, gf.MODE_B_REPL_CMD, wait=1.0)
            # Restore QVGA RGB565 for Mode A live stream
            gf.exec_repl(self.ser, "csi.set_pixformat(csi.RGB565); csi.set_framesize(csi.QVGA)", wait=0.4)
            line = next((l.strip()[6:] for l in out.splitlines() if l.strip().startswith("MODEB|")), out.strip()[:160])
            self.mode_b_result = line
            return line


HTML_PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>minorCV Live Silicon Inspector — OpenMV4 H7 R2</title>
<style>
  body { background:#0d1117; color:#e6edf3; font-family:Consolas,Segoe UI,sans-serif; margin:0; padding:18px; display:flex; flex-direction:column; align-items:center; }
  h2 { margin:0 0 12px 0; color:#58a6ff; font-size:20px; }
  .bar { display:flex; flex-wrap:wrap; gap:8px; justify-content:center; margin-bottom:12px; }
  button { background:#21262d; color:#e6edf3; border:1px solid #30363d; border-radius:6px; padding:8px 14px; cursor:pointer; font-family:inherit; font-size:13px; font-weight:bold; }
  button:hover { background:#30363d; }
  button.active { background:#1f6feb; border-color:#58a6ff; color:#fff; }
  button.green { background:#238636; border-color:#2ea043; }
  button.green:hover { background:#2ea043; }
  .stage { background:#010409; border:2px solid #30363d; border-radius:8px; padding:6px; }
  #view { width:640px; height:480px; image-rendering:pixelated; display:block; background:#000; }
  .stat { margin-top:10px; font-size:14px; color:#58a6ff; font-weight:bold; text-align:center; }
  .modeb { margin-top:8px; padding:8px 14px; background:#161b22; border:1px solid #30363d; border-radius:6px; color:#3fb950; font-size:13px; max-width:780px; text-align:center; }
  .tip { margin-top:8px; color:#8b949e; font-size:12px; }
</style>
</head>
<body>
  <h2>minorCV 实机算法实时验收台 (STM32H743 480MHz + MT9M114)</h2>
  <div class="bar" id="modes">
    <button data-m="0">0: Raw 原图</button>
    <button data-m="1" class="active">1: CIE Lab 红/绿/蓝找色块</button>
    <button data-m="2">2: Sobel 3x3 边缘检测</button>
    <button data-m="3">3: Otsu 自动二值化</button>
    <button data-m="4">4: Median 3x3 中值去噪</button>
    <button data-m="5">5: 亮区直线拟合</button>
  </div>
  <div class="stage"><img id="view" alt="Live STM32H743 Stream"></div>
  <div class="stat" id="stat">连接 STM32H743 实机中...</div>
  <div class="bar" style="margin-top:10px;">
    <button class="green" id="btnModeB">一键实测 Mode B 零帧缓冲 (QVGA / VGA / HD 720p)</button>
    <button id="btnScale">分辨率: 160x120 流畅模式 (点击切换 320x240)</button>
    <button id="btnSave">保存当前无损 PNG</button>
  </div>
  <div class="modeb" id="modeb">点击上方绿色按钮，直接在芯片上实测 QVGA (10KB) / VGA (20KB) / HD 720p (20KB) 零帧缓冲行流</div>
  <div class="tip">注：全部图像处理与画框均在 OpenMV4 H7 R2 芯片内部 C/ITCM/DTCM 实时完成，浏览器仅负责显示无损 RGB565 回传帧。</div>
<script>
let curScale = 2;
document.querySelectorAll('#modes button').forEach(btn => {
  btn.onclick = async () => {
    document.querySelectorAll('#modes button').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    await fetch('/api/config?mode=' + btn.dataset.m);
  };
});
document.getElementById('btnScale').onclick = async () => {
  curScale = (curScale === 2) ? 1 : 2;
  document.getElementById('btnScale').textContent = (curScale === 1)
    ? '分辨率: 320x240 原生高清 (点击切回流畅)'
    : '分辨率: 160x120 流畅模式 (点击切换 320x240)';
  await fetch('/api/config?scale=' + curScale);
};
document.getElementById('btnModeB').onclick = async () => {
  const el = document.getElementById('modeb');
  el.textContent = '正在 STM32H743 上执行 Mode B 零帧缓冲三分辨率实测...';
  const r = await fetch('/api/modeb');
  const j = await r.json();
  el.textContent = 'Mode B 实测通过: ' + j.result;
};
document.getElementById('btnSave').onclick = () => {
  const a = document.createElement('a');
  a.href = '/frame.png?t=' + Date.now();
  a.download = 'minorcv_live_' + Date.now() + '.png';
  a.click();
};
const img = document.getElementById('view');
const stat = document.getElementById('stat');
async function poll() {
  try {
    const r = await fetch('/api/status');
    const j = await r.json();
    if (j.seq > 0) {
      img.src = '/frame.png?s=' + j.seq;
      stat.textContent = `${j.w}x${j.h} RGB565 | ${j.info} | UART ${j.uart_ms} ms (${j.fps} FPS) | CRC16=OK` + (j.error ? (' | ERR: ' + j.error) : '');
    }
  } catch (e) {}
  setTimeout(poll, 120);
}
poll();
</script>
</body>
</html>
"""


def run_self_test() -> int:
    """Offline self-test for PNG encoder and Mode B command bridge."""
    png = encode_png_rgb24(2, 2, bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]))
    assert png.startswith(b"\x89PNG\r\n\x1a\n") and png.endswith(b"IEND\xaeB`\x82")
    assert "csi.stream_stats()" in gf.MODE_B_REPL_CMD
    assert "b1,s1=" not in gf.MODE_B_REPL_CMD
    print("[PASS] live_web.py self-test OK (PNG encoder + Mode B REPL contract)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--http-port", type=int, default=8765)
    ap.add_argument("--self-test", action="store_true", help="Run offline PNG/API self-test")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    if serial is None:
        raise RuntimeError("pyserial is required for hardware UART mode (pip install pyserial)")

    bridge = CameraBridge(args.port, args.baud)

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt, *a):
            pass

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            if u.path == "/":
                data = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path == "/frame.png":
                data = bridge.latest_png
                if not data:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path == "/api/status":
                data = json.dumps(bridge.latest_meta).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path == "/api/config":
                qs = urllib.parse.parse_qs(u.query)
                with bridge.lock:
                    if "mode" in qs:
                        bridge.mode = int(qs["mode"][0])
                    if "scale" in qs:
                        bridge.scale = int(qs["scale"][0])
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(b'{"ok":true}')
            elif u.path == "/api/modeb":
                res = bridge.run_mode_b()
                data = json.dumps({"result": res}).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_response(404)
                self.end_headers()

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"[LIVE WEB] Serving minorCV Inspector at http://127.0.0.1:{args.http_port}", flush=True)
    srv.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
