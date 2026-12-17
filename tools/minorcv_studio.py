#!/usr/bin/env python3
"""minorCV Studio — OpenMV-IDE-inspired Desktop Host Application.

Zero mandatory third-party dependencies (uses Python stdlib tkinter; optional
pyserial enables live USB-TTL serial connection to STM32H743 hardware).

Features:
  - Real-time canvas rendering for PROTO_CMD_BLOB_REPORT (0x10) &
    PROTO_CMD_LINE_REPORT (0x11) with bounding boxes, centroids, ROI overlay,
    and linear regression vector.
  - Three data sources:
      1. Live Serial Port (COMx / ttyUSBx @ 115200 / 921600 / 2000000 bps)
      2. One-click Renode Simulation Run & Live Telemetry Parse
      3. Built-in 20 FPS Demo Stream (instant preview without hardware)
  - Interactive Fused Pipeline Builder: live sliders for RGB565 thresholds,
    ROI, lens_k1 undistortion, denoise, and morph mode -> auto-generates
    ready-to-run MicroPython script & pushes directly to REPL over UART.
  - CSV telemetry export + headless `--self-test` mode for CI regression.

Usage:
  python tools/minorcv_studio.py              # Launch Desktop GUI
  python tools/minorcv_studio.py --self-test  # Headless verification
"""

import argparse
import csv
import math
import os
import queue
import re
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional

# Reuse shared wire protocol implementation
sys.path.insert(0, str(Path(__file__).resolve().parent))
import proto_parser as pp  # noqa: E402

try:
    import serial  # type: ignore
    import serial.tools.list_ports  # type: ignore
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False


def pack_demo_blob_frame(seq: int, img_w: int, img_h: int, blobs: List[pp.Blob]) -> bytes:
    payload = bytearray(struct.pack(pp.BLOB_HDR_FMT, seq, img_w, img_h, len(blobs)))
    for b in blobs:
        payload.extend(struct.pack(pp.BLOB_ENTRY_FMT, b.x, b.y, b.w, b.h, b.cx, b.cy, b.pixels, b.code))
    hdr = pp.SOF + struct.pack("<BH", pp.CMD_BLOB_REPORT, len(payload))
    crc = pp.crc16_ccitt(hdr + bytes(payload))
    return hdr + bytes(payload) + struct.pack("<H", crc)


def pack_demo_line_frame(seq: int, img_w: int, img_h: int, line: pp.LineReport) -> bytes:
    payload = struct.pack(
        pp.LINE_PAYLOAD_FMT,
        seq, img_w, img_h,
        line.x1, line.y1, line.x2, line.y2,
        line.theta, line.rho, line.magnitude, line.pixels,
    )
    hdr = pp.SOF + struct.pack("<BH", pp.CMD_LINE_REPORT, len(payload))
    crc = pp.crc16_ccitt(hdr + payload)
    return hdr + payload + struct.pack("<H", crc)


def generate_mpy_pipeline_script(
    r_lo: int, r_hi: int,
    g_lo: int, g_hi: int,
    b_lo: int, b_hi: int,
    morph_name: str,
    denoise: bool,
    lens_k1: float,
    use_roi: bool,
    roi_rect: tuple,
    send_uart: bool,
) -> str:
    roi_arg = f", roi={roi_rect}" if use_roi else ""
    k1_arg = f", lens_k1={lens_k1:.2f}" if abs(lens_k1) > 1e-4 else ""
    dn_arg = ", denoise=True" if denoise else ""
    lines = [
        "import csi, image, proto",
        "csi.init()",
        "csi.set_pixformat(csi.RGB565)",
        "csi.set_framesize(csi.QVGA)",
        f"thresholds = [({r_lo}, {r_hi}, {g_lo}, {g_hi}, {b_lo}, {b_hi})]",
        "while True:",
        "    img = csi.snapshot()",
        "    seq = csi.frame_seq()",
        f"    blobs = img.fused_find_blobs(thresholds, morph=image.{morph_name}{dn_arg}{k1_arg}{roi_arg})",
        f"    line = img.get_regression(thresholds{roi_arg})",
    ]
    if send_uart:
        lines.append("    proto.send_blobs(blobs, seq=seq, width=img.width(), height=img.height())")
        lines.append("    if line:")
        lines.append("        proto.send_line(line, seq=seq, width=img.width(), height=img.height())")
    else:
        lines.append("    print(seq, blobs, line)")
    return "\n".join(lines) + "\n"


def run_studio_self_test() -> int:
    # 1. Verify blob & line round-trip pack/parse (QVGA 320x240)
    demo_blobs = [
        pp.Blob(40, 48, 64, 48, 71, 71, 3072, 1),
        pp.Blob(200, 128, 80, 64, 239, 159, 5120, 2),
    ]
    demo_line = pp.LineReport(7, 320, 240, 0, 32, 319, 200, 28, 56, 94, 8192)
    stream = (
        b"\x00\xFFnoise"
        + pack_demo_blob_frame(7, 320, 240, demo_blobs)
        + b"text"
        + pack_demo_line_frame(7, 320, 240, demo_line)
    )
    frames = pp.parse_stream(stream)
    assert len(frames) == 2
    brep = pp.decode_blob_report(frames[0][1])
    lrep = pp.decode_line_report(frames[1][1])
    assert brep is not None and brep.frame_seq == 7 and brep.img_w == 320 and brep.img_h == 240 and len(brep.blobs) == 2
    assert lrep is not None and lrep.frame_seq == 7 and lrep.theta == 28 and lrep.pixels == 8192

    # 2. Verify MicroPython fused pipeline code generator
    script = generate_mpy_pipeline_script(
        200, 255, 0, 50, 0, 50, "MORPH_OPEN", True, -0.15, True, (0, 0, 160, 240), True
    )
    assert "csi.set_framesize(csi.QVGA)" in script
    assert "img.fused_find_blobs(" in script
    assert "image.MORPH_OPEN" in script
    assert "lens_k1=-0.15" in script
    assert "proto.send_blobs(" in script
    assert "proto.send_line(" in script

    # 3. Verify Renode log hex extractor handles Renode timestamp/usart1 prefixes
    renode_sample = (
        "[13:37:54.9452] [INFO] usart1: [host: 3.22s (+0.24ms)|virt: 2.74s (+0.2ms)]     "
        "AA 55 10 2D 00 01 00 00 00 40 01 F0 00 02 28 00 \n"
        "[13:37:54.9455] [INFO] usart1: [host: 3.22s (+0.24ms)|virt: 2.74s (+0.2ms)]     "
        "30 00 40 00 30 00 47 00 47 00 00 0C 00 00 01 00 \n"
        "[13:37:54.9458] [INFO] usart1: [host: 3.22s (+0.24ms)|virt: 2.74s (+0.2ms)]     "
        "C8 00 80 00 50 00 40 00 EF 00 9F 00 00 14 00 00 \n"
        "[13:37:54.9461] [INFO] usart1: [host: 3.22s (+0.24ms)|virt: 2.74s (+0.2ms)]     "
        "02 00 13 2C \n"
    )
    hex_lines = re.findall(r"(?:^|\]\s+)\s*([0-9A-F]{2}(?:\s+[0-9A-F]{2})*)\s*$", renode_sample, flags=re.MULTILINE)
    rframes = pp.parse_stream(bytes.fromhex(" ".join(hex_lines)))
    assert len(rframes) == 1 and rframes[0][0] == pp.CMD_BLOB_REPORT

    # 3b. Verify 33-byte LINE_REPORT dumped 16 bytes/line (1-byte final tail line!) is NOT dropped
    lpkt = pack_demo_line_frame(9, 320, 240, demo_line)
    assert len(lpkt) == 33
    hex_str = lpkt.hex(" ").upper().split()
    line_dump = "\n".join(
        f"[00:00:01.000{i}] [INFO] usart1: [host: 1s|virt: 1s]     " + " ".join(hex_str[i : i + 16])
        for i in range(0, len(hex_str), 16)
    )
    l_hex_lines = re.findall(r"(?:^|\]\s+)\s*([0-9A-F]{2}(?:\s+[0-9A-F]{2})*)\s*$", line_dump, flags=re.MULTILINE)
    lframes = pp.parse_stream(bytes.fromhex(" ".join(l_hex_lines)))
    assert len(lframes) == 1 and lframes[0][0] == pp.CMD_LINE_REPORT

    print("[PASS] Host minorcv_studio.py self-test OK")
    return 0


def launch_gui() -> int:
    import tkinter as tk
    from tkinter import filedialog, messagebox, scrolledtext, ttk

    BG = "#1E1E24"
    PANEL = "#282A36"
    FG = "#F8F8F2"
    ACCENT = "#50FA7B"
    MUTED = "#9EA3B0"
    BLOB_COLORS = {
        1: "#FF5555",
        2: "#50FA7B",
        4: "#8BE9FD",
        8: "#F1FA8C",
    }

    class MinorCVStudioApp:
        def __init__(self, root: tk.Tk):
            self.root = root
            self.root.title("minorCV Studio — STM32H743 Embedded Vision Host")
            self.root.geometry("1180x780")
            self.root.configure(bg=BG)

            self.rx_queue: "queue.Queue[tuple]" = queue.Queue()
            self.serial_obj = None
            self.serial_stop = threading.Event()
            self.demo_running = False
            self.demo_seq = 0

            self.img_w = 320
            self.img_h = 240
            self.last_blobs: List[pp.Blob] = []
            self.last_line: Optional[pp.LineReport] = None
            self.last_seq = 0
            self.pkt_ok = 0
            self.frame_times: List[float] = []
            self.csv_rows: List[list] = []

            self._build_ui()
            self._refresh_script()
            self.root.after(40, self._poll_queue)
            self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        def _build_ui(self):
            style = ttk.Style()
            try:
                style.theme_use("clam")
            except Exception:
                pass

            # --- Top Connection Toolbar ---
            top = tk.Frame(self.root, bg=PANEL, padx=8, pady=6)
            top.pack(fill=tk.X)

            tk.Label(top, text="Serial Port:", bg=PANEL, fg=FG).pack(side=tk.LEFT, padx=(0, 4))
            self.port_var = tk.StringVar(value=self._list_ports()[0])
            self.port_cb = ttk.Combobox(top, textvariable=self.port_var, values=self._list_ports(), width=12)
            self.port_cb.pack(side=tk.LEFT, padx=2)

            tk.Label(top, text="Baud:", bg=PANEL, fg=FG).pack(side=tk.LEFT, padx=(8, 4))
            self.baud_var = tk.StringVar(value="921600")
            ttk.Combobox(top, textvariable=self.baud_var, values=["115200", "460800", "921600", "2000000"], width=9).pack(side=tk.LEFT, padx=2)

            self.conn_btn = tk.Button(top, text="Connect UART", command=self._toggle_serial, bg="#44475A", fg=FG, relief=tk.FLAT, padx=10)
            self.conn_btn.pack(side=tk.LEFT, padx=6)

            tk.Button(top, text="Run Renode", command=self._run_renode, bg="#6272A4", fg=FG, relief=tk.FLAT, padx=10).pack(side=tk.LEFT, padx=4)
            self.demo_btn = tk.Button(top, text="Start Demo Stream", command=self._toggle_demo, bg="#2E7D32", fg=FG, relief=tk.FLAT, padx=10)
            self.demo_btn.pack(side=tk.LEFT, padx=4)
            tk.Button(top, text="Export CSV", command=self._export_csv, bg="#44475A", fg=FG, relief=tk.FLAT, padx=10).pack(side=tk.RIGHT, padx=4)

            # --- Main Split Area ---
            body = tk.Frame(self.root, bg=BG, padx=8, pady=6)
            body.pack(fill=tk.BOTH, expand=True)

            # Left: Vision Canvas + Status Strip
            left = tk.Frame(body, bg=BG)
            left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

            self.canvas_w = 560
            self.canvas_h = 420
            self.canvas = tk.Canvas(left, width=self.canvas_w, height=self.canvas_h, bg="#111218", highlightthickness=1, highlightbackground="#44475A")
            self.canvas.pack(anchor=tk.NW)

            self.status_var = tk.StringVar(value="Idle | Waiting for 0xAA55 frames (Click 'Run Renode' or 'Start Demo Stream')")
            tk.Label(left, textvariable=self.status_var, bg=PANEL, fg=ACCENT, anchor=tk.W, padx=8, pady=4, font=("Consolas", 10)).pack(fill=tk.X, pady=(6, 4))

            # Log / Protocol Hex Monitor
            tk.Label(left, text="Protocol & Firmware Telemetry Log:", bg=BG, fg=MUTED, anchor=tk.W).pack(fill=tk.X)
            self.log_text = scrolledtext.ScrolledText(left, height=11, bg="#14151B", fg="#E6E6E6", font=("Consolas", 9), insertbackground=FG)
            self.log_text.pack(fill=tk.BOTH, expand=True)

            # Right: Interactive Fused Pipeline Builder
            right = tk.Frame(body, bg=PANEL, padx=10, pady=8, width=420)
            right.pack(side=tk.RIGHT, fill=tk.Y)
            right.pack_propagate(False)

            tk.Label(right, text="Fused Pipeline Builder (Single-Pass AXI)", bg=PANEL, fg=ACCENT, font=("Segoe UI", 11, "bold")).pack(anchor=tk.W, pady=(0, 6))

            self.r_lo = tk.IntVar(value=200)
            self.r_hi = tk.IntVar(value=255)
            self.g_lo = tk.IntVar(value=0)
            self.g_hi = tk.IntVar(value=50)
            self.b_lo = tk.IntVar(value=0)
            self.b_hi = tk.IntVar(value=50)
            self.morph_var = tk.StringVar(value="MORPH_ERODE")
            self.denoise_var = tk.BooleanVar(value=False)
            self.k1_var = tk.DoubleVar(value=0.0)
            self.roi_var = tk.BooleanVar(value=False)
            self.send_uart_var = tk.BooleanVar(value=True)

            for label, var, lo, hi in [
                ("R Min", self.r_lo, 0, 255), ("R Max", self.r_hi, 0, 255),
                ("G Min", self.g_lo, 0, 255), ("G Max", self.g_hi, 0, 255),
                ("B Min", self.b_lo, 0, 255), ("B Max", self.b_hi, 0, 255),
            ]:
                row = tk.Frame(right, bg=PANEL)
                row.pack(fill=tk.X, pady=1)
                tk.Label(row, text=label, width=7, anchor=tk.W, bg=PANEL, fg=FG).pack(side=tk.LEFT)
                tk.Scale(row, from_=lo, to=hi, orient=tk.HORIZONTAL, variable=var, command=lambda _e: self._refresh_script(), bg=PANEL, fg=FG, troughcolor="#44475A", highlightthickness=0, showvalue=True, length=280).pack(side=tk.RIGHT, fill=tk.X, expand=True)

            opt_row = tk.Frame(right, bg=PANEL)
            opt_row.pack(fill=tk.X, pady=6)
            tk.Label(opt_row, text="Morph:", bg=PANEL, fg=FG).pack(side=tk.LEFT)
            mcb = ttk.Combobox(opt_row, textvariable=self.morph_var, values=["MORPH_NONE", "MORPH_ERODE", "MORPH_DILATE", "MORPH_OPEN"], width=14, state="readonly")
            mcb.pack(side=tk.LEFT, padx=6)
            mcb.bind("<<ComboboxSelected>>", lambda _e: self._refresh_script())
            tk.Checkbutton(opt_row, text="3x3 Denoise", variable=self.denoise_var, command=self._refresh_script, bg=PANEL, fg=FG, selectcolor="#44475A", activebackground=PANEL).pack(side=tk.LEFT)

            opt_row2 = tk.Frame(right, bg=PANEL)
            opt_row2.pack(fill=tk.X, pady=2)
            tk.Label(opt_row2, text="Lens k1:", bg=PANEL, fg=FG).pack(side=tk.LEFT)
            tk.Scale(opt_row2, from_=-0.30, to=0.30, resolution=0.05, orient=tk.HORIZONTAL, variable=self.k1_var, command=lambda _e: self._refresh_script(), bg=PANEL, fg=FG, troughcolor="#44475A", highlightthickness=0, length=150).pack(side=tk.LEFT, padx=4)
            tk.Checkbutton(opt_row2, text="ROI Overlay", variable=self.roi_var, command=self._refresh_script, bg=PANEL, fg=FG, selectcolor="#44475A", activebackground=PANEL).pack(side=tk.LEFT)

            tk.Label(right, text="Generated MicroPython Script:", bg=PANEL, fg=MUTED, anchor=tk.W).pack(fill=tk.X, pady=(8, 2))
            self.script_box = scrolledtext.ScrolledText(right, height=13, bg="#14151B", fg="#8BE9FD", font=("Consolas", 9), insertbackground=FG)
            self.script_box.pack(fill=tk.BOTH, expand=True)

            btn_row = tk.Frame(right, bg=PANEL)
            btn_row.pack(fill=tk.X, pady=(6, 0))
            tk.Button(btn_row, text="Copy Script", command=self._copy_script, bg="#44475A", fg=FG, relief=tk.FLAT, padx=10).pack(side=tk.LEFT, padx=2)
            tk.Button(btn_row, text="Push to Board REPL", command=self._push_script_uart, bg="#BD93F9", fg="#111", relief=tk.FLAT, padx=10).pack(side=tk.RIGHT, padx=2)

            self._redraw_canvas()

        def _list_ports(self) -> List[str]:
            if HAS_PYSERIAL:
                ports = list(serial.tools.list_ports.comports())
                if ports:
                    def _prio(p):
                        hw = (p.hwid or "").upper()
                        if "1209" in hw and "5301" in hw:
                            return (0, p.device)
                        if "1A86" in hw and "55D3" in hw:
                            return (1, p.device)
                        return (2, p.device)
                    ports.sort(key=_prio)
                    return [p.device for p in ports]
            return ["COM7"]

        def _log(self, msg: str):
            self.log_text.insert(tk.END, msg + "\n")
            self.log_text.see(tk.END)

        def _refresh_script(self):
            script = generate_mpy_pipeline_script(
                self.r_lo.get(), self.r_hi.get(),
                self.g_lo.get(), self.g_hi.get(),
                self.b_lo.get(), self.b_hi.get(),
                self.morph_var.get(),
                self.denoise_var.get(),
                self.k1_var.get(),
                self.roi_var.get(),
                (0, 0, 160, 240),
                self.send_uart_var.get(),
            )
            self.script_box.delete("1.0", tk.END)
            self.script_box.insert("1.0", script)
            self._redraw_canvas()

        def _copy_script(self):
            self.root.clipboard_clear()
            self.root.clipboard_append(self.script_box.get("1.0", tk.END))
            self._log("[Studio] Script copied to clipboard.")

        def _push_script_uart(self):
            if self.serial_obj is None:
                messagebox.showinfo("Not Connected", "Connect to a live STM32H743 UART port first.")
                return
            if getattr(self, "_push_busy", False):
                return
            self._push_busy = True
            code = self.script_box.get("1.0", tk.END)
            ser = self.serial_obj

            def _worker():
                try:
                    ser.write(b"\x03\x03\r")
                    ser.flush()
                    time.sleep(0.25)
                    ser.write(b"\x05")
                    ser.flush()
                    time.sleep(0.12)
                    for line in code.splitlines():
                        raw_line = (line + "\r").encode("utf-8")
                        for off in range(0, len(raw_line), 96):
                            ser.write(raw_line[off : off + 96])
                            ser.flush()
                            time.sleep(0.010)
                    ser.write(b"\x04")
                    ser.flush()
                    self.rx_queue.put(("log", "[Studio] Pushed MicroPython script via Paste-Mode REPL."))
                except Exception as exc:
                    self.rx_queue.put(("log", f"[Studio Push Error] {exc}"))
                finally:
                    self._push_busy = False

            threading.Thread(target=_worker, daemon=True).start()

        def _toggle_serial(self):
            if self.serial_obj is not None:
                self.serial_stop.set()
                try:
                    self.serial_obj.close()
                except Exception:
                    pass
                prev_thread = getattr(self, "_serial_thread", None)
                if prev_thread is not None and prev_thread.is_alive():
                    prev_thread.join(timeout=0.5)
                self._serial_thread = None
                self.serial_obj = None
                self.conn_btn.configure(text="Connect UART")
                self._log("[UART] Disconnected.")
                return

            if not HAS_PYSERIAL:
                messagebox.showwarning("pyserial Missing", "Install pyserial first:\n  pip install pyserial")
                return

            port = self.port_var.get().strip()
            try:
                baud = int(self.baud_var.get())
                if baud <= 0:
                    raise ValueError("baud must be positive")
            except ValueError:
                messagebox.showerror("UART Error", f"Invalid baud rate: {self.baud_var.get()!r}")
                return
            try:
                self.serial_obj = serial.Serial(port, baud, timeout=0.05)
                try:
                    self.serial_obj.set_buffer_size(rx_size=262144, tx_size=16384)
                except Exception:
                    pass
                self.serial_obj.dtr = True
                time.sleep(0.12)
            except Exception as exc:
                messagebox.showerror("UART Error", str(exc))
                return

            self.serial_stop.clear()
            self.conn_btn.configure(text="Disconnect")
            self._log(f"[UART] Connected to {port} @ {baud} bps")
            self._serial_thread = threading.Thread(target=self._serial_worker, daemon=True)
            self._serial_thread.start()

        def _serial_worker(self):
            rx_buf = bytearray()
            ser = self.serial_obj
            while not self.serial_stop.is_set() and ser is not None:
                try:
                    avail = getattr(ser, "in_waiting", 0)
                    chunk = ser.read(avail if avail > 0 else 1)
                except Exception as exc:
                    if not self.serial_stop.is_set():
                        self.rx_queue.put(("uart_drop", str(exc)))
                    break
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                frames, consumed = pp.parse_stream_consume(bytes(rx_buf))
                if frames:
                    for cmd, payload in frames:
                        self.rx_queue.put(("frame", cmd, payload))
                if consumed > 0:
                    del rx_buf[:consumed]
                elif len(rx_buf) > 4096:
                    del rx_buf[:-384]

        def _run_renode(self):
            if getattr(self, "_renode_busy", False):
                return
            self._renode_busy = True
            repo_root = Path(__file__).resolve().parent.parent
            default_renode = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs/Renode-1.17.1/renode_1.17.1-portable/renode.exe"
            renode_cmd = str(default_renode) if default_renode.exists() else "renode"
            self._log("[Renode] Launching sim/run.resc ...")

            def worker():
                try:
                    proc = subprocess.run(
                        [renode_cmd, "--disable-xwt", "--port", "-1", "-e", "include @sim/run.resc; sleep 18; quit"],
                        cwd=str(repo_root),
                        capture_output=True,
                        text=True,
                        encoding="utf-8",
                        errors="replace",
                        timeout=60,
                    )
                    out = proc.stdout + "\n" + proc.stderr
                    if proc.returncode != 0:
                        self.rx_queue.put(("log", f"[Renode Error] exited with code {proc.returncode}"))
                    # Extract printed hex frames from firmware log (including 1-byte tail lines e.g. 33B LINE_REPORT!)
                    hex_lines = re.findall(r"(?:^|\]\s+)\s*([0-9A-F]{2}(?:\s+[0-9A-F]{2})*)\s*$", out, flags=re.MULTILINE)
                    joined_hex = " ".join(hex_lines)
                    if joined_hex:
                        frames = pp.parse_stream(bytes.fromhex(joined_hex))
                        for cmd, payload in frames:
                            self.rx_queue.put(("frame", cmd, payload))
                    for line in out.splitlines():
                        if any(k in line for k in ("[PASS]", "[FAIL]", "FUSED 1-pass", "UNFUSED 3-pass", "Regression:")):
                            self.rx_queue.put(("log", line.split("] ", 2)[-1]))
                except Exception as exc:
                    self.rx_queue.put(("log", f"[Renode Error] {exc}"))
                finally:
                    self._renode_busy = False

            threading.Thread(target=worker, daemon=True).start()

        def _toggle_demo(self):
            self.demo_running = not self.demo_running
            self.demo_btn.configure(text="Stop Demo Stream" if self.demo_running else "Start Demo Stream")
            after_id = getattr(self, "_demo_after_id", None)
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except Exception:
                    pass
                self._demo_after_id = None
            if self.demo_running:
                self._tick_demo()

        def _tick_demo(self):
            self._demo_after_id = None
            if not self.demo_running:
                return
            self.demo_seq += 1
            t = self.demo_seq * 0.12
            b0x = int(40 + 24 * math.sin(t))
            b0y = int(48 + 16 * math.cos(t))
            b1x = int(200 + 20 * math.cos(t * 0.8))
            b1y = int(128 + 20 * math.sin(t * 0.8))
            blobs = [
                pp.Blob(b0x, b0y, 64, 48, b0x + 32, b0y + 24, 3072, 1),
                pp.Blob(b1x, b1y, 80, 64, b1x + 40, b1y + 32, 5120, 2),
            ]
            line = pp.LineReport(self.demo_seq, 320, 240, b0x + 32, b0y + 24, b1x + 40, b1y + 32, 28, 56, 94, 8192)
            for pkt in (pack_demo_blob_frame(self.demo_seq, 320, 240, blobs),
                        pack_demo_line_frame(self.demo_seq, 320, 240, line)):
                for cmd, payload in pp.parse_stream(pkt):
                    self.rx_queue.put(("frame", cmd, payload))
            self._demo_after_id = self.root.after(50, self._tick_demo)

        def _poll_queue(self):
            dirty = False
            processed = 0
            while processed < 64 and not self.rx_queue.empty():
                processed += 1
                item = self.rx_queue.get_nowait()
                if item[0] == "log":
                    self._log(item[1])
                elif item[0] == "uart_drop":
                    if self.serial_obj is not None:
                        try:
                            self.serial_obj.close()
                        except Exception:
                            pass
                        self.serial_obj = None
                    self.conn_btn.configure(text="Connect UART")
                    self._log(f"[UART] Connection lost: {item[1]}")
                elif item[0] == "frame":
                    _, cmd, payload = item
                    now = time.time()
                    if cmd == pp.CMD_BLOB_REPORT:
                        rep = pp.decode_blob_report(payload)
                        if rep is not None:
                            self.pkt_ok += 1
                            self.frame_times.append(now)
                            self.frame_times = [ts for ts in self.frame_times if now - ts <= 1.0]
                            self.img_w = rep.img_w
                            self.img_h = rep.img_h
                            self.last_seq = rep.frame_seq
                            self.last_blobs = rep.blobs
                            for b in rep.blobs:
                                self.csv_rows.append([rep.frame_seq, b.x, b.y, b.w, b.h, b.cx, b.cy, b.pixels, b.code])
                            if len(self.csv_rows) > 20000:
                                del self.csv_rows[: len(self.csv_rows) - 20000]
                            dirty = True
                    elif cmd == pp.CMD_LINE_REPORT:
                        lrep = pp.decode_line_report(payload)
                        if lrep is not None:
                            self.pkt_ok += 1
                            self.frame_times.append(now)
                            self.frame_times = [ts for ts in self.frame_times if now - ts <= 1.0]
                            self.img_w = lrep.img_w
                            self.img_h = lrep.img_h
                            self.last_seq = lrep.frame_seq
                            self.last_line = lrep
                            dirty = True
            if dirty:
                fps = len(self.frame_times)
                self.status_var.set(
                    f"Seq={self.last_seq} | {self.img_w}x{self.img_h} | Blobs={len(self.last_blobs)} | "
                    f"Pkts={self.pkt_ok} | Rate={fps} pkt/s"
                )
                self._redraw_canvas()
            self.root.after(30, self._poll_queue)

        def _redraw_canvas(self):
            c = self.canvas
            c.delete("all")
            sx = self.canvas_w / max(1, self.img_w)
            sy = self.canvas_h / max(1, self.img_h)

            # Coordinate grid (adaptive step for QQQVGA / QVGA / VGA)
            step = 40 if self.img_w >= 320 else 10
            for gx in range(0, self.img_w + 1, step):
                x = gx * sx
                c.create_line(x, 0, x, self.canvas_h, fill="#1E2029")
            for gy in range(0, self.img_h + 1, step):
                y = gy * sy
                c.create_line(0, y, self.canvas_w, y, fill="#1E2029")

            # Optional ROI preview rectangle
            if self.roi_var.get():
                roi_w = self.img_w // 2
                roi_h = self.img_h
                c.create_rectangle(0, 0, roi_w * sx, roi_h * sy, outline="#FFB86C", dash=(4, 3), width=2)
                c.create_text(6, 10, text=f"ROI (0,0,{roi_w},{roi_h})", fill="#FFB86C", anchor=tk.W, font=("Consolas", 9))

            # Draw Blobs
            for idx, b in enumerate(self.last_blobs):
                color = BLOB_COLORS.get(b.code, "#FF79C6")
                x0, y0 = b.x * sx, b.y * sy
                x1, y1 = (b.x + b.w) * sx, (b.y + b.h) * sy
                cx, cy = b.cx * sx, b.cy * sy
                c.create_rectangle(x0, y0, x1, y1, outline=color, width=2)
                c.create_line(cx - 6, cy, cx + 6, cy, fill=color, width=2)
                c.create_line(cx, cy - 6, cx, cy + 6, fill=color, width=2)
                c.create_text(
                    x0 + 3, max(10, y0 - 10),
                    text=f"#{idx} ({b.x},{b.y},{b.w}x{b.h}) {b.pixels}px c={b.code}",
                    fill=color, anchor=tk.W, font=("Consolas", 9, "bold"),
                )

            # Draw Regression Line
            if self.last_line is not None:
                ln = self.last_line
                c.create_line(ln.x1 * sx, ln.y1 * sy, ln.x2 * sx, ln.y2 * sy, fill="#8BE9FD", width=2, dash=(6, 3))
                c.create_text(
                    8, self.canvas_h - 14,
                    text=f"Line: ({ln.x1},{ln.y1})->({ln.x2},{ln.y2}) theta={ln.theta}deg mag={ln.magnitude}%",
                    fill="#8BE9FD", anchor=tk.W, font=("Consolas", 9),
                )

        def _export_csv(self):
            if not self.csv_rows:
                messagebox.showinfo("No Data", "No blob telemetry received yet.")
                return
            path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
            if not path:
                return
            try:
                with open(path, "w", newline="", encoding="utf-8") as f:
                    w = csv.writer(f)
                    w.writerow(["seq", "x", "y", "w", "h", "cx", "cy", "pixels", "code"])
                    w.writerows(self.csv_rows)
                self._log(f"[Studio] Exported {len(self.csv_rows)} rows to {path}")
            except OSError as exc:
                messagebox.showerror("Export Error", f"Failed to write CSV:\n{exc}")

        def _on_close(self):
            self.demo_running = False
            self.serial_stop.set()
            if self.serial_obj is not None:
                try:
                    self.serial_obj.close()
                except Exception:
                    pass
            self.root.destroy()

    root = tk.Tk()
    MinorCVStudioApp(root)
    root.mainloop()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="minorCV Studio Desktop Host Application")
    parser.add_argument("--self-test", action="store_true", help="Run headless verification")
    args = parser.parse_args()
    if args.self_test:
        return run_studio_self_test()
    return launch_gui()


if __name__ == "__main__":
    raise SystemExit(main())
