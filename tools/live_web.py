#!/usr/bin/env python3
"""minorCV Local Web Vision IDE & Silicon Inspector (http://127.0.0.1:8765).

Pure Python stdlib HTTP server bridging OpenMV4 H7 R2 (COM6 @ 921600) to any
web browser with:
  - Live on-chip algorithm switching (Raw / CIE Lab / Sobel / Otsu / Median / Line)
  - Interactive drag-box CIE Lab threshold picker (5th-95th percentile) + live apply
  - MT9M114 manual exposure / AWB lock controls
  - Online Bank 2 Flash main.py & config editor (save / load / clear / reboot / DFU)
  - One-click Mode B Zero-FB benchmark (QVGA / VGA / HD 720p)
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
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


def rgb888_to_lab(r: int, g: int, b: int) -> tuple[int, int, int]:
    """D65 sRGB -> CIE Lab matching lib/imlib/imlib_dtcm.c (L:0..100, a/b:-128..127)."""
    def lin(c: int) -> float:
        v = c / 255.0
        return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4

    rl, gl, bl = lin(r), lin(g), lin(b)
    x = (rl * 0.4124564 + gl * 0.3575761 + bl * 0.1804375) / 0.95047
    y = (rl * 0.2126729 + gl * 0.7151522 + bl * 0.0721750) / 1.00000
    z = (rl * 0.0193339 + gl * 0.1191920 + bl * 0.9503041) / 1.08883

    def f(t: float) -> float:
        return t ** (1.0 / 3.0) if t > 0.008856 else (7.787 * t + 16.0 / 116.0)

    fx, fy, fz = f(x), f(y), f(z)
    l_val = int(round(max(0.0, min(100.0, 116.0 * fy - 16.0))))
    a_val = int(round(max(-128.0, min(127.0, 500.0 * (fx - fy)))))
    b_val = int(round(max(-128.0, min(127.0, 200.0 * (fy - fz)))))
    return l_val, a_val, b_val


def compute_roi_lab_threshold(
    w: int, h: int, rgb24: bytes, x0: int, y0: int, x1: int, y1: int, margin: int = 8
) -> dict:
    """Compute robust 5th-95th percentile CIE Lab threshold tuple for a dragged ROI."""
    rx0 = max(0, min(w - 1, min(x0, x1)))
    rx1 = max(0, min(w - 1, max(x0, x1)))
    ry0 = max(0, min(h - 1, min(y0, y1)))
    ry1 = max(0, min(h - 1, max(y0, y1)))
    ls: list[int] = []
    as_: list[int] = []
    bs: list[int] = []
    for y in range(ry0, ry1 + 1):
        row_off = y * w * 3
        for x in range(rx0, rx1 + 1):
            idx = row_off + x * 3
            lv, av, bv = rgb888_to_lab(rgb24[idx], rgb24[idx + 1], rgb24[idx + 2])
            ls.append(lv)
            as_.append(av)
            bs.append(bv)
    if not ls:
        return {"lab": [20, 85, 22, 127, 8, 127], "pixels": 0}
    ls.sort()
    as_.sort()
    bs.sort()
    n = len(ls)
    lo = int(n * 0.05)
    hi = min(n - 1, int(n * 0.95))
    return {
        "lab": [
            max(0, ls[lo] - margin),
            min(100, ls[hi] + margin),
            max(-128, as_[lo] - margin),
            min(127, as_[hi] + margin),
            max(-128, bs[lo] - margin),
            min(127, bs[hi] + margin),
        ],
        "pixels": n,
        "roi": [rx0, ry0, rx1 - rx0 + 1, ry1 - ry0 + 1],
    }


def extract_marked_output(out: str, begin_tag: str = "MAIN_BEGIN", end_tag: str = "MAIN_END") -> str:
    """Extract body between standalone begin/end marker lines, immune to REPL command echo."""
    lines = out.replace("\r\n", "\n").replace("\r", "\n").split("\n")
    start_idx = -1
    end_idx = -1
    for idx, ln in enumerate(lines):
        if ln == begin_tag and start_idx < 0:
            start_idx = idx + 1
        elif ln == end_tag and start_idx >= 0:
            end_idx = idx
    if start_idx >= 0 and end_idx >= start_idx:
        return "\n".join(lines[start_idx:end_idx])
    return ""


class CameraBridge:
    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._cmd_waiting = 0
        self.mode = 1
        self.scale = 1
        self.use_jpeg = True
        self.jpeg_quality = 75
        self.latest_frame = b""
        self.latest_mime = "image/jpeg"
        self.latest_rgb = b""
        self.latest_rgb_w = 0
        self.latest_rgb_h = 0
        self.latest_rgb_mode = -1
        self._custom_lab_th = None
        self.latest_w = 0
        self.latest_h = 0
        self.latest_meta = {
            "w": 0,
            "h": 0,
            "mode": 1,
            "scale": 1,
            "use_jpeg": 1,
            "info": "Initializing STM32H743...",
            "uart_ms": 0.0,
            "fps": 0.0,
            "seq": 0,
            "error": "",
        }
        self.mode_b_result = "Click 'Test Mode B Zero-FB' to benchmark QVGA / VGA / HD 720p / 960p live on chip"
        self._streaming = False
        self._stream_reader = gf.FrameStreamReader()
        self._pending_ctrl = bytearray()
        self._last_frame_ts = 0.0
        self._fps_ema = 0.0
        self.ser = serial.Serial(port, baud, timeout=0.02)
        try:
            try:
                self.ser.set_buffer_size(rx_size=262144, tx_size=16384)
            except Exception:
                pass
            self.ser.dtr = True
            time.sleep(0.15)
            self._init_board_session()
        except Exception:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            raise
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _reopen_serial(self, wait_s: float = 4.0) -> None:
        self._streaming = False
        self._stream_reader.reset()
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        deadline = time.time() + wait_s
        last_exc: Exception | None = None
        while time.time() < deadline:
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.02)
                try:
                    ser.set_buffer_size(rx_size=262144, tx_size=16384)
                except Exception:
                    pass
                ser.dtr = True
                time.sleep(0.15)
                self.ser = ser
                return
            except Exception as exc:
                last_exc = exc
                time.sleep(0.25)
        if last_exc is not None:
            raise last_exc

    def get_frame_snapshot(self) -> tuple[bytes, str]:
        with self._state_lock:
            return self.latest_frame, self.latest_mime

    def get_meta_snapshot(self) -> dict:
        with self._state_lock:
            return dict(self.latest_meta)

    def _set_error(self, msg: str) -> None:
        with self._state_lock:
            meta = dict(self.latest_meta)
            meta["error"] = msg
            self.latest_meta = meta

    def set_live_config(self, mode: int | None = None, scale: int | None = None, use_jpeg: bool | None = None) -> None:
        # Validate all arguments BEFORE mutating any state or queueing control bytes
        if mode is not None and not (0 <= mode <= 5):
            raise ValueError("mode must be 0..5")
        if scale is not None and scale not in (1, 2):
            raise ValueError("scale must be 1 or 2")
        with self._state_lock:
            if mode is not None:
                self.mode = mode
                self._pending_ctrl.append(ord("0") + mode)
            if scale is not None:
                self.scale = scale
                self._pending_ctrl.append(ord("a") if scale == 1 else ord("b"))
            if use_jpeg is not None:
                self.use_jpeg = bool(use_jpeg)
                self._pending_ctrl.append(ord("j") if self.use_jpeg else ord("r"))

    def _init_board_session(self) -> None:
        self._streaming = False
        self._stream_reader.reset()
        gf.wake_repl(self.ser)
        gf.exec_repl(
            self.ser,
            "import csi, image, proto, storage, machine; csi.init(); csi.set_pixformat(csi.RGB565); csi.set_framesize(csi.QVGA)",
            wait_prompt=True,
            timeout=3.5,
        )
        gf.upload_paste(self.ser, gf.ONCHIP_LIVE_HELPER)
        with self._state_lock:
            custom_lab = self._custom_lab_th
        if custom_lab is not None:
            gf.exec_repl(self.ser, f"_LAB_TH = [{custom_lab!r}]", wait_prompt=True, timeout=2.0)

    def _start_stream_locked(self) -> None:
        with self._state_lock:
            m = self.mode
            sc = self.scale
            use_jpg = self.use_jpeg
            jq = self.jpeg_quality
            self._pending_ctrl.clear()
        self._stream_reader.reset()
        self.ser.read_all()
        cmd = f"_mcv_stream({m},{sc},{jq if use_jpg else 0})\r"
        self.ser.write(cmd.encode("utf-8"))
        self.ser.flush()
        self._streaming = True
        self._last_frame_ts = time.time()

    def _stop_stream_locked(self) -> None:
        if not self._streaming:
            return
        self._streaming = False
        self._stream_reader.reset()
        try:
            self.ser.write(b"\x03")
            self.ser.flush()
            buf = bytearray()
            t0 = time.time()
            got_prompt = False
            while time.time() - t0 < 2.5:
                chunk = gf._read_serial_chunk(self.ser)
                if chunk:
                    buf.extend(chunk)
                    # Wait until MicroPython returns to >>> after MCV_STOP (or a genuine line-start prompt)
                    stop_pos = buf.find(b"MCV_STOP")
                    if stop_pos >= 0 and buf[stop_pos:].rstrip().endswith(b">>>"):
                        got_prompt = True
                        break
                    if stop_pos < 0 and (buf.rstrip().endswith(b"\n>>>") or buf.rstrip().endswith(b"\r>>>")):
                        got_prompt = True
                        break
            if not got_prompt:
                gf.wake_repl(self.ser)
            else:
                self.ser.read_all()
        except Exception:
            try:
                gf.wake_repl(self.ser)
            except Exception:
                pass

    def close(self) -> None:
        self.running = False
        try:
            self.thread.join(timeout=1.5)
        except Exception:
            pass
        with self.lock:
            self._stop_stream_locked()
            try:
                self.ser.close()
            except Exception:
                pass

    def _loop(self) -> None:
        seq = 0
        while self.running:
            with self._state_lock:
                waiting = self._cmd_waiting
            if waiting > 0:
                time.sleep(0.01)
                continue
            with self.lock:
                with self._state_lock:
                    waiting = self._cmd_waiting
                if not self.running or waiting > 0:
                    continue
                try:
                    if not self._streaming:
                        self._start_stream_locked()

                    # Flush any live 1-byte mode/scale/codec switches without tearing down stream
                    ctrl = b""
                    with self._state_lock:
                        if self._pending_ctrl:
                            ctrl = bytes(self._pending_ctrl)
                            self._pending_ctrl.clear()
                        m = self.mode
                        sc = self.scale
                        use_jpg = self.use_jpeg
                    if ctrl:
                        self.ser.write(ctrl)
                        self.ser.flush()

                    t_wait = time.time()
                    kind, w, h, param, payload, meta = self._stream_reader.read_frame(self.ser, timeout=4.0)
                    now = time.time()
                    dt_ms = (now - self._last_frame_ts) * 1000.0 if self._last_frame_ts > 0.0 else (now - t_wait) * 1000.0
                    self._last_frame_ts = now
                    inst_fps = 1000.0 / max(dt_ms, 1.0)
                    self._fps_ema = inst_fps if self._fps_ema <= 0.0 else (0.7 * self._fps_ema + 0.3 * inst_fps)

                    new_rgb = None
                    if kind == "jpeg":
                        frame_bytes = payload
                        mime = "image/jpeg"
                        fmt_label = f"JPEG({len(payload)//1024}KB)"
                        use_jpg = True
                    else:
                        rgb24 = gf.decode_frame_to_rgb24(w, h, param, payload, swap_bytes=False)
                        frame_bytes = encode_png_rgb24(w, h, rgb24)
                        mime = "image/png"
                        fmt_label = "RGB565" if param == 3 else "GRAY"
                        new_rgb = rgb24
                        use_jpg = False

                    info = ""
                    for ln in meta.splitlines():
                        if ln.strip().startswith("MCV|"):
                            info = ln.strip()[4:]
                    seq += 1
                    new_meta = {
                        "w": w,
                        "h": h,
                        "mode": m,
                        "scale": sc,
                        "use_jpeg": 1 if use_jpg else 0,
                        "fmt": fmt_label,
                        "info": info or "OK",
                        "uart_ms": round(dt_ms, 1),
                        "fps": round(self._fps_ema, 1),
                        "seq": seq,
                        "error": "",
                    }
                    with self._state_lock:
                        self.latest_frame = frame_bytes
                        self.latest_mime = mime
                        self.latest_w = w
                        self.latest_h = h
                        if new_rgb is not None:
                            self.latest_rgb = new_rgb
                            self.latest_rgb_w = w
                            self.latest_rgb_h = h
                            self.latest_rgb_mode = m
                        self.latest_meta = new_meta
                except Exception as exc:
                    self._streaming = False
                    self._stream_reader.reset()
                    self._fps_ema = 0.0
                    self._set_error(str(exc))
                    print(f"[LIVE WEB IDE] Frame error (recovering): {exc}", flush=True)
                    try:
                        if serial is not None and isinstance(exc, (serial.SerialException, OSError)):
                            self._reopen_serial(wait_s=4.0)
                        self._init_board_session()
                    except Exception as rec_exc:
                        self._set_error(f"{exc} | recover: {rec_exc}")
                        time.sleep(0.3)

    def _run_locked(self, fn):
        with self._state_lock:
            self._cmd_waiting += 1
        try:
            with self.lock:
                self._stop_stream_locked()
                return fn()
        finally:
            with self._state_lock:
                self._cmd_waiting -= 1

    @staticmethod
    def _check_board_error(out: str, context: str) -> None:
        if "Traceback" in out:
            tb = out[out.find("Traceback"):].strip()
            raise RuntimeError(f"{context}: {tb[:200]}")

    def run_mode_b(self) -> str:
        def _do():
            self.ser.read_all()
            self.ser.write((gf.MODE_B_REPL_CMD + "\r").encode("utf-8"))
            self.ser.flush()
            buf = bytearray()
            t0 = time.time()
            while time.time() - t0 < 6.0:
                chunk = gf._read_serial_chunk(self.ser)
                if chunk:
                    buf.extend(chunk)
                    pos = buf.find(b"\nMODEB|")
                    if pos >= 0 and buf[pos:].rstrip().endswith(b">>>"):
                        break
                    tb = buf.find(b"Traceback")
                    if tb >= 0 and buf[tb:].rstrip().endswith(b">>>"):
                        break
            out = buf.decode("utf-8", errors="replace")
            gf.exec_repl(
                self.ser,
                "csi.set_framesize(csi.QVGA); csi.set_pixformat(csi.RGB565); csi.snapshot()",
                wait_prompt=True,
                timeout=3.5,
            )
            self._check_board_error(out, "Mode B failed")
            line = next((l.strip()[6:] for l in out.splitlines() if l.strip().startswith("MODEB|")), None)
            if not line:
                raise RuntimeError("Mode B timed out or produced no MODEB| output")
            self.mode_b_result = line
            return line
        return self._run_locked(_do)

    def pick_lab_roi(self, x0: int, y0: int, x1: int, y1: int) -> dict:
        def _do():
            with self._state_lock:
                cur_mode = self.mode
                use_jpg = self.use_jpeg
                disp_w = self.latest_w
                disp_h = self.latest_h
                rgb_buf = self.latest_rgb
                rgb_w = self.latest_rgb_w
                rgb_h = self.latest_rgb_h
                rgb_mode = self.latest_rgb_mode
            # Always grab a clean raw RGB565 frame unless we have a fresh lossless Raw (mode 0) buffer
            if (cur_mode != 0 or use_jpg or rgb_mode != 0 or not rgb_buf
                    or rgb_w <= 0 or rgb_h <= 0 or len(rgb_buf) != rgb_w * rgb_h * 3):
                w, h, pixfmt, raw, _ = gf.grab_one_frame(self.ser, scale=2, skip=0)
                rgb24 = gf.decode_frame_to_rgb24(w, h, pixfmt, raw, swap_bytes=False)
                ref_w = disp_w if disp_w > 0 else 320
                ref_h = disp_h if disp_h > 0 else 240
                sx = w / ref_w
                sy = h / ref_h
                return compute_roi_lab_threshold(w, h, rgb24, int(x0 * sx), int(y0 * sy), int(x1 * sx), int(y1 * sy))
            sx = rgb_w / max(disp_w, 1) if disp_w > 0 else 1.0
            sy = rgb_h / max(disp_h, 1) if disp_h > 0 else 1.0
            return compute_roi_lab_threshold(rgb_w, rgb_h, rgb_buf, int(x0 * sx), int(y0 * sy), int(x1 * sx), int(y1 * sy))
        return self._run_locked(_do)

    def apply_lab_threshold(self, lab6: list[int], save_flash: bool = False) -> tuple[list[int], str]:
        if not isinstance(lab6, list) or len(lab6) != 6:
            raise ValueError("lab must be a list of 6 integers [Lmin, Lmax, Amin, Amax, Bmin, Bmax]")
        vals = []
        for v in lab6:
            if isinstance(v, bool) or not isinstance(v, int):
                raise ValueError("lab entries must be integers")
            vals.append(v)
        if not (0 <= vals[0] <= 100 and 0 <= vals[1] <= 100
                and -128 <= vals[2] <= 127 and -128 <= vals[3] <= 127
                and -128 <= vals[4] <= 127 and -128 <= vals[5] <= 127):
            raise ValueError("lab bounds out of range (L:0..100, a/b:-128..127)")
        tup = tuple(vals)
        def _do():
            cmd = f"_LAB_TH = [{tup!r}]"
            if save_flash:
                cfg = json.dumps({"lab": list(tup)})
                cmd += f"; import storage; storage.save_config({cfg!r})"
            out = gf.exec_repl(
                self.ser,
                cmd,
                wait_prompt=True,
                timeout=6.0 if save_flash else 2.0,
            )
            self._check_board_error(out, "apply_lab_threshold failed")
            with self._state_lock:
                self._custom_lab_th = tup
                self.mode = 1
            return list(tup), out.strip()
        return self._run_locked(_do)

    def set_isp(self, ae: bool | None, exposure_us: int | None, awb: bool | None) -> str:
        cmds = []
        if ae is not None:
            if not isinstance(ae, bool):
                raise ValueError("ae must be boolean")
            if ae:
                cmds.append("csi.set_auto_exposure(True)")
            elif exposure_us is not None:
                if isinstance(exposure_us, bool) or not isinstance(exposure_us, int) or not (1 <= exposure_us <= 1000000):
                    raise ValueError("exposure_us must be integer 1..1000000")
                cmds.append(f"csi.set_auto_exposure(False, exposure_us={exposure_us})")
            else:
                cmds.append("csi.set_auto_exposure(False)")
        if awb is not None:
            if not isinstance(awb, bool):
                raise ValueError("awb must be boolean")
            cmds.append(f"csi.set_auto_whitebal({awb!r})")
        if not cmds:
            return "no-op"
        def _do():
            out = gf.exec_repl(self.ser, "; ".join(cmds), wait_prompt=True, timeout=2.5)
            self._check_board_error(out, "set_isp failed")
            return out.strip()
        return self._run_locked(_do)

    def flash_load_main(self) -> str:
        # Split marker strings in command so REPL echo NEVER matches standalone marker lines;
        # require MAIN_END before >>> so scripts containing '>>>' are NEVER truncated!
        cmd = "import storage; print('MAIN_'+'BEGIN'); print(storage.load_main() or ''); print('MAIN_'+'END')"
        out = self._run_locked(
            lambda: gf.exec_repl(self.ser, cmd, wait_prompt=True, timeout=5.0, end_marker=b"\nMAIN_END")
        )
        self._check_board_error(out, "flash_load_main failed")
        return extract_marked_output(out, "MAIN_BEGIN", "MAIN_END")

    def flash_save_main(self, code: str) -> str:
        if not isinstance(code, str) or len(code) == 0:
            raise ValueError("code must be a non-empty string")
        if len(code.encode("utf-8")) > 65536:
            raise ValueError("code exceeds 64 KB Bank 2 Flash main.py limit")
        # Split into short chunk lines so even COM6 921600 UART3 RX ring never overruns
        chunks = [code[i : i + 64] for i in range(0, len(code), 64)]
        paste_lines = ["import storage", "_c = ["]
        for ch in chunks:
            paste_lines.append(f"    {ch!r},")
        paste_lines.append("]")
        paste_lines.append("n = storage.save_main(''.join(_c))")
        paste_lines.append("del _c")
        paste_lines.append("print('SAVED_MAIN|', n)")
        paste_script = "\n".join(paste_lines) + "\n"
        def _do():
            out = gf.upload_paste(self.ser, paste_script, timeout=8.0)
            self._check_board_error(out, "flash_save_main failed")
            if "SAVED_MAIN|" not in out:
                raise RuntimeError("flash_save_main did not confirm SAVED_MAIN|")
            return out.strip()
        return self._run_locked(_do)

    def flash_clear_main(self) -> str:
        def _do():
            out = gf.exec_repl(
                self.ser,
                "import storage; storage.clear_main(); print('CLEARED')",
                wait_prompt=True,
                timeout=6.0,
            )
            self._check_board_error(out, "flash_clear_main failed")
            return out.strip()
        return self._run_locked(_do)

    def board_action(self, action: str) -> str:
        if action not in ("reset", "dfu"):
            raise ValueError(f"unknown board action: {action!r}")
        def _do():
            if action == "reset":
                out = ""
                try:
                    out = gf.exec_repl(self.ser, "import machine; machine.reset()", wait=0.35)
                except Exception:
                    pass
                time.sleep(0.8)
                # Reopen serial handle so single-cable USB CDC (COM7) recovers cleanly after reboot
                # (including interrupting an autostarting Bank 2 main.py via Ctrl-C)
                self._reopen_serial(wait_s=6.0)
                try:
                    self._init_board_session()
                except Exception:
                    time.sleep(0.35)
                    self._init_board_session()
                return out or "reconnected"
            # DFU: pause background reconnect loop before jumping to ROM DFU
            self.running = False
            try:
                return gf.exec_repl(self.ser, "import csi; csi.dfu()", wait=0.3)
            except Exception:
                return "dfu_triggered"
        return self._run_locked(_do)


HTML_PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>minorCV Web IDE & Live Silicon Inspector — OpenMV4 H7 R2</title>
<style>
  body { background:#0d1117; color:#e6edf3; font-family:Consolas,Segoe UI,sans-serif; margin:0; padding:16px; }
  h2 { margin:0 0 12px 0; color:#58a6ff; font-size:20px; text-align:center; }
  .layout { display:flex; flex-wrap:wrap; gap:16px; justify-content:center; align-items:flex-start; max-width:1280px; margin:0 auto; }
  .col { display:flex; flex-direction:column; align-items:center; }
  .panel { background:#161b22; border:1px solid #30363d; border-radius:8px; padding:12px; width:460px; margin-bottom:12px; }
  .panel h3 { margin:0 0 8px 0; font-size:14px; color:#79c0ff; }
  .bar { display:flex; flex-wrap:wrap; gap:6px; justify-content:center; margin-bottom:10px; }
  button { background:#21262d; color:#e6edf3; border:1px solid #30363d; border-radius:6px; padding:6px 11px; cursor:pointer; font-family:inherit; font-size:12px; font-weight:bold; }
  button:hover { background:#30363d; }
  button.active { background:#1f6feb; border-color:#58a6ff; color:#fff; }
  button.green { background:#238636; border-color:#2ea043; }
  button.warn { background:#9e6a03; border-color:#d29922; }
  button.danger { background:#da3633; border-color:#f85149; }
  .stage { position:relative; background:#010409; border:2px solid #30363d; border-radius:8px; padding:4px; user-select:none; }
  #view { width:640px; height:480px; image-rendering:pixelated; display:block; background:#000; cursor:crosshair; }
  #selBox { position:absolute; border:2px dashed #f0e68c; background:rgba(240,230,140,0.15); pointer-events:none; display:none; }
  .stat { margin-top:8px; font-size:13px; color:#58a6ff; font-weight:bold; text-align:center; }
  .modeb { margin-top:8px; padding:8px 12px; background:#161b22; border:1px solid #30363d; border-radius:6px; color:#3fb950; font-size:12px; max-width:650px; text-align:center; }
  .lab-grid { display:grid; grid-template-columns:repeat(6, 1fr); gap:6px; margin-bottom:8px; }
  .lab-grid label { font-size:11px; color:#8b949e; display:flex; flex-direction:column; gap:2px; }
  input[type=number] { background:#0d1117; color:#e6edf3; border:1px solid #30363d; border-radius:4px; padding:4px; font-family:inherit; width:100%; box-sizing:border-box; }
  textarea { width:100%; height:220px; background:#0d1117; color:#c9d1d9; border:1px solid #30363d; border-radius:6px; padding:8px; font-family:Consolas,monospace; font-size:12px; box-sizing:border-box; resize:vertical; }
  .msg { font-size:12px; color:#3fb950; margin-top:6px; word-break:break-all; }
  .tip { margin-top:6px; color:#8b949e; font-size:11px; }
</style>
</head>
<body>
  <h2>minorCV Web IDE & 实机验收台 (STM32H743 480MHz + MT9M114 + Bank2 Flash)</h2>
  <div class="layout">
    <div class="col">
      <div class="bar" id="modes">
        <button data-m="0">0: Raw</button>
        <button data-m="1" class="active">1: CIE Lab 色块</button>
        <button data-m="2">2: Sobel 边缘</button>
        <button data-m="3">3: Otsu 二值</button>
        <button data-m="4">4: Median 去噪</button>
        <button data-m="5">5: 直线拟合</button>
      </div>
      <div class="stage" id="stage">
        <img id="view" draggable="false" alt="Live STM32H743 Stream">
        <div id="selBox"></div>
      </div>
      <div class="stat" id="stat">连接 STM32H743 实机中...</div>
      <div class="bar" style="margin-top:8px;">
        <button class="green" id="btnModeB">实测 Mode B 零帧缓冲 (QVGA/VGA/720p/960p)</button>
        <button class="active" id="btnCodec">高速 JPEG 流 (切无损 RGB565)</button>
        <button id="btnScale">分辨率: 320x240 (切 160x120)</button>
        <button id="btnSave">保存图像</button>
      </div>
      <div class="modeb" id="modeb">在画面上用鼠标拖框即可自动提取 CIE Lab 阈值；点击绿色按钮可实测 QVGA/VGA/720p/960p 零帧缓冲</div>
    </div>

    <div class="col">
      <div class="panel">
        <h3>1. 交互式 CIE Lab 框选取色器（鼠标在左侧画面拖框）</h3>
        <div class="lab-grid">
          <label>L min<input type="number" id="l0" value="20"></label>
          <label>L max<input type="number" id="l1" value="85"></label>
          <label>A min<input type="number" id="a0" value="22"></label>
          <label>A max<input type="number" id="a1" value="127"></label>
          <label>B min<input type="number" id="b0" value="8"></label>
          <label>B max<input type="number" id="b1" value="127"></label>
        </div>
        <div class="bar" style="justify-content:flex-start; margin-bottom:0;">
          <button class="active" id="btnApplyLab">实时下发阈值</button>
          <button class="green" id="btnSaveLab">下发并存入 Bank2 Flash 配置</button>
        </div>
        <div class="msg" id="labMsg">提示：拖动框选目标物体，自动计算 5%–95% 分位 CIE Lab 区间</div>
      </div>

      <div class="panel">
        <h3>2. MT9M114 传感器曝光与白平衡锁定</h3>
        <div class="bar" style="justify-content:flex-start; align-items:center; margin-bottom:4px;">
          <button id="btnAeAuto">AE 自动</button>
          <button class="warn" id="btnAeManual">AE 手动锁定</button>
          <input type="number" id="expUs" value="5000" style="width:82px;" title="曝光微秒"> <span style="font-size:12px;">μs</span>
          <button id="btnAwbOn">AWB 开</button>
          <button class="warn" id="btnAwbOff">AWB 锁定</button>
        </div>
        <div class="msg" id="ispMsg">激光打靶/固定光照场景建议关闭 AE 与 AWB</div>
      </div>

      <div class="panel">
        <h3>3. Bank 2 Flash 脱机脚本 main.py（上电自动运行）</h3>
        <textarea id="codeArea">import csi, image, lcd, time, machine
csi.init()
csi.set_pixformat(csi.RGB565)
csi.set_framesize(csi.QVGA)
lcd.init(rotation=2)
led = machine.LED(2)
while True:
    img = csi.snapshot()
    lcd.display(img)
    led.toggle()
</textarea>
        <div class="bar" style="justify-content:flex-start; margin-top:8px; margin-bottom:0;">
          <button id="btnLoadMain">读取板端</button>
          <button class="green" id="btnSaveMain">烧录到 Bank2 Flash</button>
          <button class="warn" id="btnClearMain">清空自启</button>
          <button id="btnReset">软重启</button>
          <button class="danger" id="btnDfu">进入 DFU</button>
        </div>
        <div class="msg" id="flashMsg"></div>
      </div>
    </div>
  </div>
<script>
let curScale = 1, useJpeg = 1, frameW = 320, frameH = 240;
document.querySelectorAll('#modes button').forEach(btn => {
  btn.onclick = async () => {
    document.querySelectorAll('#modes button').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    await fetch('/api/config?mode=' + btn.dataset.m);
  };
});
document.getElementById('btnCodec').onclick = async () => {
  useJpeg = useJpeg ? 0 : 1;
  document.getElementById('btnCodec').textContent = useJpeg
    ? '高速 JPEG 流 (切无损 RGB565)' : '无损 RGB565 流 (切高速 JPEG)';
  document.getElementById('btnCodec').classList.toggle('active', !!useJpeg);
  await fetch('/api/config?jpeg=' + useJpeg);
};
document.getElementById('btnScale').onclick = async () => {
  curScale = (curScale === 2) ? 1 : 2;
  document.getElementById('btnScale').textContent = (curScale === 1)
    ? '分辨率: 320x240 (切 160x120)' : '分辨率: 160x120 (切 320x240)';
  await fetch('/api/config?scale=' + curScale);
};
document.getElementById('btnModeB').onclick = async () => {
  const el = document.getElementById('modeb');
  el.textContent = '正在 STM32H743 上执行 Mode B 零帧缓冲四分辨率实测 (QVGA/VGA/720p/960p)...';
  try {
    const r = await fetch('/api/modeb');
    const j = await r.json();
    el.textContent = j.error ? ('Mode B 异常: ' + j.error) : ('Mode B 实测通过: ' + j.result);
  } catch (e) {
    el.textContent = 'Mode B 请求失败: ' + e;
  }
};
document.getElementById('btnSave').onclick = () => {
  window.location.href = '/frame.download?t=' + Date.now();
};

// Drag-box interactive CIE Lab color picker
const view = document.getElementById('view');
const selBox = document.getElementById('selBox');
let dragging = false, sx = 0, sy = 0;
view.onmousedown = (e) => {
  if (e.button !== 0) return;
  const rect = view.getBoundingClientRect();
  dragging = true; sx = e.clientX - rect.left; sy = e.clientY - rect.top;
  selBox.style.display = 'block'; selBox.style.left = (sx+4)+'px'; selBox.style.top = (sy+4)+'px';
  selBox.style.width = '0px'; selBox.style.height = '0px';
};
window.onmousemove = (e) => {
  if (!dragging) return;
  const rect = view.getBoundingClientRect();
  const cx = Math.max(0, Math.min(rect.width, e.clientX - rect.left));
  const cy = Math.max(0, Math.min(rect.height, e.clientY - rect.top));
  selBox.style.left = (Math.min(sx, cx) + 4) + 'px';
  selBox.style.top  = (Math.min(sy, cy) + 4) + 'px';
  selBox.style.width  = Math.abs(cx - sx) + 'px';
  selBox.style.height = Math.abs(cy - sy) + 'px';
};
window.onmouseup = async (e) => {
  if (!dragging) return;
  dragging = false;
  const rect = view.getBoundingClientRect();
  const cx = Math.max(0, Math.min(rect.width, e.clientX - rect.left));
  const cy = Math.max(0, Math.min(rect.height, e.clientY - rect.top));
  if (Math.abs(cx - sx) < 4 || Math.abs(cy - sy) < 4) {
    selBox.style.display = 'none';
    return;
  }
  const x0 = Math.round(sx * frameW / rect.width), y0 = Math.round(sy * frameH / rect.height);
  const x1 = Math.round(cx * frameW / rect.width), y1 = Math.round(cy * frameH / rect.height);
  document.getElementById('labMsg').textContent = '正在采集精准 RGB565 帧计算 CIE Lab...';
  try {
    const r = await fetch(`/api/pick_lab?x0=${x0}&y0=${y0}&x1=${x1}&y1=${y1}`);
    const j = await r.json();
    if (j.error) {
      document.getElementById('labMsg').textContent = '框选取色异常: ' + j.error;
    } else if (j.lab) {
      ['l0','l1','a0','a1','b0','b1'].forEach((id, i) => document.getElementById(id).value = j.lab[i]);
      document.getElementById('labMsg').textContent = `框选 ${j.pixels} px -> Lab = (${j.lab.join(', ')})`;
    }
  } catch (err) {
    document.getElementById('labMsg').textContent = '框选取色请求失败: ' + err;
  }
};

function readLab() { return ['l0','l1','a0','a1','b0','b1'].map(id => parseInt(document.getElementById(id).value, 10)); }
async function apiJson(url, opts) {
  const r = await fetch(url, opts);
  const j = await r.json();
  if (!r.ok || j.error) throw new Error(j.error || ('HTTP ' + r.status));
  return j;
}
document.getElementById('btnApplyLab').onclick = async () => {
  try {
    const j = await apiJson('/api/lab', { method:'POST', body: JSON.stringify({ lab: readLab(), save: false }) });
    document.querySelectorAll('#modes button').forEach(b => b.classList.toggle('active', b.dataset.m === '1'));
    document.getElementById('labMsg').textContent = '已下发实时 Lab 阈值: ' + JSON.stringify(j.lab);
  } catch (e) { document.getElementById('labMsg').textContent = '下发失败: ' + e.message; }
};
document.getElementById('btnSaveLab').onclick = async () => {
  document.getElementById('labMsg').textContent = '正在下发并擦写 Bank2 配置扇区...';
  try {
    const j = await apiJson('/api/lab', { method:'POST', body: JSON.stringify({ lab: readLab(), save: true }) });
    document.querySelectorAll('#modes button').forEach(b => b.classList.toggle('active', b.dataset.m === '1'));
    document.getElementById('labMsg').textContent = '已下发并存入 Bank2 Flash: ' + JSON.stringify(j.lab);
  } catch (e) { document.getElementById('labMsg').textContent = '保存失败: ' + e.message; }
};
document.getElementById('btnAeAuto').onclick = async () => {
  try {
    await apiJson('/api/isp', { method:'POST', body: JSON.stringify({ ae: true }) });
    document.getElementById('ispMsg').textContent = 'AE 已恢复自动';
  } catch (e) { document.getElementById('ispMsg').textContent = '设置失败: ' + e.message; }
};
document.getElementById('btnAeManual').onclick = async () => {
  const us = parseInt(document.getElementById('expUs').value, 10);
  if (Number.isNaN(us) || us < 1) {
    document.getElementById('ispMsg').textContent = '请输入有效曝光微秒值 (>=1)';
    return;
  }
  try {
    await apiJson('/api/isp', { method:'POST', body: JSON.stringify({ ae: false, exposure_us: us }) });
    document.getElementById('ispMsg').textContent = `AE 已手动锁定为 ${us} us`;
  } catch (e) { document.getElementById('ispMsg').textContent = '设置失败: ' + e.message; }
};
document.getElementById('btnAwbOn').onclick = async () => {
  try {
    await apiJson('/api/isp', { method:'POST', body: JSON.stringify({ awb: true }) });
    document.getElementById('ispMsg').textContent = 'AWB 自动白平衡已开启';
  } catch (e) { document.getElementById('ispMsg').textContent = '设置失败: ' + e.message; }
};
document.getElementById('btnAwbOff').onclick = async () => {
  try {
    await apiJson('/api/isp', { method:'POST', body: JSON.stringify({ awb: false }) });
    document.getElementById('ispMsg').textContent = 'AWB 白平衡已锁定';
  } catch (e) { document.getElementById('ispMsg').textContent = '设置失败: ' + e.message; }
};
document.getElementById('btnLoadMain').onclick = async () => {
  try {
    const j = await apiJson('/api/flash/main');
    document.getElementById('codeArea').value = j.code || '# (Bank2 Flash 当前无 main.py)';
    document.getElementById('flashMsg').textContent = `读取完成 (${(j.code||'').length} B)`;
  } catch (e) { document.getElementById('flashMsg').textContent = '读取失败: ' + e.message; }
};
document.getElementById('btnSaveMain').onclick = async () => {
  document.getElementById('flashMsg').textContent = '正在擦写 Bank2 Sector 7...';
  try {
    const j = await apiJson('/api/flash/main', { method:'POST', body: JSON.stringify({ code: document.getElementById('codeArea').value }) });
    document.getElementById('flashMsg').textContent = '烧录结果: ' + j.result;
  } catch (e) { document.getElementById('flashMsg').textContent = '烧录失败: ' + e.message; }
};
document.getElementById('btnClearMain').onclick = async () => {
  document.getElementById('flashMsg').textContent = '正在擦除 Bank2 main.py...';
  try {
    const j = await apiJson('/api/flash/clear', { method:'POST' });
    document.getElementById('flashMsg').textContent = '已清空 Bank2 main.py: ' + j.result;
  } catch (e) { document.getElementById('flashMsg').textContent = '清空失败: ' + e.message; }
};
document.getElementById('btnReset').onclick = async () => {
  document.getElementById('flashMsg').textContent = '正在软重启并重连板端...';
  try {
    await apiJson('/api/board?action=reset', { method:'POST' });
    document.getElementById('flashMsg').textContent = '已软重启并重新连接';
  } catch (e) { document.getElementById('flashMsg').textContent = '重启异常: ' + e.message; }
};
document.getElementById('btnDfu').onclick = async () => {
  try {
    await apiJson('/api/board?action=dfu', { method:'POST' });
    document.getElementById('flashMsg').textContent = '已进入 STM32 ROM USB DFU 模式 (0483:df11)';
  } catch (e) { document.getElementById('flashMsg').textContent = 'DFU 触发异常: ' + e.message; }
};

const stat = document.getElementById('stat');
let lastSeq = 0;
let uiSynced = false;
function syncControlsFromStatus(j) {
  if (typeof j.mode === 'number') {
    document.querySelectorAll('#modes button').forEach(b => {
      b.classList.toggle('active', parseInt(b.dataset.m, 10) === j.mode);
    });
  }
  if (typeof j.use_jpeg === 'number') {
    useJpeg = j.use_jpeg ? 1 : 0;
    document.getElementById('btnCodec').textContent = useJpeg
      ? '高速 JPEG 流 (切无损 RGB565)' : '无损 RGB565 流 (切高速 JPEG)';
    document.getElementById('btnCodec').classList.toggle('active', !!useJpeg);
  }
  if (typeof j.scale === 'number') {
    curScale = j.scale;
    document.getElementById('btnScale').textContent = (curScale === 1)
      ? '分辨率: 320x240 (切 160x120)' : '分辨率: 160x120 (切 320x240)';
  }
}
async function poll() {
  try {
    const r = await fetch('/api/status');
    const j = await r.json();
    if (!uiSynced && j.seq > 0) {
      syncControlsFromStatus(j);
      uiSynced = true;
    }
    if (j.seq > 0) {
      frameW = j.w; frameH = j.h;
      if (j.seq !== lastSeq) {
        lastSeq = j.seq;
        view.src = '/frame.img?s=' + j.seq;
      }
      stat.textContent = `${j.w}x${j.h} ${j.fmt || 'JPEG'} | ${j.info} | Link ${j.uart_ms} ms (${j.fps} FPS) | CRC16=OK` + (j.error ? (' | ERR: ' + j.error) : '');
    } else if (j.error) {
      stat.textContent = '设备通信异常 (自动重连中): ' + j.error;
    } else if (j.info) {
      stat.textContent = j.info;
    }
  } catch (e) {
    stat.textContent = 'Web IDE 后端未响应: ' + e;
  }
  setTimeout(poll, 30);
}
poll();
</script>
</body>
</html>
"""


def run_self_test() -> int:
    """Offline self-test for PNG encoder, CIE Lab picker, and Mode B command bridge."""
    png = encode_png_rgb24(2, 2, bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]))
    assert png.startswith(b"\x89PNG\r\n\x1a\n") and png.endswith(b"IEND\xaeB`\x82")
    # Pure red (255, 0, 0) -> L~53, a~80, b~67
    lr, ar, br = rgb888_to_lab(255, 0, 0)
    assert 48 <= lr <= 58 and ar > 60 and br > 50
    # Pure green (0, 255, 0) -> a < -60
    lg, ag, bg = rgb888_to_lab(0, 255, 0)
    assert 80 <= lg <= 92 and ag < -60 and bg > 60
    # ROI Lab threshold computation
    red_patch = bytes([255, 0, 0] * 16)
    res = compute_roi_lab_threshold(4, 4, red_patch, 0, 0, 3, 3, margin=5)
    assert res["pixels"] == 16 and res["lab"][2] > 50 and res["lab"][3] <= 127
    # Verify marked REPL output extraction is immune to echoed command lines & embedded '>>>'
    echo_sample = (
        "import storage; print('MAIN_'+'BEGIN'); print(storage.load_main() or ''); print('MAIN_'+'END')\r\n"
        "MAIN_BEGIN\r\n"
        "import csi\r\n# >>> embedded prompt comment\r\nprint('hello')\r\n"
        "MAIN_END\r\n>>> "
    )
    assert extract_marked_output(echo_sample) == "import csi\n# >>> embedded prompt comment\nprint('hello')"
    assert extract_marked_output("MAIN_BEGIN\r\nx = 1\r\n\r\nMAIN_END\r\n>>> ") == "x = 1\n"
    assert "csi.stream_stats()" in gf.MODE_B_REPL_CMD
    assert "b1,s1=" not in gf.MODE_B_REPL_CMD
    print("[PASS] live_web.py self-test OK (PNG encoder + CIE Lab picker + REPL extract + Mode B API)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto", help="Serial port (default: auto-detect USB CDC / CH343)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--http-port", type=int, default=8765)
    ap.add_argument("--self-test", action="store_true", help="Run offline PNG/Lab/API self-test")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    if serial is None:
        raise RuntimeError("pyserial is required for hardware UART mode (pip install pyserial)")

    if args.port.lower() == "auto":
        candidates = []
        primary = gf.auto_detect_port("auto")
        candidates.append(primary)
        for p in gf.list_ports.comports():
            if p.device not in candidates:
                candidates.append(p.device)
        bridge = None
        last_err = None
        for cand in candidates:
            try:
                print(f"[LIVE WEB IDE] Connecting to minorCV on {cand} @ {args.baud} bps...", flush=True)
                bridge = CameraBridge(cand, args.baud)
                break
            except Exception as exc:
                print(f"[LIVE WEB IDE] Warning: failed to open {cand} ({exc}), trying next port...", flush=True)
                last_err = exc
        if bridge is None:
            raise last_err
    else:
        port = gf.auto_detect_port(args.port)
        print(f"[LIVE WEB IDE] Connecting to minorCV on {port} @ {args.baud} bps...", flush=True)
        bridge = CameraBridge(port, args.baud)

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt, *a):
            pass

        def _send_json(self, obj: dict, code: int = 200) -> None:
            data = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _read_json(self) -> dict:
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError as exc:
                raise ValueError("invalid Content-Length") from exc
            if n < 0 or n > 262144:
                raise ValueError("request body too large (max 256 KB)")
            raw = self.rfile.read(n) if n > 0 else b"{}"
            try:
                obj = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise ValueError(f"malformed JSON: {exc}") from exc
            if not isinstance(obj, dict):
                raise ValueError("JSON body must be an object")
            return obj

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            if u.path == "/":
                data = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path in ("/frame.png", "/frame.jpg", "/frame.img", "/frame.download"):
                data, mime = bridge.get_frame_snapshot()
                if not data:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                if u.path == "/frame.download":
                    ext = "jpg" if mime == "image/jpeg" else "png"
                    self.send_header("Content-Disposition", f'attachment; filename="minorcv_live_{int(time.time())}.{ext}"')
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path == "/api/status":
                self._send_json(bridge.get_meta_snapshot())
            elif u.path == "/api/config":
                try:
                    qs = urllib.parse.parse_qs(u.query)
                    bridge.set_live_config(
                        mode=int(qs["mode"][0]) if "mode" in qs else None,
                        scale=int(qs["scale"][0]) if "scale" in qs else None,
                        use_jpeg=(int(qs["jpeg"][0]) != 0) if "jpeg" in qs else None,
                    )
                    self._send_json({"ok": True})
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, code=400)
            elif u.path == "/api/modeb":
                try:
                    self._send_json({"result": bridge.run_mode_b()})
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, code=500)
            elif u.path == "/api/pick_lab":
                try:
                    qs = urllib.parse.parse_qs(u.query)
                    x0 = int(qs.get("x0", [0])[0])
                    y0 = int(qs.get("y0", [0])[0])
                    x1 = int(qs.get("x1", [0])[0])
                    y1 = int(qs.get("y1", [0])[0])
                except ValueError as exc:
                    self._send_json({"ok": False, "error": f"invalid ROI coordinates: {exc}"}, code=400)
                    return
                try:
                    self._send_json(bridge.pick_lab_roi(x0, y0, x1, y1))
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, code=500)
            elif u.path == "/api/flash/main":
                try:
                    self._send_json({"code": bridge.flash_load_main()})
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, code=500)
            else:
                self.send_response(404)
                self.end_headers()

        def do_POST(self):
            u = urllib.parse.urlparse(self.path)
            try:
                if u.path == "/api/lab":
                    body = self._read_json()
                    lab = body.get("lab", [20, 85, 22, 127, 8, 127])
                    save = bool(body.get("save", False))
                    valid_lab, res = bridge.apply_lab_threshold(lab, save_flash=save)
                    self._send_json({"ok": True, "lab": valid_lab, "result": res})
                elif u.path == "/api/isp":
                    body = self._read_json()
                    res = bridge.set_isp(body.get("ae"), body.get("exposure_us"), body.get("awb"))
                    self._send_json({"ok": True, "result": res})
                elif u.path == "/api/flash/main":
                    body = self._read_json()
                    res = bridge.flash_save_main(body.get("code", ""))
                    self._send_json({"ok": True, "result": res})
                elif u.path == "/api/flash/clear":
                    res = bridge.flash_clear_main()
                    self._send_json({"ok": True, "result": res})
                elif u.path == "/api/board":
                    qs = urllib.parse.parse_qs(u.query)
                    act = qs.get("action", [""])[0]
                    res = bridge.board_action(act)
                    self._send_json({"ok": True, "result": res})
                else:
                    self.send_response(404)
                    self.end_headers()
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, code=400)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, code=500)

    class ReusableThreadingHTTPServer(http.server.ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    srv = ReusableThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"[LIVE WEB IDE] Serving minorCV Web IDE at http://127.0.0.1:{args.http_port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        bridge.close()
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
