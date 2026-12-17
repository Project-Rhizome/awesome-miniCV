#!/usr/bin/env python3
"""minorCV Host Frame Grabber & Live Preview (Bit-Exact ST7735 RGB565 Parity).

Connects to OpenMV4 H7 R2 over CH343P UART (default COM6 @ 921600 bps),
grabs raw AXI SRAM image frames via `proto.send_image(img, scale=...)`,
verifies CRC-16/CCITT-FALSE, computes exact R/G/B/Luma histograms, saves a
lossless PNG (using pure stdlib zlib, zero external deps), and optionally
opens a live tkinter preview window (--live).
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
import zlib

try:
    import serial
    import serial.tools.list_ports as list_ports
except ImportError:  # Allows --self-test without pyserial installed
    serial = None
    list_ports = None


def auto_detect_port(preferred: str = "auto") -> str:
    if preferred and preferred.lower() != "auto":
        return preferred
    if list_ports is None:
        return "COM6"
    ports = list(list_ports.comports())
    # Priority 1: Native single-cable minorCV USB CDC (VID:PID 1209:5301)
    for p in ports:
        hwid = (p.hwid or "").upper()
        if "1209" in hwid and "5301" in hwid:
            return p.device
    # Priority 2: CH343P USB-TTL adapter (VID:PID 1A86:55D3)
    for p in ports:
        hwid = (p.hwid or "").upper()
        if "1A86" in hwid and "55D3" in hwid:
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError(
        "No minorCV serial port detected (neither USB CDC 1209:5301 nor CH343). "
        "Please replug the Micro-USB cable and retry."
    )


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def write_png_rgb24(path: str, w: int, h: int, rgb24: bytes) -> None:
    def chunk(tag: bytes, payload: bytes) -> bytes:
        body = tag + payload
        return struct.pack(">I", len(payload)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    rows = bytearray()
    stride = w * 3
    for y in range(h):
        rows.append(0)
        rows.extend(rgb24[y * stride : (y + 1) * stride])

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(rows), 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


_RGB565_LE_LUT: list[bytes] | None = None


def _get_rgb565_lut() -> list[bytes]:
    global _RGB565_LE_LUT
    if _RGB565_LE_LUT is None:
        lut = [b""] * 65536
        for px in range(65536):
            r5 = (px >> 11) & 0x1F
            g6 = (px >> 5) & 0x3F
            b5 = px & 0x1F
            lut[px] = bytes(((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)))
        _RGB565_LE_LUT = lut
    return _RGB565_LE_LUT


def decode_frame_to_rgb24(w: int, h: int, pixfmt: int, raw: bytes, swap_bytes: bool = False) -> bytes:
    """Bit-exact RGB565 LE decoder matching ports/stm32h7/lcd_st7735.c."""
    if pixfmt == 3:  # PIXFORMAT_RGB565
        lut = _get_rgb565_lut()
        fmt = f">{w * h}H" if swap_bytes else f"<{w * h}H"
        return b"".join(map(lut.__getitem__, struct.unpack_from(fmt, raw)))
    # PIXFORMAT_GRAYSCALE
    out = bytearray(w * h * 3)
    out[0::3] = raw[: w * h]
    out[1::3] = raw[: w * h]
    out[2::3] = raw[: w * h]
    return bytes(out)


def print_stats(w: int, h: int, rgb24: bytes) -> None:
    n = w * h
    rs = rgb24[0::3]
    gs = rgb24[1::3]
    bs = rgb24[2::3]
    r_clip = sum(1 for v in rs if v >= 248) * 100.0 / n
    g_clip = sum(1 for v in gs if v >= 252) * 100.0 / n
    b_clip = sum(1 for v in bs if v >= 248) * 100.0 / n
    print(f"  [STATS] {w}x{h} RGB24:")
    print(f"    R: min={min(rs):3d} mean={sum(rs)/n:5.1f} max={max(rs):3d} clip={r_clip:4.1f}%")
    print(f"    G: min={min(gs):3d} mean={sum(gs)/n:5.1f} max={max(gs):3d} clip={g_clip:4.1f}%")
    print(f"    B: min={min(bs):3d} mean={sum(bs)/n:5.1f} max={max(bs):3d} clip={b_clip:4.1f}%")


def wake_repl(ser: serial.Serial) -> None:
    # Double Ctrl-C cleanly exits both running scripts and stuck paste mode ('=== ')
    ser.write(b"\x03\x03\r")
    ser.flush()
    time.sleep(0.25)
    ser.read_all()
    ser.write(b"\r")
    ser.flush()
    time.sleep(0.15)
    ser.read_all()


def exec_repl(
    ser: serial.Serial,
    cmd: str,
    wait: float = 0.25,
    wait_prompt: bool = False,
    timeout: float = 3.0,
    end_marker: bytes | None = None,
) -> str:
    ser.read_all()
    ser.write((cmd + "\r").encode("utf-8"))
    ser.flush()
    if wait_prompt:
        buf = bytearray()
        t0 = time.time()
        while time.time() - t0 < timeout:
            chunk = _read_serial_chunk(ser)
            if chunk:
                buf.extend(chunk)
                if end_marker is not None:
                    mpos = buf.find(end_marker)
                    if mpos >= 0 and buf[mpos + len(end_marker):].rstrip().endswith(b">>>"):
                        return buf.decode("utf-8", errors="replace")
                elif buf.rstrip().endswith(b">>>"):
                    return buf.decode("utf-8", errors="replace")
        raise TimeoutError(
            f"REPL command timed out after {timeout:.1f}s (got {len(buf)} B: {bytes(buf[-80:])!r})"
        )
    time.sleep(wait)
    return ser.read_all().decode("utf-8", errors="replace")


def _read_serial_chunk(ser) -> bytes:
    """Read available serial bytes immediately without short-chunk timeout stalls."""
    if hasattr(ser, "in_waiting"):
        avail = ser.in_waiting
        return ser.read(avail if avail > 0 else 1)
    return ser.read(4096)


def grab_one_frame(ser: serial.Serial, scale: int = 2, skip: int = 0, timeout: float = 5.0, cmd_override: str | None = None):
    ser.read_all()
    if cmd_override is not None:
        cmd = cmd_override + "\r"
    elif skip > 0:
        cmd = f"[csi.snapshot() for _ in range({skip})]; proto.send_image(csi.snapshot(), scale={scale})\r"
    else:
        cmd = f"proto.send_image(csi.snapshot(), scale={scale})\r"
    ser.write(cmd.encode("utf-8"))
    ser.flush()

    t0 = time.time()
    buf = bytearray()
    search_pos = 0
    header_idx = -1
    w = h = pixfmt = payload_len = 0

    while time.time() - t0 < timeout:
        chunk = _read_serial_chunk(ser)
        if chunk:
            buf.extend(chunk)
        if header_idx < 0:
            while True:
                idx = buf.find(b"\xaa\x55\x20", search_pos)
                if idx < 0 or len(buf) < idx + 13:
                    break
                hdr = bytes(buf[idx : idx + 13])
                cw, ch, cpixfmt, resv, cplen = struct.unpack("<HHBBI", hdr[3:13])
                bpp = 2 if cpixfmt == 3 else (1 if cpixfmt == 2 else 0)
                if resv == 0 and bpp > 0 and 1 <= cw <= 1280 and 1 <= ch <= 960 and cplen == cw * ch * bpp:
                    header_idx = idx
                    w, h, pixfmt, payload_len = cw, ch, cpixfmt, cplen
                    break
                search_pos = idx + 1
            if header_idx < 0:
                if b"=== " in buf and (time.time() - t0) > 0.4:
                    raise RuntimeError(f"REPL stuck in paste mode: {bytes(buf[:48])!r}")
                elif b"Traceback" in buf and b">>>" in buf[buf.find(b"Traceback"):]:
                    raise RuntimeError(
                        f"Board Python exception: {bytes(buf[buf.find(b'Traceback'):])[:160].decode('utf-8', errors='replace').strip()}"
                    )
        if header_idx >= 0:
            need = header_idx + 13 + payload_len + 2
            if len(buf) >= need:
                meta = bytes(buf[:header_idx]).decode("utf-8", errors="replace")
                frame = bytes(buf[header_idx:need])
                crc_calc = crc16_ccitt(frame[:-2])
                crc_wire = struct.unpack("<H", frame[-2:])[0]
                if crc_calc != crc_wire:
                    raise RuntimeError(f"CRC16 mismatch: calc=0x{crc_calc:04X} wire=0x{crc_wire:04X}")
                return w, h, pixfmt, frame[13:-2], meta

    raise TimeoutError(
        f"Timed out waiting for image frame (got {len(buf)} bytes, hdr={header_idx}, sample={bytes(buf[:48])!r})"
    )


def grab_one_jpeg(ser: serial.Serial, quality: int = 75, scale: int = 1, timeout: float = 5.0, cmd_override: str | None = None):
    ser.read_all()
    cmd = (cmd_override + "\r") if cmd_override is not None else f"proto.send_jpeg(csi.snapshot(), quality={quality}, scale={scale})\r"
    ser.write(cmd.encode("utf-8"))
    ser.flush()

    t0 = time.time()
    buf = bytearray()
    search_pos = 0
    header_idx = -1
    w = h = qual = payload_len = 0

    while time.time() - t0 < timeout:
        chunk = _read_serial_chunk(ser)
        if chunk:
            buf.extend(chunk)
        if header_idx < 0:
            while True:
                idx = buf.find(b"\xaa\x55\x21", search_pos)
                if idx < 0 or len(buf) < idx + 13:
                    break
                hdr = bytes(buf[idx : idx + 13])
                cw, ch, cqual, resv, cplen = struct.unpack("<HHBBI", hdr[3:13])
                if resv == 0 and 1 <= cw <= 1280 and 1 <= ch <= 960 and 1 <= cqual <= 100 and 128 <= cplen <= 262144:
                    header_idx = idx
                    w, h, qual, payload_len = cw, ch, cqual, cplen
                    break
                search_pos = idx + 1
            if header_idx < 0:
                if b"=== " in buf and (time.time() - t0) > 0.4:
                    raise RuntimeError(f"REPL stuck in paste mode: {bytes(buf[:48])!r}")
                elif b"Traceback" in buf and b">>>" in buf[buf.find(b"Traceback"):]:
                    raise RuntimeError(
                        f"Board Python exception: {bytes(buf[buf.find(b'Traceback'):])[:160].decode('utf-8', errors='replace').strip()}"
                    )
        if header_idx >= 0:
            need = header_idx + 13 + payload_len + 2
            if len(buf) >= need:
                meta = bytes(buf[:header_idx]).decode("utf-8", errors="replace")
                frame = bytes(buf[header_idx:need])
                crc_calc = crc16_ccitt(frame[:-2])
                crc_wire = struct.unpack("<H", frame[-2:])[0]
                if crc_calc != crc_wire:
                    raise RuntimeError(f"JPEG CRC16 mismatch: calc=0x{crc_calc:04X} wire=0x{crc_wire:04X}")
                return w, h, qual, frame[13:-2], meta

    raise TimeoutError(
        f"Timed out waiting for JPEG frame (got {len(buf)} bytes, hdr={header_idx}, sample={bytes(buf[:48])!r})"
    )


class FrameStreamReader:
    """Stateful continuous parser for back-to-back 0xAA55 0x21 (JPEG) & 0x20 (RAW) frames."""

    def __init__(self) -> None:
        self.buf = bytearray()

    def reset(self) -> None:
        self.buf.clear()

    def read_frame(self, ser, timeout: float = 4.0) -> tuple[str, int, int, int, bytes, str]:
        t0 = time.time()
        search_pos = 0
        header_idx = -1
        kind = ""
        w = h = param = payload_len = 0

        while time.time() - t0 < timeout:
            if header_idx < 0:
                while True:
                    idx_jpg = self.buf.find(b"\xaa\x55\x21", search_pos)
                    idx_raw = self.buf.find(b"\xaa\x55\x20", search_pos)
                    if idx_jpg < 0 and idx_raw < 0:
                        break
                    if idx_jpg >= 0 and (idx_raw < 0 or idx_jpg < idx_raw):
                        idx, cand_kind = idx_jpg, "jpeg"
                    else:
                        idx, cand_kind = idx_raw, "raw"
                    if len(self.buf) < idx + 13:
                        break
                    hdr = bytes(self.buf[idx : idx + 13])
                    cw, ch, cparam, resv, cplen = struct.unpack("<HHBBI", hdr[3:13])
                    if resv != 0:
                        valid = False
                    elif cand_kind == "jpeg":
                        valid = (1 <= cw <= 1280 and 1 <= ch <= 960 and 1 <= cparam <= 100 and 128 <= cplen <= 262144)
                    else:
                        bpp = 2 if cparam == 3 else (1 if cparam == 2 else 0)
                        valid = (bpp > 0 and 1 <= cw <= 1280 and 1 <= ch <= 960 and cplen == cw * ch * bpp)
                    if valid:
                        header_idx = idx
                        kind, w, h, param, payload_len = cand_kind, cw, ch, cparam, cplen
                        break
                    search_pos = idx + 1

                if header_idx < 0:
                    if b"=== " in self.buf and (time.time() - t0) > 0.4:
                        sample = bytes(self.buf[:48])
                        self.buf.clear()
                        raise RuntimeError(f"REPL stuck in paste mode: {sample!r}")
                    tb_idx = self.buf.find(b"Traceback")
                    if tb_idx >= 0 and b">>>" in self.buf[tb_idx:]:
                        err = bytes(self.buf[tb_idx : tb_idx + 160]).decode("utf-8", errors="replace").strip()
                        self.buf.clear()
                        raise RuntimeError(f"Board Python exception: {err}")
                    if b"MCV_STOP" in self.buf and b">>>" in self.buf[self.buf.find(b"MCV_STOP"):]:
                        self.buf.clear()
                        raise RuntimeError("Stream stopped by board (MCV_STOP)")

            if header_idx >= 0:
                need = header_idx + 13 + payload_len + 2
                if len(self.buf) >= need:
                    meta = bytes(self.buf[:header_idx]).decode("utf-8", errors="replace")
                    frame = bytes(self.buf[header_idx:need])
                    crc_calc = crc16_ccitt(frame[:-2])
                    crc_wire = struct.unpack("<H", frame[-2:])[0]
                    if crc_calc != crc_wire:
                        # Resync in-place past false sync / corrupt frame instead of aborting stream
                        del self.buf[: header_idx + 2]
                        header_idx = -1
                        search_pos = 0
                        continue
                    del self.buf[:need]
                    return kind, w, h, param, frame[13:-2], meta

            chunk = _read_serial_chunk(ser)
            if chunk:
                self.buf.extend(chunk)
                # Prevent unbounded buffer growth if line noise precedes sync
                if header_idx < 0 and len(self.buf) > 512 * 1024:
                    del self.buf[: len(self.buf) - 4096]
                    search_pos = 0

        raise TimeoutError(
            f"Timed out waiting for stream frame (buf={len(self.buf)} B, hdr={header_idx}, sample={bytes(self.buf[:48])!r})"
        )


ONCHIP_LIVE_HELPER = """import csi, image, proto
_LAB_TH = [
    (20, 85,  22, 127,  8, 127),
    (20, 90, -128, -20, 8, 127),
    (15, 85, -25,  40, -128, -18),
]
_COLORS = (0xFFE0, 0x07FF, 0xF81F)
def _mcv_step(mode, scale, jpeg_q=0):
    img = csi.snapshot()
    info = "RAW"
    if mode == 1:
        bs = img.fused_find_blobs(_LAB_TH, pixels_threshold=48, area_threshold=48, morph=image.MORPH_ERODE, lab=True)
        for b in bs:
            c = _COLORS[0] if (b.code() & 1) else (_COLORS[1] if (b.code() & 2) else _COLORS[2])
            img.draw_rectangle(b.x(), b.y(), b.w(), b.h(), color=c)
            if b.w() > 2 and b.h() > 2:
                img.draw_rectangle(b.x() + 1, b.y() + 1, b.w() - 2, b.h() - 2, color=c)
            img.draw_cross(b.cx(), b.cy(), size=6, color=0xFFFF)
        info = "LAB_BLOBS=" + str(len(bs))
        if len(bs) > 0:
            b0 = bs[0]
            info += " top=(" + str(b0.cx()) + "," + str(b0.cy()) + "," + str(b0.pixels()) + "px,c=" + str(b0.code()) + ")"
    elif mode == 2:
        img.find_edges(35)
        info = "SOBEL_3x3(th=35)"
    elif mode == 3:
        st = img.get_statistics()
        t = st["otsu"]
        img.binary([(t, 255, t, 255, t, 255)])
        info = "OTSU_BIN(th=" + str(t) + ",mean=" + str(st["mean"]) + ")"
    elif mode == 4:
        img.median()
        info = "MEDIAN_3x3"
    elif mode == 5:
        ln = img.get_regression([(170, 255, 170, 255, 170, 255)])
        if ln is not None:
            x1, y1, x2, y2 = ln["x1"], ln["y1"], ln["x2"], ln["y2"]
            img.draw_cross(x1, y1, size=6, color=0xFFE0)
            img.draw_cross(x2, y2, size=6, color=0x07FF)
            rx = x1 if x1 < x2 else x2
            ry = y1 if y1 < y2 else y2
            rw = (x2 - x1) if x2 >= x1 else (x1 - x2)
            rh = (y2 - y1) if y2 >= y1 else (y1 - y2)
            if rw < 2: rw = 2
            if rh < 2: rh = 2
            img.draw_rectangle(rx, ry, rw, rh, color=0x07E0)
            info = "LINE theta=" + str(ln["theta"]) + " rho=" + str(ln["rho"]) + " mag=" + str(ln["magnitude"]) + " px=" + str(ln["pixels"])
        else:
            info = "LINE none"
    print("MCV|" + info)
    if jpeg_q > 0:
        proto.send_jpeg(img, quality=jpeg_q, scale=scale)
    else:
        proto.send_image(img, scale=scale)
def _mcv_stream(mode, scale, jpeg_q=75):
    jq_save = jpeg_q if jpeg_q > 0 else 75
    try:
        while True:
            while True:
                ch = proto.poll_rx()
                if ch < 0:
                    break
                if ch == 3:
                    print("MCV_STOP")
                    return
                elif 48 <= ch <= 53:
                    mode = ch - 48
                elif ch == 97:
                    scale = 1
                elif ch == 98:
                    scale = 2
                elif ch == 106:
                    jpeg_q = jq_save
                elif ch == 114:
                    jpeg_q = 0
            _mcv_step(mode, scale, jpeg_q)
    except KeyboardInterrupt:
        print("MCV_STOP")
"""


MODE_B_REPL_CMD = (
    "b1=csi.stream_find_blobs([(20,85,22,127,8,127)],framesize=csi.QVGA,pixformat=csi.RGB565,lab=True,morph=image.MORPH_ERODE);"
    "s1=csi.stream_stats();"
    "b2=csi.stream_find_blobs([(20,85,22,127,8,127)],framesize=csi.VGA,pixformat=csi.RGB565,lab=True,morph=image.MORPH_ERODE);"
    "s2=csi.stream_stats();"
    "b3=csi.stream_find_blobs([(180,255)],framesize=csi.HD,pixformat=csi.GRAYSCALE);"
    "s3=csi.stream_stats();"
    "b4=csi.stream_find_blobs([(180,255)],framesize=csi.HD960,pixformat=csi.GRAYSCALE);"
    "s4=csi.stream_stats();"
    "print('MODEB|QVGA:',s1['strip_ram_bytes']//1024,'KB post=',s1['post_frame_us'],'us ovr=',s1['overruns'],'blobs=',len(b1),"
    "'| VGA:',s2['strip_ram_bytes']//1024,'KB post=',s2['post_frame_us'],'us ovr=',s2['overruns'],'blobs=',len(b2),"
    "'| HD720p:',s3['strip_ram_bytes']//1024,'KB total=',s3['total_us'],'us ovr=',s3['overruns'],'blobs=',len(b3),"
    "'| HD960p:',s4['strip_ram_bytes']//1024,'KB total=',s4['total_us'],'us ovr=',s4['overruns'],'blobs=',len(b4))"
)


def upload_paste(ser, code: str, timeout: float = 2.5) -> str:
    # Ensure clean >>> prompt (never nest Ctrl-E inside an already-open paste mode)
    ser.write(b"\x03\x03\r")
    ser.flush()
    time.sleep(0.15)
    ser.read_all()

    # Enter paste mode and verify '=== ' prompt before streaming code
    entered_paste = False
    for _ in range(2):
        ser.write(b"\x05")
        ser.flush()
        t_paste = time.time()
        pbuf = bytearray()
        while time.time() - t_paste < 0.4:
            chunk = ser.read(256)
            if chunk:
                pbuf.extend(chunk)
                if b"=== " in pbuf:
                    entered_paste = True
                    break
        if entered_paste:
            break
        ser.write(b"\x03\r")
        ser.flush()
        time.sleep(0.1)
        ser.read_all()
    if not entered_paste:
        raise RuntimeError("Failed to enter MicroPython REPL paste mode ('=== ' not received)")
    ser.read_all()

    # Stream line-by-line (chunking long lines <= 96 B) and drain echo so
    # STM32 UART3 2 KB circular DMA RX ring on COM6 can NEVER overrun
    for line in code.splitlines():
        raw_line = (line + "\r").encode("utf-8")
        for off in range(0, len(raw_line), 96):
            ser.write(raw_line[off : off + 96])
            ser.flush()
            time.sleep(0.010)
            ser.read_all()

    # Send Ctrl-D ONCE and wait until MicroPython returns to '>>> ' prompt
    # (never send a second Ctrl-D on an empty prompt, which triggers soft reboot!)
    out = bytearray()
    ser.write(b"\x04")
    ser.flush()
    t0 = time.time()
    while time.time() - t0 < timeout:
        chunk = _read_serial_chunk(ser)
        if chunk:
            out.extend(chunk)
            if out.rstrip().endswith(b">>>"):
                return out.decode("utf-8", errors="replace")
    raise TimeoutError(
        f"upload_paste timed out after {timeout:.1f}s (got {len(out)} B: {bytes(out[-80:])!r})"
    )


def run_self_test() -> int:
    """Offline self-test for CRC16, RGB565/Gray decode, frame parser & Mode B command."""
    # 1. Standard CRC-16/CCITT-FALSE check vector ("123456789" -> 0x29B1)
    assert crc16_ccitt(b"123456789") == 0x29B1

    # 2. RGB565 LE bit-exact decode (pure R=0xF800, G=0x07E0, B=0x001F, W=0xFFFF)
    raw_rgb = struct.pack("<HHHH", 0xF800, 0x07E0, 0x001F, 0xFFFF)
    rgb24 = decode_frame_to_rgb24(2, 2, 3, raw_rgb, swap_bytes=False)
    assert list(rgb24) == [255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]

    # 3. Grayscale decode
    gray24 = decode_frame_to_rgb24(2, 1, 2, bytes([10, 240]))
    assert list(gray24) == [10, 10, 10, 240, 240, 240]

    # 4. Simulated UART stream parse + CRC16 verify via grab_one_frame()
    hdr = struct.pack("<3sHHBBI", b"\xaa\x55\x20", 2, 2, 3, 0, len(raw_rgb))
    crc = crc16_ccitt(hdr + raw_rgb)
    wire = b"MCV|TEST\r\n" + hdr + raw_rgb + struct.pack("<H", crc)

    class _MockSerial:
        def __init__(self, data: bytes) -> None:
            self._buf = bytearray(data)
            self.written = bytearray()

        def read_all(self) -> bytes:
            return b""

        def write(self, b: bytes) -> int:
            self.written.extend(b)
            return len(b)

        def flush(self) -> None:
            pass

        def read(self, n: int) -> bytes:
            out = bytes(self._buf[:n])
            del self._buf[:n]
            return out

    mock = _MockSerial(wire)
    w, h, pixfmt, payload, meta = grab_one_frame(mock, scale=1, timeout=1.0)
    assert (w, h, pixfmt) == (2, 2, 3) and payload == raw_rgb and "MCV|TEST" in meta

    # 4b. Continuous FrameStreamReader back-to-back JPEG + RAW stream test (leftover preservation)
    fake_jpg = b"\xff\xd8" + (b"\x11\x22" * 80) + b"\xff\xd9"
    jhdr = struct.pack("<3sHHBBI", b"\xaa\x55\x21", 320, 240, 75, 0, len(fake_jpg))
    jcrc = crc16_ccitt(jhdr + fake_jpg)
    stream_wire = (
        b"MCV|JPG_1\r\n" + jhdr + fake_jpg + struct.pack("<H", jcrc)
        + b"MCV|RAW_2\r\n" + hdr + raw_rgb + struct.pack("<H", crc)
    )
    reader = FrameStreamReader()
    smock = _MockSerial(stream_wire)
    k1, w1, h1, q1, p1, m1 = reader.read_frame(smock, timeout=1.0)
    assert (k1, w1, h1, q1) == ("jpeg", 320, 240, 75) and p1 == fake_jpg and "MCV|JPG_1" in m1
    k2, w2, h2, f2, p2, m2 = reader.read_frame(smock, timeout=1.0)
    assert (k2, w2, h2, f2) == ("raw", 2, 2, 3) and p2 == raw_rgb and "MCV|RAW_2" in m2

    # 4c. FrameStreamReader rejects nonzero reserved byte & resyncs past CRC-corrupt frame in-place
    bad_resv = struct.pack("<3sHHBBI", b"\xaa\x55\x21", 320, 240, 75, 0x99, 200000)
    corrupt_raw = bytearray(hdr + raw_rgb + struct.pack("<H", crc))
    corrupt_raw[-1] ^= 0xFF
    resync_mock = _MockSerial(bad_resv + bytes(corrupt_raw) + b"MCV|OK\r\n" + jhdr + fake_jpg + struct.pack("<H", jcrc))
    reader.reset()
    k3, w3, h3, q3, p3, m3 = reader.read_frame(resync_mock, timeout=1.0)
    assert (k3, w3, h3, q3) == ("jpeg", 320, 240, 75) and p3 == fake_jpg and "MCV|OK" in m3

    # 5. Validate MODE_B_REPL_CMD against the real single-return + stream_stats() API contract
    class _FakeCsi:
        QVGA, VGA, HD, HD960 = 3, 4, 5, 6
        RGB565, GRAYSCALE = 3, 2

        def __init__(self) -> None:
            self._last = {}

        def stream_find_blobs(self, th, **kw):
            fs = kw["framesize"]
            ram = 10240 if fs == self.QVGA else 20480
            self._last = {
                "strip_ram_bytes": ram,
                "post_frame_us": 50,
                "total_us": 9000,
                "overruns": 0,
                "labels_overflow": 0,
            }
            return [object()]  # Single list return, matching modules/py_csi.c

        def stream_stats(self):
            return dict(self._last)

    class _FakeImage:
        MORPH_ERODE = 1

    captured = []
    ns = {"csi": _FakeCsi(), "image": _FakeImage(), "print": lambda *a: captured.append(" ".join(map(str, a)))}
    exec(MODE_B_REPL_CMD, ns)
    assert (
        len(captured) == 1
        and captured[0].startswith("MODEB|QVGA: 10 KB")
        and "HD720p: 20 KB" in captured[0]
        and "HD960p: 20 KB" in captured[0]
    )

    print("[PASS] grab_frame.py self-test OK (CRC16 + RGB565/Gray + FrameStreamReader + Mode B 960p API)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="minorCV UART Frame Grabber & Live Preview")
    ap.add_argument("--port", default="auto", help="Serial port (default: auto-detect USB CDC / CH343)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--scale", type=int, default=2, help="Downscale factor (2 -> 160x120 matching LCD)")
    ap.add_argument("--skip", type=int, default=3, help="Warm-up frames to skip before capture")
    ap.add_argument("--out", default="frame.png")
    ap.add_argument("--swap", action="store_true", help="Also save byte-swapped RGB565 variant")
    ap.add_argument("--dump-regs", action="store_true", help="Read key MT9M114 ISP registers")
    ap.add_argument("--no-init", action="store_true", help="Skip csi.init() and capture current sensor state")
    ap.add_argument("--live", action="store_true", help="Open live interactive algorithm inspector window")
    ap.add_argument("--self-test", action="store_true", help="Run offline protocol/decoder/API self-test")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    if serial is None:
        raise RuntimeError("pyserial is required for hardware UART mode (pip install pyserial)")

    port = auto_detect_port(args.port)
    print(f"[CONNECT] Opening {port} @ {args.baud} bps...")
    with serial.Serial(port, args.baud, timeout=0.05) as ser:
        try:
            ser.set_buffer_size(rx_size=262144, tx_size=16384)
        except Exception:
            pass
        ser.dtr = True
        time.sleep(0.15)
        wake_repl(ser)
        if not args.no_init:
            print(exec_repl(ser, "import csi, proto; csi.init(); csi.set_pixformat(csi.RGB565); csi.set_framesize(csi.QVGA)", wait=0.8))
        else:
            exec_repl(ser, "import csi, proto", wait=0.15)

        if args.dump_regs:
            regs = [
                (0x0000, "CHIP_ID"), (0x001A, "RESET_MISC"), (0xC800, "Y_START"),
                (0xC802, "X_START"), (0xC804, "Y_END"), (0xC806, "X_END"),
                (0xC808, "PIXCLK_H"), (0xC80A, "PIXCLK_L"), (0xC812, "FRAME_LEN"),
                (0xC814, "LINE_LEN"), (0xC834, "READ_MODE"), (0xC858, "CROP_W"),
                (0xC85A, "CROP_H"), (0xC85C, "CROP_MODE"), (0xC868, "OUT_W"),
                (0xC86A, "OUT_H"), (0xC86C, "OUT_FMT"), (0xC86E, "OUT_YUV"),
                (0xC870, "OUT_YOFF"), (0xC878, "AET_MODE"), (0xC87A, "AET_LUMA"),
                (0xC97E, "PLL_EN"), (0xC980, "PLL_MN"), (0xC982, "PLL_P"),
                (0xC984, "PORT_CTRL"), (0xDC00, "SYSMGR"),
            ]
            print("=== MT9M114 LIVE REGISTERS ===")
            for r, n in regs:
                out = exec_repl(ser, f"print('{n}=', hex(csi.reg_read(0x{r:04X})))", wait=0.08)
                for line in out.splitlines():
                    if f"{n}=" in line and "print(" not in line:
                        print(" ", line.strip())

        if args.live:
            import tkinter as tk

            upload_paste(ser, ONCHIP_LIVE_HELPER)

            root = tk.Tk()
            root.title(f"minorCV Live Silicon Inspector — OpenMV4 H7 R2 ({port} @ {args.baud})")
            root.configure(bg="#181b20")
            root.lift()
            root.attributes("-topmost", True)
            root.after(800, lambda: root.attributes("-topmost", False))

            mode_var = tk.IntVar(value=1)  # Default: Mode A CIE Lab Fused Blobs!
            scale_var = tk.IntVar(value=args.scale)
            last_frame = {"w": 0, "h": 0, "rgb": b""}
            mode_b_busy = {"active": False}

            ctrl = tk.Frame(root, bg="#181b20", pady=6)
            ctrl.pack(fill="x", padx=8)

            modes = [
                ("0: Raw Camera", 0),
                ("1: CIE Lab Blobs (R/G/B)", 1),
                ("2: Sobel 3x3 Edges", 2),
                ("3: Otsu Binary", 3),
                ("4: Median 3x3", 4),
                ("5: Line Regression", 5),
            ]
            for text, val in modes:
                rb = tk.Radiobutton(
                    ctrl, text=text, variable=mode_var, value=val,
                    bg="#252a33", fg="#e6edf3", selectcolor="#1f6feb",
                    activebackground="#30363d", activeforeground="#ffffff",
                    indicatoron=False, padx=8, pady=4, font=("Consolas", 9, "bold"),
                    relief="flat",
                )
                rb.pack(side="left", padx=3)

            lbl = tk.Label(root, bg="#0d1117")
            lbl.pack(padx=8, pady=4)

            info = tk.Label(root, text="Starting live STM32H743 stream...", bg="#181b20", fg="#58a6ff", font=("Consolas", 10, "bold"))
            info.pack(pady=2)

            mode_b_lbl = tk.Label(root, text="Mode B Zero-FB: click button below to run live QVGA/VGA/720p/960p check on chip", bg="#181b20", fg="#8b949e", font=("Consolas", 9))
            mode_b_lbl.pack(pady=2)

            btn_bar = tk.Frame(root, bg="#181b20", pady=6)
            btn_bar.pack()

            def run_mode_b():
                if mode_b_busy["active"]:
                    return
                mode_b_busy["active"] = True
                mode_b_lbl.configure(text="Running Mode B Zero-FB on STM32H743 (QVGA/VGA/720p/960p)...", fg="#d29922")
                root.update()
                try:
                    out = exec_repl(ser, MODE_B_REPL_CMD, wait_prompt=True, timeout=6.0)
                    exec_repl(ser, "csi.set_framesize(csi.QVGA); csi.set_pixformat(csi.RGB565); csi.snapshot()", wait_prompt=True, timeout=3.5)
                    if "Traceback" in out:
                        raise RuntimeError(out[out.find("Traceback"):].strip()[:140])
                    line = next((l.strip()[6:] for l in out.splitlines() if l.strip().startswith("MODEB|")), None)
                    if not line:
                        raise RuntimeError("Missing MODEB output")
                    mode_b_lbl.configure(text=line, fg="#3fb950")
                except Exception as exc:
                    mode_b_lbl.configure(text=f"Mode B ERR: {exc}", fg="#f85149")
                finally:
                    mode_b_busy["active"] = False

            def save_snap():
                if last_frame["rgb"]:
                    fn = f"snapshot_{int(time.time())}.png"
                    write_png_rgb24(fn, last_frame["w"], last_frame["h"], last_frame["rgb"])
                    mode_b_lbl.configure(text=f"Saved lossless PNG -> {fn}", fg="#3fb950")

            tk.Button(btn_bar, text="Test Mode B Zero-FB (QVGA/VGA/720p/960p)", command=run_mode_b,
                      bg="#238636", fg="#ffffff", font=("Consolas", 9, "bold"), relief="flat", padx=10, pady=4).pack(side="left", padx=6)
            tk.Button(btn_bar, text="Save PNG Snapshot", command=save_snap,
                      bg="#1f6feb", fg="#ffffff", font=("Consolas", 9, "bold"), relief="flat", padx=10, pady=4).pack(side="left", padx=6)
            tk.Checkbutton(btn_bar, text="Full 320x240 (slower UART)", variable=scale_var, onvalue=1, offvalue=2,
                           bg="#181b20", fg="#c9d1d9", selectcolor="#252a33", font=("Consolas", 9)).pack(side="left", padx=6)

            def tick():
                if mode_b_busy["active"]:
                    root.after(100, tick)
                    return
                try:
                    t0 = time.time()
                    sc = scale_var.get()
                    m = mode_var.get()
                    w, h, pixfmt, raw, meta = grab_one_frame(ser, scale=sc, skip=0, cmd_override=f"_mcv_step({m},{sc})")
                    rgb24 = decode_frame_to_rgb24(w, h, pixfmt, raw, swap_bytes=args.swap)
                    last_frame["w"], last_frame["h"], last_frame["rgb"] = w, h, rgb24
                    ppm = f"P6\n{w} {h}\n255\n".encode("ascii") + rgb24
                    zoom = 3 if sc >= 2 else 2
                    photo = tk.PhotoImage(data=ppm).zoom(zoom, zoom)
                    lbl.configure(image=photo)
                    lbl.image = photo
                    dt = (time.time() - t0) * 1000.0
                    mcv_info = ""
                    for ln in meta.splitlines():
                        if ln.strip().startswith("MCV|"):
                            mcv_info = ln.strip()[4:]
                    info.configure(text=f"{w}x{h} | {mcv_info} | UART {dt:.0f} ms ({1000.0/max(dt,1):.1f} FPS) | CRC=OK")
                except Exception as exc:
                    info.configure(text=f"ERR: {exc}")
                root.after(10, tick)

            root.after(50, tick)
            root.mainloop()
            return 0

        t0 = time.time()
        w, h, pixfmt, raw, _ = grab_one_frame(ser, scale=args.scale, skip=args.skip)
        dt = (time.time() - t0) * 1000.0
        print(f"[OK] Captured {w}x{h} pixfmt={pixfmt} ({len(raw)} B) in {dt:.0f} ms (CRC16 OK)")
        rgb24 = decode_frame_to_rgb24(w, h, pixfmt, raw, swap_bytes=False)
        print_stats(w, h, rgb24)
        write_png_rgb24(args.out, w, h, rgb24)
        print(f"[SAVED] {args.out}")
        if args.swap:
            import os
            rgb24_sw = decode_frame_to_rgb24(w, h, pixfmt, raw, swap_bytes=True)
            stem, ext = os.path.splitext(args.out)
            sw_path = f"{stem}_swapped{ext or '.png'}"
            write_png_rgb24(sw_path, w, h, rgb24_sw)
            print(f"[SAVED] {sw_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
