#!/usr/bin/env python3
"""Host PC parser & verifier for the minorCV binary UART protocol.

Wire format (Little-Endian):
  [0]     0xAA (SOF0)
  [1]     0x55 (SOF1)
  [2]     CMD  (0x10 = BLOB_REPORT)
  [3..4]  LEN  (uint16 LE payload byte length)
  [5..]   PAYLOAD
  [-2..]  CRC16 (uint16 LE CRC-16/CCITT-FALSE over bytes [0 .. 5+LEN-1])

Usage examples:
  python tools/proto_parser.py --self-test
  python tools/proto_parser.py --hex "AA 55 10 2D 00 ..."
  python tools/proto_parser.py --file capture.bin
  python tools/proto_parser.py --port COM5 --baud 115200   # requires pyserial
"""

import argparse
import struct
import sys
from dataclasses import dataclass
from typing import List, Optional, Tuple

SOF = b"\xAA\x55"
CMD_HEARTBEAT = 0x01
CMD_BLOB_REPORT = 0x10
CMD_LINE_REPORT = 0x11
HEADER_SIZE = 5
CRC_SIZE = 2
BLOB_HDR_FMT = "<IHHB"
BLOB_HDR_SIZE = struct.calcsize(BLOB_HDR_FMT)      # 9 bytes
BLOB_ENTRY_FMT = "<HHHHHHIH"
BLOB_ENTRY_SIZE = struct.calcsize(BLOB_ENTRY_FMT)  # 18 bytes
LINE_PAYLOAD_FMT = "<IHHHHHHHhHI"
LINE_PAYLOAD_SIZE = struct.calcsize(LINE_PAYLOAD_FMT)  # 26 bytes


@dataclass
class Blob:
    x: int
    y: int
    w: int
    h: int
    cx: int
    cy: int
    pixels: int
    code: int


@dataclass
class BlobReport:
    frame_seq: int
    img_w: int
    img_h: int
    blobs: List[Blob]


@dataclass
class LineReport:
    frame_seq: int
    img_w: int
    img_h: int
    x1: int
    y1: int
    x2: int
    y2: int
    theta: int
    rho: int
    magnitude: int
    pixels: int


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _is_valid_cmd_len(cmd: int, plen: int) -> bool:
    if cmd == CMD_BLOB_REPORT:
        return (BLOB_HDR_SIZE <= plen <= BLOB_HDR_SIZE + 16 * BLOB_ENTRY_SIZE
                and (plen - BLOB_HDR_SIZE) % BLOB_ENTRY_SIZE == 0)
    if cmd == CMD_LINE_REPORT:
        return plen == LINE_PAYLOAD_SIZE
    if cmd == CMD_HEARTBEAT:
        return plen <= 313
    return False


def parse_stream_consume(buf: bytes, *, final: bool = False) -> Tuple[List[Tuple[int, bytes]], int]:
    """Scan a byte stream for valid 0xAA55 CRC-verified frames and return (frames, consumed_end).

    Callers streaming from UART should slice `del rx_buf[:consumed]` instead of
    clearing the whole buffer so a trailing partial packet is preserved intact.
    When `final=True` (batch/offline parsing), incomplete candidates do not halt
    scanning so valid frames behind fake 0xAA 0x55 sync bytes are always decoded.
    """
    frames: List[Tuple[int, bytes]] = []
    i = 0
    consumed = 0
    first_incomplete: Optional[int] = None
    n = len(buf)
    while i + HEADER_SIZE + CRC_SIZE <= n:
        if buf[i : i + 2] != SOF:
            i += 1
            continue
        cmd = buf[i + 2]
        plen = struct.unpack_from("<H", buf, i + 3)[0]
        if not _is_valid_cmd_len(cmd, plen):
            i += 1
            continue
        total = HEADER_SIZE + plen + CRC_SIZE
        if i + total > n:
            if not final and first_incomplete is None:
                first_incomplete = i
            i += 1
            continue
        frame = buf[i : i + total]
        wire_crc = struct.unpack_from("<H", frame, HEADER_SIZE + plen)[0]
        calc_crc = crc16_ccitt(frame[: HEADER_SIZE + plen])
        if wire_crc == calc_crc:
            payload = frame[HEADER_SIZE : HEADER_SIZE + plen]
            frames.append((cmd, payload))
            i += total
            consumed = i
            first_incomplete = None
        else:
            i += 1

    if not final:
        if first_incomplete is not None:
            consumed = max(consumed, first_incomplete)
        else:
            # Discard non-frame prefix while keeping any potential partial header tail (< 7 B)
            tail_keep = min(n - consumed, HEADER_SIZE + CRC_SIZE - 1)
            sof_tail = buf.find(b"\xAA", n - tail_keep) if tail_keep > 0 else -1
            if sof_tail >= consumed:
                consumed = sof_tail
            else:
                consumed = n
    return frames, consumed


def parse_stream(buf: bytes) -> List[Tuple[int, bytes]]:
    """Scan an arbitrary byte stream for valid 0xAA55 CRC-verified frames."""
    frames, _ = parse_stream_consume(buf, final=True)
    return frames


def decode_blob_report(payload: bytes) -> Optional[BlobReport]:
    if len(payload) < BLOB_HDR_SIZE:
        return None
    seq, img_w, img_h, cnt = struct.unpack_from(BLOB_HDR_FMT, payload, 0)
    expected = BLOB_HDR_SIZE + cnt * BLOB_ENTRY_SIZE
    if len(payload) != expected:
        return None
    blobs: List[Blob] = []
    off = BLOB_HDR_SIZE
    for _ in range(cnt):
        x, y, w, h, cx, cy, pixels, code = struct.unpack_from(BLOB_ENTRY_FMT, payload, off)
        blobs.append(Blob(x, y, w, h, cx, cy, pixels, code))
        off += BLOB_ENTRY_SIZE
    return BlobReport(seq, img_w, img_h, blobs)


def decode_line_report(payload: bytes) -> Optional[LineReport]:
    if len(payload) != LINE_PAYLOAD_SIZE:
        return None
    seq, img_w, img_h, x1, y1, x2, y2, theta, rho, mag, pixels = struct.unpack_from(
        LINE_PAYLOAD_FMT, payload, 0
    )
    return LineReport(seq, img_w, img_h, x1, y1, x2, y2, theta, rho, mag, pixels)


def print_frames(frames: List[Tuple[int, bytes]]) -> int:
    for idx, (cmd, payload) in enumerate(frames):
        if cmd == CMD_BLOB_REPORT:
            rep = decode_blob_report(payload)
            if rep is None:
                print(f"[Frame {idx}] CMD=0x{cmd:02X} invalid blob payload ({len(payload)} B)")
                continue
            print(
                f"[Frame {idx}] BLOB_REPORT seq={rep.frame_seq} "
                f"img={rep.img_w}x{rep.img_h} count={len(rep.blobs)}"
            )
            for bi, b in enumerate(rep.blobs):
                print(
                    f"  Blob #{bi}: rect=({b.x}, {b.y}, {b.w}, {b.h}) "
                    f"center=({b.cx}, {b.cy}) pixels={b.pixels} code=0x{b.code:02X}"
                )
        elif cmd == CMD_LINE_REPORT:
            lrep = decode_line_report(payload)
            if lrep is None:
                print(f"[Frame {idx}] CMD=0x{cmd:02X} invalid line payload ({len(payload)} B)")
                continue
            print(
                f"[Frame {idx}] LINE_REPORT seq={lrep.frame_seq} img={lrep.img_w}x{lrep.img_h} "
                f"({lrep.x1},{lrep.y1})->({lrep.x2},{lrep.y2}) "
                f"theta={lrep.theta}deg rho={lrep.rho} mag={lrep.magnitude} px={lrep.pixels}"
            )
        else:
            print(f"[Frame {idx}] CMD=0x{cmd:02X} len={len(payload)} payload={payload.hex(' ').upper()}")
    return len(frames)


def run_self_test() -> int:
    # Exact 52-byte wire frame emitted by minorCV firmware for native QVGA 320x240 test image
    sample_hex = (
        "AA 55 10 2D 00 01 00 00 00 40 01 F0 00 02 28 00 "
        "30 00 40 00 30 00 47 00 47 00 00 0C 00 00 01 00 "
        "C8 00 80 00 50 00 40 00 EF 00 9F 00 00 14 00 00 "
        "02 00 13 2C"
    )
    noisy_stream = b"\x00\xFFnoise\xAA\x00" + bytes.fromhex(sample_hex) + b"tail\r\n"
    frames = parse_stream(noisy_stream)
    assert len(frames) == 1, f"Expected 1 frame, got {len(frames)}"
    cmd, payload = frames[0]
    assert cmd == CMD_BLOB_REPORT
    rep = decode_blob_report(payload)
    assert rep is not None
    assert rep.frame_seq == 1 and rep.img_w == 320 and rep.img_h == 240
    assert len(rep.blobs) == 2
    assert (rep.blobs[0].x, rep.blobs[0].y, rep.blobs[0].w, rep.blobs[0].h, rep.blobs[0].pixels, rep.blobs[0].code) == (40, 48, 64, 48, 3072, 1)
    assert (rep.blobs[1].x, rep.blobs[1].y, rep.blobs[1].w, rep.blobs[1].h, rep.blobs[1].pixels, rep.blobs[1].code) == (200, 128, 80, 64, 5120, 2)

    # Confirm 1-bit flip is rejected by CRC16
    corrupted = bytearray(bytes.fromhex(sample_hex))
    corrupted[5] ^= 0x01
    assert len(parse_stream(bytes(corrupted))) == 0

    # Confirm max 16-blob payload (297 B > old 240 B cap) and split-frame consumption
    p16 = bytearray(struct.pack(BLOB_HDR_FMT, 99, 320, 240, 16))
    for bi in range(16):
        p16.extend(struct.pack(BLOB_ENTRY_FMT, bi * 10, 0, 8, 8, bi * 10 + 4, 4, 64, 1))
    h16 = SOF + struct.pack("<BH", CMD_BLOB_REPORT, len(p16))
    pkt16 = h16 + bytes(p16) + struct.pack("<H", crc16_ccitt(h16 + bytes(p16)))
    pkt1 = bytes.fromhex(sample_hex)
    split_buf = bytearray(pkt1 + pkt16[:20])
    f_a, used_a = parse_stream_consume(bytes(split_buf))
    assert len(f_a) == 1 and used_a == len(pkt1)
    del split_buf[:used_a]
    split_buf.extend(pkt16[20:])
    f_b, used_b = parse_stream_consume(bytes(split_buf))
    assert len(f_b) == 1 and used_b == len(pkt16)
    rep16 = decode_blob_report(f_b[0][1])
    assert rep16 is not None and rep16.frame_seq == 99 and len(rep16.blobs) == 16

    # Confirm fake 0xAA 0x55 sync (unknown cmd OR valid cmd with oversized/incomplete len) NEVER drops valid frames behind it
    fake_unknown = b"\xAA\x55\xFF\x30\x01" + pkt1
    assert len(parse_stream(fake_unknown)) == 1
    fake_valid_cmd = b"\xAA\x55\x10\x29\x01" + pkt1  # claims 297 B (16 blobs), only 52 B follow
    assert len(parse_stream(fake_valid_cmd)) == 1
    f_stream, used_stream = parse_stream_consume(fake_valid_cmd)
    assert len(f_stream) == 1 and used_stream == len(fake_valid_cmd)
    # Confirm pure garbage advances consumed (no O(N^2) buffer accumulation)
    f_garb, used_garb = parse_stream_consume(b"REPL log line without frames\r\n" * 10)
    assert len(f_garb) == 0 and used_garb == len(b"REPL log line without frames\r\n" * 10)

    print_frames(frames)
    print("[PASS] Host proto_parser.py self-test OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="minorCV binary protocol parser")
    parser.add_argument("--self-test", action="store_true", help="Run built-in protocol self-test")
    parser.add_argument("--hex", type=str, help="Hex string of captured wire bytes")
    parser.add_argument("--file", type=str, help="Path to binary capture file")
    parser.add_argument("--port", type=str, help="Serial port (e.g. COM5 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default 115200)")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    if args.hex:
        try:
            raw = bytes.fromhex(args.hex)
        except ValueError as exc:
            print(f"Invalid --hex string: {exc}", file=sys.stderr)
            return 2
        frames = parse_stream(raw)
        if print_frames(frames) == 0:
            print("No valid frames found.")
            return 1
        return 0

    if args.file:
        try:
            with open(args.file, "rb") as f:
                frames = parse_stream(f.read())
        except OSError as exc:
            print(f"Failed to read {args.file}: {exc}", file=sys.stderr)
            return 2
        if print_frames(frames) == 0:
            print("No valid frames found.")
            return 1
        return 0

    if args.port:
        try:
            import serial  # type: ignore
        except ImportError:
            print("Install pyserial first: pip install pyserial", file=sys.stderr)
            return 2

        print(f"Listening on {args.port} @ {args.baud} bps (Ctrl+C to stop)...")
        rx_buf = bytearray()
        try:
            with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
                while True:
                    avail = getattr(ser, "in_waiting", 0)
                    chunk = ser.read(avail if avail > 0 else 1)
                    if chunk:
                        rx_buf.extend(chunk)
                        frames, consumed = parse_stream_consume(bytes(rx_buf))
                        if frames:
                            print_frames(frames)
                        if consumed > 0:
                            del rx_buf[:consumed]
                        elif len(rx_buf) > 4096:
                            del rx_buf[:-384]
        except KeyboardInterrupt:
            return 0
        except Exception as exc:
            print(f"Serial error on {args.port}: {exc}", file=sys.stderr)
            return 2

    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
