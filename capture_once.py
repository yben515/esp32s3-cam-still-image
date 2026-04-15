import argparse
import glob
import os
import struct
import sys
import time

project_deps = os.path.join(os.path.dirname(__file__), ".pydeps")
if os.path.isdir(project_deps):
    sys.path.insert(0, project_deps)

import serial

MAGICS = (b"PONG", b"ACK0", b"IMG0", b"ERR0")
HIGH_RES_SIZES = {"SXGA", "UXGA", "QXGA"}
TRANSIENT_CAPTURE_ERROR_CODE = 1
CAP_LOCAL_RETRIES = 3


def fmt_ms(seconds: float) -> str:
    return f"{seconds * 1000.0:.1f}ms"


def read_exact(ser: serial.Serial, length: int, timeout_s: float, rx_buffer: bytearray, stall_timeout_s: float = 5.0) -> bytes:
    data = bytes(rx_buffer[:length])
    del rx_buffer[:len(data)]
    deadline = time.time() + timeout_s
    last_progress = time.time()
    last_report = 0
    while len(data) < length and time.time() < deadline:
        need = length - len(data)
        chunk = ser.read(min(4096, need))
        if chunk:
            data += chunk
            last_progress = time.time()
            now = time.time()
            if now - last_report > 0.7:
                pct = (len(data) * 100.0) / float(length)
                print(f"receiving: {len(data)}/{length} ({pct:.1f}%)")
                last_report = now
            continue
        if time.time() - last_progress > stall_timeout_s:
            break
    if len(data) != length:
        if len(data) > 2 and data[-2:] == b"\xff\xd9":
            print(f"warning: header length={length}, actual bytes={len(data)}, jpeg has EOI marker")
            return data
        raise TimeoutError(f"expected {length} bytes, got {len(data)}")
    return data


def read_header(ser: serial.Serial, timeout_s: float, rx_buffer: bytearray, max_scan_bytes: int = 65536) -> bytes:
    deadline = time.time() + timeout_s
    while time.time() < deadline and len(rx_buffer) < max_scan_bytes:
        chunk = ser.read(256)
        if not chunk:
            continue
        rx_buffer.extend(chunk)
        while len(rx_buffer) >= 4:
            pos = -1
            for magic in MAGICS:
                i = rx_buffer.find(magic)
                if i != -1 and (pos == -1 or i < pos):
                    pos = i
            if pos == -1:
                if len(rx_buffer) > 3:
                    del rx_buffer[:-3]
                break
            if pos > 0:
                del rx_buffer[:pos]
            if len(rx_buffer) < 16:
                break
            header = bytes(rx_buffer[:16])
            del rx_buffer[:16]
            return header
    raise TimeoutError("failed to find a valid 16-byte response header")


def expect_magic(
    ser: serial.Serial,
    expected_magic: bytes,
    timeout_s: float,
    rx_buffer: bytearray,
    allowed_magics: tuple[bytes, ...] = MAGICS,
) -> bytes:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        header = read_header(ser, max(0.2, deadline - time.time()), rx_buffer)
        magic = header[:4]
        if magic == expected_magic:
            return header
        if magic not in allowed_magics:
            raise RuntimeError(f"unexpected response magic: {header!r}")
    raise TimeoutError(f"timed out waiting for {expected_magic!r}")


def header_status_code(header: bytes) -> int:
    if len(header) < 16:
        return -1
    return struct.unpack("<I", header[12:16])[0]


def is_transient_capture_error(header: bytes) -> bool:
    return header[:4] == b"ERR0" and header_status_code(header) == TRANSIENT_CAPTURE_ERROR_CODE


def parse_jpeg_dimensions(jpg: bytes) -> tuple[int, int] | None:
    if len(jpg) < 4 or jpg[0:2] != b"\xff\xd8":
        return None
    i = 2
    while i + 9 < len(jpg):
        if jpg[i] != 0xFF:
            i += 1
            continue
        marker = jpg[i + 1]
        i += 2
        if marker in (0xD8, 0xD9):
            continue
        if i + 1 >= len(jpg):
            return None
        seg_len = (jpg[i] << 8) | jpg[i + 1]
        if seg_len < 2 or i + seg_len > len(jpg):
            return None
        if marker in (0xC0, 0xC1, 0xC2, 0xC3):
            if seg_len < 7:
                return None
            height = (jpg[i + 3] << 8) | jpg[i + 4]
            width = (jpg[i + 5] << 8) | jpg[i + 6]
            return width, height
        i += seg_len
    return None


def pick_port(explicit_port: str | None) -> str:
    if explicit_port:
        return explicit_port
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        ports = sorted(glob.glob("/dev/cu.usbserial-*"))
    if not ports:
        raise RuntimeError("no serial camera data port found")
    return ports[0]


def sync_timeout_for_size(size_name: str) -> float:
    # Large mode switches can take longer due to sensor reconfiguration and warmup captures.
    if size_name in HIGH_RES_SIZES:
        return 10.0
    return 3.0


def capture_header_timeout_for_size(size_name: str) -> float:
    # First IMG0 header can take longer at high resolutions.
    if size_name in HIGH_RES_SIZES:
        return 8.0
    return 4.0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default=None)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument(
        "--size",
        default="VGA",
        choices=["QQVGA", "QCIF", "HQVGA", "QVGA", "CIF", "HVGA", "VGA", "SVGA", "XGA", "HD", "SXGA", "UXGA", "QXGA"],
    )
    parser.add_argument("--wb", default="AUTO", choices=["AUTO", "SUNNY", "CLOUDY", "OFFICE", "HOME"])
    parser.add_argument("--output", default="capture.jpg")
    parser.add_argument("--skip-decode", action="store_true")
    parser.add_argument("--payload-timeout", type=float, default=35.0)
    parser.add_argument("--max-bytes", type=int, default=2200000)
    parser.add_argument("--retries", type=int, default=3)
    parser.add_argument("--discard-captures", type=int, default=1)
    parser.add_argument("--timing", action="store_true")
    parser.add_argument("--fast-capture", action="store_true")
    args = parser.parse_args()

    t_total_start = time.perf_counter()
    port = pick_port(args.port)
    sync_timeout = sync_timeout_for_size(args.size)
    header_timeout = capture_header_timeout_for_size(args.size)
    with serial.Serial(port, args.baud, timeout=0.5) as ser:
        time.sleep(1.0)
        rx_buffer = bytearray()
        sync_error = None
        synced = args.fast_capture
        t_sync_start = time.perf_counter()
        if not args.fast_capture:
            for _ in range(args.retries):
                try:
                    ser.reset_input_buffer()
                    rx_buffer.clear()
                    time.sleep(0.2)
                    ser.write(b"PING\n")
                    pong = expect_magic(ser, b"PONG", 2.0, rx_buffer)
                    if pong[:4] != b"PONG":
                        raise RuntimeError(f"unexpected preamble response: {pong!r}")
                    ser.write(f"SET {args.size}\n".encode("ascii"))
                    set_ack = expect_magic(ser, b"ACK0", sync_timeout, rx_buffer)
                    if set_ack[:4] != b"ACK0":
                        raise RuntimeError(f"SET failed: {set_ack!r}")
                    ser.write(f"SETWB {args.wb}\n".encode("ascii"))
                    wb_ack = expect_magic(ser, b"ACK0", sync_timeout, rx_buffer)
                    if wb_ack[:4] != b"ACK0":
                        raise RuntimeError(f"SETWB failed: {wb_ack!r}")
                    synced = True
                    break
                except Exception as e:
                    sync_error = e
        if not synced:
            raise RuntimeError(f"failed to sync camera protocol: {sync_error}")
        t_sync_done = time.perf_counter()

        capture_error = None
        jpg = b""
        payload_len = 0
        width = 0
        height = 0
        transient_cap_err_count = 0
        attempt_used = 0
        t_capture_start = time.perf_counter()
        t_payload_read = 0.0
        for attempt in range(args.retries):
            attempt_used = attempt + 1
            try:
                if attempt > 0:
                    time.sleep(0.2)
                    ser.reset_input_buffer()
                    rx_buffer.clear()
                for _ in range(max(args.discard_captures, 0)):
                    d_header = b""
                    got_discard = False
                    for _ in range(CAP_LOCAL_RETRIES):
                        ser.write(b"CAP\n")
                        d_header = read_header(ser, header_timeout, rx_buffer)
                        if d_header[:4] == b"IMG0":
                            got_discard = True
                            break
                        if is_transient_capture_error(d_header):
                            transient_cap_err_count += 1
                            time.sleep(0.08)
                            continue
                        raise RuntimeError(f"discard CAP failed: {d_header!r}")
                    if not got_discard:
                        raise RuntimeError(f"discard CAP failed after retries: {d_header!r}")
                    d_len = struct.unpack("<I", d_header[4:8])[0]
                    if d_len <= 0 or d_len > args.max_bytes:
                        raise RuntimeError(f"invalid discard payload size: {d_len}")
                    _ = read_exact(ser, d_len, args.payload_timeout, rx_buffer)
                    time.sleep(0.05)
                header = b""
                got_capture = False
                for _ in range(CAP_LOCAL_RETRIES):
                    ser.write(b"CAP\n")
                    header = read_header(ser, header_timeout, rx_buffer)
                    if header[:4] == b"IMG0":
                        got_capture = True
                        break
                    if is_transient_capture_error(header):
                        transient_cap_err_count += 1
                        time.sleep(0.08)
                        continue
                    raise RuntimeError(f"CAP failed: {header!r}")
                if not got_capture:
                    raise RuntimeError(f"CAP failed after retries: {header!r}")
                payload_len = struct.unpack("<I", header[4:8])[0]
                width = struct.unpack("<H", header[8:10])[0]
                height = struct.unpack("<H", header[10:12])[0]
                if payload_len <= 0 or payload_len > args.max_bytes:
                    raise RuntimeError(f"invalid payload size: {payload_len}, increase --max-bytes if needed")
                t_payload_read_start = time.perf_counter()
                jpg = read_exact(ser, payload_len, args.payload_timeout, rx_buffer)
                t_payload_read = time.perf_counter() - t_payload_read_start
                break
            except Exception as e:
                capture_error = e
        t_capture_done = time.perf_counter()
        if not jpg:
            if args.timing:
                print(
                    "timing: "
                    f"sync={fmt_ms(t_sync_done - t_sync_start)} "
                    f"capture={fmt_ms(t_capture_done - t_capture_start)} "
                    f"attempts={attempt_used}/{args.retries} "
                    f"transient_err1={transient_cap_err_count}"
                )
            raise RuntimeError(f"capture failed after retries: {capture_error}")

        with open(args.output, "wb") as f:
            f.write(jpg)
        print(f"port={port}")
        print(f"declared={width}x{height} bytes={payload_len}")
        actual = parse_jpeg_dimensions(jpg)
        if actual is not None:
            print(f"jpeg_sof={actual[0]}x{actual[1]}")
            if actual[0] != width or actual[1] != height:
                print("warning: declared size and jpeg SOF size differ")
        print(f"saved_jpeg={args.output}")
        if args.timing:
            t_total_done = time.perf_counter()
            print(
                "timing: "
                f"sync={fmt_ms(t_sync_done - t_sync_start)} "
                f"capture={fmt_ms(t_capture_done - t_capture_start)} "
                f"payload_read={fmt_ms(t_payload_read)} "
                f"total={fmt_ms(t_total_done - t_total_start)} "
                f"attempts={attempt_used}/{args.retries} "
                f"transient_err1={transient_cap_err_count}"
            )

        if args.skip_decode:
            return
        try:
            import cv2
            import numpy as np
        except Exception as e:
            print(f"opencv_import_failed={e}")
            print("jpeg capture succeeded; install/fix OpenCV if decode check is needed")
            return
        img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError("opencv failed to decode jpeg bytes")
        print(f"decoded={img.shape[1]}x{img.shape[0]}")


if __name__ == "__main__":
    main()
