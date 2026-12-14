#!/usr/bin/env python3
"""Capture a point cloud exported by the ESP32-S3 LiDAR firmware.

The firmware prints the file between two marker lines on the USB serial port:
    @@CLOUD_BEGIN format=ply points=212 scan=1
    ...file content...
    @@CLOUD_END format=ply points=212
This script cuts that block out and writes it to a file that CloudCompare opens directly.

Usage:
    pip install pyserial
    python tools/capture_cloud.py COM5 --scan --format ply        # Windows: start a scan, then export
    python tools/capture_cloud.py /dev/ttyACM0 --format csv       # export the last scan
    python tools/capture_cloud.py COM5 --listen                   # just wait for the next export block
Close the PlatformIO serial monitor first (only one program can open the port).
"""
import argparse
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing:  pip install pyserial")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by native USB CDC")
    ap.add_argument("--format", choices=["ply", "csv", "xyz"], default="ply")
    ap.add_argument("--scan", action="store_true", help="send 'scan' first and wait for it to complete")
    ap.add_argument("--listen", action="store_true", help="do not send an export command, only wait for a block")
    ap.add_argument("--out", default=None, help="output file (default: scan_<n>_<time>.<fmt>)")
    ap.add_argument("--timeout", type=float, default=180.0, help="seconds to wait for scan / export")
    a = ap.parse_args()

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = a.port, a.baud, 0.2
    ser.dtr = False  # do not reset the board when opening the port
    ser.rts = False
    ser.open()

    def send(cmd: str) -> None:
        ser.write((cmd + "\n").encode())
        ser.flush()

    deadline = time.time() + a.timeout
    if a.scan:
        send("monitor off")
        time.sleep(0.2)
        send("scan")
        print("scan started, waiting for completion ...")
        while time.time() < deadline:
            line = ser.readline().decode(errors="replace").strip()
            if line:
                print("  fw:", line)
            if "complete" in line and "SCAN" in line:
                break
            if "refused" in line or "aborted" in line:
                return 2
        else:
            print("timeout waiting for the scan to finish")
            return 3
    if not a.listen:
        send(f"export {a.format}")

    body, fmt, n_expected, scan_id, inside = [], a.format, 0, 0, False
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").rstrip("\r\n")
        if line.startswith("@@CLOUD_BEGIN"):
            kv = dict(p.split("=", 1) for p in line.split()[1:] if "=" in p)
            fmt, n_expected, scan_id = kv.get("format", fmt), int(kv.get("points", 0)), int(kv.get("scan", 0))
            body, inside = [], True
            print(f"receiving {fmt} with {n_expected} points ...")
        elif line.startswith("@@CLOUD_END"):
            if not inside:
                continue
            out = a.out or f"scan_{scan_id}_{time.strftime('%Y%m%d_%H%M%S')}.{fmt}"
            with open(out, "w", newline="\n") as f:
                f.write("\n".join(body) + "\n")
            header = {"ply": 0, "csv": 1, "xyz": 1}[fmt]
            if fmt == "ply":
                header = next(i for i, l in enumerate(body) if l.strip() == "end_header") + 1
            got = len(body) - header
            ok = "OK" if got == n_expected else f"MISMATCH (expected {n_expected})"
            print(f"saved {os.path.abspath(out)}  ({got} points, {ok})")
            if a.scan:
                send("monitor on")  # restore the periodic status that --scan switched off
            return 0 if got == n_expected else 4
        elif inside:
            body.append(line)
    print("timeout: no complete @@CLOUD block received (is the cloud empty? run 'scan' first)")
    return 3


if __name__ == "__main__":
    sys.exit(main())
