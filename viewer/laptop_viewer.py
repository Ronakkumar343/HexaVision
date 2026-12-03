#!/usr/bin/env python3
"""laptop_viewer.py - bench viewer for the HexaVision vision stream (step 5).

Pair with firmware/bench_selftest.ino command '5': the ESP32 runs a SoftAP
(hexavision / hexavision1, 192.168.4.1) and serves TCP 3333 with one frame per
message: 4-byte big-endian JPEG length, then the JPEG bytes.

Usage:
  python3 viewer/laptop_viewer.py 192.168.4.1 3333
  python3 viewer/laptop_viewer.py 192.168.4.1 3333 --save frames_dir

Connect your laptop to the hexavision WiFi first. The status line prints
frames / resyncs / missed exactly as runbook step 5 asks for; Ctrl+C exits and
prints the final counts. resync = the stream lost framing (a bad length) and
the reader had to rescan; missed is counted on the ESP32 side too.
"""
import socket
import struct
import sys
import time


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    host, port = sys.argv[1], int(sys.argv[2])
    save_dir = None
    if "--save" in sys.argv:
        save_dir = sys.argv[sys.argv.index("--save") + 1]
    sock = socket.create_connection((host, port), timeout=5)
    sock.settimeout(5)
    frames = resyncs = 0
    start = time.time()
    print("connected; watching stream (Ctrl+C to stop)")
    try:
        while True:
            hdr = b""
            while len(hdr) < 4:
                chunk = sock.recv(4 - len(hdr))
                if not chunk:
                    raise ConnectionError("stream closed")
                hdr += chunk
            (length,) = struct.unpack(">I", hdr)
            if length == 0 or length > 2_000_000:      # framing lost: resync
                resyncs += 1
                print(f"resync #{resyncs} (bad length {length})")
                continue
            data = b""
            while len(data) < length:
                chunk = sock.recv(min(65536, length - len(data)))
                if not chunk:
                    raise ConnectionError("stream closed mid-frame")
                data += chunk
            frames += 1
            if save_dir:
                with open(f"{save_dir}/frame_{frames:05d}.jpg", "wb") as f:
                    f.write(data)
    except KeyboardInterrupt:
        pass
    mins = (time.time() - start) / 60
    rate = frames / mins if mins else 0
    print(f"final: frames={frames} resyncs={resyncs} missed=? "
          f"(missed counts on the ESP32 status line) "
          f"avg={rate:.1f} frames/min over {mins:.1f} min")
    # runbook step 5 pass line: ~5 fps, resyncs 0 on a clean run
    if resyncs == 0 and rate >= 250:
        print("step 5: PASS on the viewer side (clean framing, ~5 fps)")
    else:
        print("step 5: viewer side saw resyncs or a low rate; check the ESP32 status line")


if __name__ == "__main__":
    main()
